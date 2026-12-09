#include <errno.h>
#include <stdio.h>
#include <unistd.h>
#ifndef SPATIALJOIN_NO_ZLIB
#include <zlib.h>
#endif

#ifndef SPATIALJOIN_NO_BZIP2
#include <bzlib.h>
#endif

#include <algorithm>
#include <cassert>
#include <climits>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <set>
#include <sstream>

#include "BoxIds.h"
#include "SweepEventList.h"
#include "Sweeper.h"
#include "util/Misc.h"
#include "util/geo/IntervalIdx.h"
#include "util/log/Log.h"

using sj::GeomCheckRes;
using sj::GeomType;
using sj::Sweeper;
using sj::boxids::boxIdIsect;
using sj::boxids::boxIdIsectPadded;
using sj::boxids::BoxIdList;
using sj::boxids::getBoxId;
using sj::boxids::getBoxIds;
using sj::boxids::inCellWithPadding;
using sj::boxids::packBoxIds;
using util::preadAll;
using util::pwriteAll;
using util::readAll;
using util::writeAll;
using util::geo::area;
using util::geo::DE9IM;
using util::geo::DPoint;
using util::geo::FPoint;
using util::geo::getBoundingBox;
using util::geo::I32Box;
using util::geo::I32Line;
using util::geo::I32MultiLine;
using util::geo::I32MultiPoint;
using util::geo::I32MultiPolygon;
using util::geo::I32Point;
using util::geo::I32Polygon;
using util::geo::I32XSortedLine;
using util::geo::I32XSortedPolygon;
using util::geo::intersectsContainsCovers;
using util::geo::intersectsCovers;
using util::geo::LineSegment;
using util::geo::Point;
using util::geo::webMercToLatLng;
using util::LogLevel::DEBUG;
using util::LogLevel::ERROR;
using util::LogLevel::INFO;
using util::LogLevel::VDEBUG;
using util::LogLevel::WARN;

// _____________________________________________________________________________
void Sweeper::clearMultis(bool force) {
  JobBatch curBatch;
  size_t batchSize = _cfg.withinDist >= 0 || _cfg.computeDE9IM ? 10 : 1000;
  int32_t curMinThreadX = std::numeric_limits<int32_t>::max();

  for (size_t i = 0; i < _cfg.numThreads; i++) {
    if (_atomicCurX[i] < curMinThreadX) curMinThreadX = _atomicCurX[i];
  }

  // note: finishedMultis is sorted by x in asc, the front is the leftmost x,
  // we can clear until we reach an x >= curMinThreadX
  while (!_finishedMultis.empty() &&
         (force || _finishedMultis.front().first.val() < curMinThreadX)) {
    const auto& multiOut = _finishedMultis.front().first;
    bool side = _finishedMultis.front().second;
    auto& openMultiIDs = _openMultiIDs[side];
    auto openMultiID = openMultiIDs.find({multiOut.storeId(), getId(multiOut)});

    // we can move here, openMulti is deleted in the line below!
    curBatch.push_back({{}, {}, std::move(openMultiID->second)});
    curBatch.back().boxVal.side = side;
    curBatch.back().boxVal.storeId = multiOut.storeId();
    openMultiIDs.erase(openMultiID);
    _finishedMultis.pop();

    if (curBatch.size() >= batchSize) {
      _jobs.add(std::move(curBatch));
      curBatch.clear();  // std doesnt guarantee that after move
      curBatch.reserve(batchSize);
    }
  }

  if (curBatch.size()) _jobs.add(std::move(curBatch));
}

// _____________________________________________________________________________
std::vector<sj::BoxVal> Sweeper::multiIn(const BoxVal& multiIn, bool side) {
  auto multi = store(multiIn.storeId()).multiStore().getMulti(getId(multiIn));

  // the number of members, and the rightmost point of the OUT events
  size_t subSize = 0;
  util::geo::I32Point rightPoint;
  bool hasRightPoint = false;

  for (const auto& event : multi.events) {
    if (event.in()) {
      subSize++;
    } else if (!hasRightPoint || event.point().getX() > rightPoint.getX()) {
      rightPoint = event.point();
      hasRightPoint = true;
    }
  }

  {
    ExclusiveLock lock(_multiMetaMtx);
    _subSizes[side][multi.id] = subSize;
    _multiRightPoint[side][multi.id] = rightPoint;
  }

  _openMultiIDs[side][{multiIn.storeId(), getId(multiIn)}] = multi.id;

  for (auto& event : multi.events) {
    event.setStoreId(multiIn.storeId());
    padSweepEvent(&event, _cfg);
  }

  if (_cfg.withinDist >= 0) {
    std::sort(
        multi.events.begin(), multi.events.end(),
        [](const BoxVal& a, const BoxVal& b) { return boxCmp(&a, &b) < 0; });
  }

  return std::move(multi.events);
}

// _____________________________________________________________________________
void Sweeper::multiOut(size_t tOut, const std::string& gidA,
                       GeomOrigin originA) {
  const bool sideA = originA.side;

  // all partners are on the other side
  const bool sideB = otherSide(sideA);

  // collect dist, if requested
  if (_cfg.withinDist >= 0) {
    std::map<std::string, double> subDistance;
    for (size_t t = 0; t < _cfg.numThreads + 1; t++) {
      std::map<std::string, double> cur;
      {
        std::unique_lock<std::mutex> lock(_mutsDistance[t]);
        auto i = _subDistance[sideA][t].find(gidA);
        if (i == _subDistance[sideA][t].end()) continue;

        // swap i->second into cur, is deleted anyhow, and free
        // the lock immediately after
        cur.swap(i->second);
        _subDistance[sideA][t].erase(i);
      }

      if (subDistance.empty()) {
        subDistance.swap(cur);
        continue;
      }

      // merge the maps to get smallest distances acrsoss multigeoms
      auto it = subDistance.begin();
      for (const auto& a : cur) {
        while (it != subDistance.end() && it->first < a.first) it++;
        if (it != subDistance.end() && it->first == a.first) {
          if (a.second < it->second) it->second = a.second;
        } else {
          it = subDistance.emplace_hint(it, a.first, a.second);
        }
      }
    }

    for (const auto& a : subDistance) {
      // avoid double writing of distance
      if (isMulti(a.first, sideB) &&
          std::make_pair(sideB, a.first) < std::make_pair(sideA, gidA))
        continue;

      const auto& dStr = util::formatFloat(a.second, 4);
      writeRel(tOut, gidA, sideA, a.first, sideB, "\t" + dStr + "\t");
      writeRel(tOut, a.first, sideB, gidA, sideA, "\t" + dStr + "\t");
    }
    return;
  }

  // collect DE9IM, if requested
  if (_cfg.computeDE9IM) {
    std::map<std::string, util::geo::DE9IMatrix> subDE9IM;

    for (size_t t = 0; t < _cfg.numThreads + 1; t++) {
      std::map<std::string, util::geo::DE9IMatrix> cur;
      {
        std::unique_lock<std::mutex> lock(_mutsDE9IM[t]);
        auto i = _subDE9IM[sideA][t].find(gidA);
        if (i == _subDE9IM[sideA][t].end()) continue;

        // swap i->second into cur, is deleted anyhow, and free
        // the lock immediately after
        cur.swap(i->second);
        _subDE9IM[sideA][t].erase(i);
      }

      if (subDE9IM.empty()) {
        subDE9IM.swap(cur);
        continue;
      }

      // aggregate over the parts of gidA, see writeDE9IM()
      auto it = subDE9IM.begin();
      for (const auto& a : cur) {
        while (it != subDE9IM.end() && it->first < a.first) it++;
        if (it != subDE9IM.end() && it->first == a.first) {
          if (isMulti(a.first, sideB)) {
            it->second.elementwiseMax(a.second);
          } else {
            it->second.uniteRowGeoms(a.second);
          }
        } else {
          it = subDE9IM.emplace_hint(it, a.first, a.second);
        }
      }
    }

    for (const auto& a : subDE9IM) {
      // avoid double writing of de9im matrix
      if (isMulti(a.first, sideB) &&
          std::make_pair(sideB, a.first) < std::make_pair(sideA, gidA))
        continue;

      if (_cfg.de9imFilter.matches(a.second)) {
        writeRel(tOut, gidA, sideA, a.first, sideB,
                 "\t" + a.second.toString() + "\t");
        _relStats[tOut].de9im++;
      }
      if (_cfg.de9imFilter.matches(a.second.transpose())) {
        writeRel(tOut, a.first, sideB, gidA, sideA,
                 "\t" + a.second.transpose().toString() + "\t");
        _relStats[tOut].de9im++;
      }
    }
    return;
  }

  std::unordered_map<std::string, size_t> subContains, subCovered;

  // per partner, the number of members of gidA equal to a member of the
  // partner, and the number of members of the partner equal to a member of
  // gidA
  std::unordered_map<std::string, size_t> subEqualsA, subEqualsB;

  // collect equals
  for (size_t t = 0; t < _cfg.numThreads + 1; t++) {
    std::unique_lock<std::mutex> lock(_mutsEquals[t]);
    auto i = _subEquals[sideA][t].find(gidA);
    if (i != _subEquals[sideA][t].end()) {
      for (const auto& a : i->second) {
        subEqualsA[a.first] += a.second.size();
        auto j = _subEquals[sideB][t].find(a.first);
        if (j != _subEquals[sideB][t].end()) {
          auto k = j->second.find(gidA);
          if (k != j->second.end()) {
            subEqualsB[a.first] += k->second.size();
            j->second.erase(gidA);
          }
        }
      }
      _subEquals[sideA][t].erase(i);
    }
  }

  // collect contains
  for (size_t t = 0; t < _cfg.numThreads + 1; t++) {
    std::unique_lock<std::mutex> lock(_mutsContains[t]);
    auto i = _subContains[sideA][t].find(gidA);
    if (i != _subContains[sideA][t].end()) {
      for (const auto& a : i->second) {
        subContains[a.first] += a.second.size();
      }
      _subContains[sideA][t].erase(i);
    }
  }

  // collect covers
  for (size_t t = 0; t < _cfg.numThreads + 1; t++) {
    std::unique_lock<std::mutex> lock(_mutsCovers[t]);
    auto i = _subCovered[sideA][t].find(gidA);
    if (i != _subCovered[sideA][t].end()) {
      for (const auto& a : i->second) {
        subCovered[a.first] += a.second.size();
      }
      _subCovered[sideA][t].erase(i);
    }
  }

  // write equals
  for (auto i : subEqualsA) {
    if (i.second == subSize(gidA, sideA) &&
        subEqualsB[i.first] == subSize(i.first, sideB)) {
      writeRel(tOut, i.first, sideB, gidA, sideA, _cfg.sepEquals);
      _relStats[tOut].equals++;
      writeRel(tOut, gidA, sideA, i.first, sideB, _cfg.sepEquals);
      _relStats[tOut].equals++;
    }
  }

  // write contains
  for (auto i : subContains) {
    if (i.second == subSize(gidA, sideA)) {
      writeRel(tOut, i.first, sideB, gidA, sideA, _cfg.sepContains);
      _relStats[tOut].contains++;
    }
  }

  // write covers
  for (auto i : subCovered) {
    if (i.second == subSize(gidA, sideA)) {
      // CAREFUL: sub IDs are only flags here!!
      writeNotOverlaps(tOut, i.first, isMulti(i.first, sideB) ? 1 : 0,
                       {sideB, 0}, gidA, 1, originA, false, false);
      writeRel(tOut, i.first, sideB, gidA, sideA, _cfg.sepCovers);
      _relStats[tOut].covers++;
    }
  }

  // write touches, aggregate first to avoid locking during I/O
  std::vector<std::pair<std::string, std::string>> touchesTmp;
  std::set<std::string> touchesPartners;

  for (size_t t = 0; t < _cfg.numThreads + 1; t++) {
    std::unique_lock<std::mutex> lock(_mutsTouches[t]);
    auto i = _subTouches[sideA][t].find(gidA);
    if (i != _subTouches[sideA][t].end()) {
      touchesPartners.insert(i->second.begin(), i->second.end());
      _subTouches[sideA][t].erase(i);
    }
  }

  for (const auto& gidB : touchesPartners) {
    if (!notTouches(gidA, sideA, gidB)) touchesTmp.push_back({gidA, gidB});
  }

  // the pairs are decided now, make sure the partners do not write them again
  for (size_t t = 0; t < _cfg.numThreads + 1; t++) {
    std::unique_lock<std::mutex> lock(_mutsTouches[t]);
    std::unique_lock<std::mutex> lock2(_mutsNotTouches[t]);
    for (const auto& gidB : touchesPartners) {
      auto j = _subNotTouches[sideB][t].find(gidB);
      if (j != _subNotTouches[sideB][t].end()) j->second.erase(gidA);

      auto k = _subTouches[sideB][t].find(gidB);
      if (k != _subTouches[sideB][t].end()) k->second.erase(gidA);
    }
    _subNotTouches[sideA][t].erase(gidA);
  }

  for (const auto& p : touchesTmp) {
    _relStats[tOut].touches++;
    writeRel(tOut, p.first, sideA, p.second, sideB, _cfg.sepTouches);
    _relStats[tOut].touches++;
    writeRel(tOut, p.second, sideB, p.first, sideA, _cfg.sepTouches);
  }

  // write crosses, aggregate first to avoid locking during I/O
  std::vector<std::pair<std::string, std::string>> crossesTmp;
  std::set<std::string> crossesPartners;

  for (size_t t = 0; t < _cfg.numThreads + 1; t++) {
    std::unique_lock<std::mutex> lock(_mutsCrosses[t]);
    auto i = _subCrosses[sideA][t].find(gidA);
    if (i != _subCrosses[sideA][t].end()) {
      crossesPartners.insert(i->second.begin(), i->second.end());
      _subCrosses[sideA][t].erase(i);
    }
  }

  for (const auto& gidB : crossesPartners) {
    if (!notCrosses(gidA, sideA, gidB)) crossesTmp.push_back({gidA, gidB});
  }

  // the pairs are decided now, make sure the partners do not write them again
  for (size_t t = 0; t < _cfg.numThreads + 1; t++) {
    std::unique_lock<std::mutex> lock(_mutsCrosses[t]);
    std::unique_lock<std::mutex> lock2(_mutsNotCrosses[t]);
    for (const auto& gidB : crossesPartners) {
      auto j = _subNotCrosses[sideB][t].find(gidB);
      if (j != _subNotCrosses[sideB][t].end()) j->second.erase(gidA);

      auto k = _subCrosses[sideB][t].find(gidB);
      if (k != _subCrosses[sideB][t].end()) k->second.erase(gidA);
    }
    _subNotCrosses[sideA][t].erase(gidA);
  }

  for (const auto& p : crossesTmp) {
    _relStats[tOut].crosses++;
    writeRel(tOut, p.first, sideA, p.second, sideB, _cfg.sepCrosses);
    _relStats[tOut].crosses++;
    writeRel(tOut, p.second, sideB, p.first, sideA, _cfg.sepCrosses);
  }

  // write overlaps caused by incomplete covers
  {
    for (const auto& b : subCovered) {
      auto gidB = b.first;
      if (b.second == subSize(gidA, sideA)) continue;

      if (coversAll(gidA, gidB, sideB)) continue;

      if (!notOverlaps(gidA, sideA, gidB)) {
        _relStats[tOut].overlaps++;
        writeRel(tOut, gidA, sideA, gidB, sideB, _cfg.sepOverlaps);
        _relStats[tOut].overlaps++;
        writeRel(tOut, gidB, sideB, gidA, sideA, _cfg.sepOverlaps);
      }
    }
  }

  // write overlaps, aggregate first to avoid locking during I/O
  std::vector<std::pair<std::string, std::string>> overlapsTmp;
  std::set<std::string> overlapsPartners;

  for (size_t t = 0; t < _cfg.numThreads + 1; t++) {
    std::unique_lock<std::mutex> lock(_mutsOverlaps[t]);
    auto i = _subOverlaps[sideA][t].find(gidA);
    if (i != _subOverlaps[sideA][t].end()) {
      overlapsPartners.insert(i->second.begin(), i->second.end());
      _subOverlaps[sideA][t].erase(i);
    }
  }

  for (const auto& gidB : overlapsPartners) {
    // if one of the two geometries covers the other completely, they do not
    // overlap. notOverlaps may not capture this if gidB was flushed before
    if (!notOverlaps(gidA, sideA, gidB) && !coversAll(gidA, gidB, sideB) &&
        !coversAll(gidB, gidA, sideA))
      overlapsTmp.push_back({gidA, gidB});
  }

  // the pairs are decided now, make sure the partners do not write them again
  for (size_t t = 0; t < _cfg.numThreads + 1; t++) {
    std::unique_lock<std::mutex> lock(_mutsOverlaps[t]);
    std::unique_lock<std::mutex> lock2(_mutsNotOverlaps[t]);
    for (const auto& gidB : overlapsPartners) {
      auto j = _subNotOverlaps[sideB][t].find(gidB);
      if (j != _subNotOverlaps[sideB][t].end()) j->second.erase(gidA);

      auto k = _subOverlaps[sideB][t].find(gidB);
      if (k != _subOverlaps[sideB][t].end()) k->second.erase(gidA);
    }
    _subNotOverlaps[sideA][t].erase(gidA);
  }

  for (const auto& p : overlapsTmp) {
    _relStats[tOut].overlaps++;
    writeRel(tOut, p.first, sideA, p.second, sideB, _cfg.sepOverlaps);
    _relStats[tOut].overlaps++;
    writeRel(tOut, p.second, sideB, p.first, sideA, _cfg.sepOverlaps);
  }
}

// _____________________________________________________________________________
RelStats Sweeper::sweep(const SweepEventList* eventsA,
                        const SweepEventList* eventsB) {
  // combined reader
  SweepEventList::CombinedReader reader(eventsA, eventsB);

  const size_t numObjects =
      eventsA->numObjects() + (eventsB ? eventsB->numObjects() : 0);
  const size_t numEvents =
      eventsA->numEvents() + (eventsB ? eventsB->numEvents() : 0);

  _numSides = eventsB ? 2 : 1;

  _events[0] = eventsA;
  _events[1] = eventsB ? eventsB : eventsA;

  _cancelled = false;
  _workerException = nullptr;

  _jobs.reset();
  _finishedMultis = {};
  for (size_t side = 0; side < 2; side++) {
    _openMultiIDs[side].clear();
    _subSizes[side].clear();
    _multiRightPoint[side].clear();
  }

  const size_t maxBatchSize = 100000;
  size_t batchSize = 100;
  JobBatch curBatch;

  util::geo::IntervalIdx<int32_t, SweepVal> actives[2];

  _stats.assign(_cfg.numThreads + 1, {});
  _relStats.assign(_cfg.numThreads + 1, {});
  _checks.assign(_cfg.numThreads, {});
  _curX.assign(_cfg.numThreads, {});
  for (size_t side = 0; side < 2; side++) {
    _subEquals[side].assign(_cfg.numThreads + 1, {});
    _subCovered[side].assign(_cfg.numThreads + 1, {});
    _subContains[side].assign(_cfg.numThreads + 1, {});
    _subDistance[side].assign(_cfg.numThreads + 1, {});
    _subDE9IM[side].assign(_cfg.numThreads + 1, {});
    _subNotOverlaps[side].assign(_cfg.numThreads + 1, {});
    _subOverlaps[side].assign(_cfg.numThreads + 1, {});
    _subNotTouches[side].assign(_cfg.numThreads + 1, {});
    _subNotCrosses[side].assign(_cfg.numThreads + 1, {});
    _subCrosses[side].assign(_cfg.numThreads + 1, {});
    _subTouches[side].assign(_cfg.numThreads + 1, {});
  }

  _mutsEquals = std::vector<std::mutex>(_cfg.numThreads + 1);
  _mutsCovers = std::vector<std::mutex>(_cfg.numThreads + 1);
  _mutsContains = std::vector<std::mutex>(_cfg.numThreads + 1);
  _mutsOverlaps = std::vector<std::mutex>(_cfg.numThreads + 1);
  _mutsNotOverlaps = std::vector<std::mutex>(_cfg.numThreads + 1);
  _mutsNotTouches = std::vector<std::mutex>(_cfg.numThreads + 1);
  _mutsTouches = std::vector<std::mutex>(_cfg.numThreads + 1);
  _mutsNotCrosses = std::vector<std::mutex>(_cfg.numThreads + 1);
  _mutsCrosses = std::vector<std::mutex>(_cfg.numThreads + 1);
  _mutsDistance = std::vector<std::mutex>(_cfg.numThreads + 1);
  _mutsDE9IM = std::vector<std::mutex>(_cfg.numThreads + 1);
  _atomicCurX = std::vector<std::atomic<int32_t>>(_cfg.numThreads + 1);

  for (auto& curX : _atomicCurX) curX = std::numeric_limits<int32_t>::min();

  size_t counts = 0, totalCheckCount = 0, jj = 0, checkPairs = 0;

  size_t listEvents = 0;
  auto t = TIME();

  // fire up worker threads for geometry checking
  std::vector<std::thread> thrds(_cfg.numThreads);
  try {
    for (size_t i = 0; i < thrds.size(); i++)
      thrds[i] = std::thread(&Sweeper::processQueue, this, i);
  } catch (...) {
    // if anything goes wrong, set _cancelled to true and let the
    // threads unspin, only then rethrow
    _cancelled = true;
    _jobs.add({});
    for (auto& thr : thrds)
      if (thr.joinable()) thr.join();
    throw;
  }

  // multi-events (guarnateed to be sorted by BoxVal) dynamically streamed in
  // from MULTI IN events
  std::vector<std::vector<BoxVal>> multiEvents;

  // the side of the multi geometry each multiEvents slot belongs to
  std::vector<bool> multiEventSides;

  // keep track of indices in multiEvents which have been freed...
  std::vector<size_t> freeMultiEvents;

  // the priority queue for the k-way merge of the dynamically stream-in
  // sweep events obtained from the MULTI out, basically the top of this queue
  // is the event list with the smallest non-processed BoxVal
  MultiEventQueue multiHeads(MultiEventCmp{&multiEvents});

  const BoxVal* next = reader.next();
  bool nextSide = reader.lastSide();
  BoxVal curVal;
  bool curSide = false;
  const BoxVal* cur = &curVal;

  try {
    while (next || !multiHeads.empty()) {
      if (_cancelled.load(std::memory_order_relaxed)) {
        throw std::runtime_error("Sweep cancelled after worker failure");
      }

      // take the smaller of the next event in the "normal" event list and the
      // next event of the dynamically streamed multi geometries
      if (next && (multiHeads.empty() ||
                   boxCmp(next, &multiEvents[multiHeads.top().first]
                                            [multiHeads.top().second]) <= 0)) {
        curVal = *next;
        listEvents++;
        curSide = nextSide;
        next = reader.next();
        nextSide = reader.lastSide();
      } else {
        auto head = multiHeads.top();
        multiHeads.pop();
        curVal = multiEvents[head.first][head.second];
        curSide = multiEventSides[head.first];

        if (head.second + 1 < multiEvents[head.first].size()) {
          multiHeads.push({head.first, head.second + 1});
        } else {
          // all events of this multi geometry merged
          multiEvents[head.first] = {};
          freeMultiEvents.push_back(head.first);
        }
      }

      if (_cfg.sweepCancellationCb && jj % 10000 == 0) {
        _cfg.sweepCancellationCb();
      }

      jj++;

      if (jj % 200000 == 0) clearMultis(false);

      if (cur->type() == DELETED) {
        continue;
      } else if (cur->type() == SELF_CHECK || cur->type() == SELF_CHECK_AREA ||
                 cur->type() == SELF_CHECK_LINE ||
                 cur->type() == SELF_CHECK_POINT) {
        // self checks, required if we have reference geoms
        curBatch.push_back({{*cur, curSide}, {*cur, curSide}, ""});
      } else if (cur->type() == MULTI) {
        if (cur->out()) {
          // special multi-OUT, defer for clearing (all threads must be past it)
          _finishedMultis.push({*cur, curSide});
        } else {
          // special multi-IN, merge the events of its members from now on
          auto events = multiIn(*cur, curSide);
          if (!events.empty()) {
            size_t slot = multiEvents.size();
            if (freeMultiEvents.empty()) {
              multiEvents.push_back(std::move(events));
              multiEventSides.push_back(curSide);
            } else {
              slot = freeMultiEvents.back();
              freeMultiEvents.pop_back();
              multiEvents[slot] = std::move(events);
              multiEventSides[slot] = curSide;
            }
            multiHeads.push({slot, 0});
          }
        }
      } else if (cur->in()) {
        // IN event
        actives[curSide].insert({cur->loY(), cur->upY()},
                                {cur->id(), cur->b45(), cur->point(),
                                 cur->otherPoint(), curSide, cur->storeId()});

        if (jj % 500000 == 0) {
          auto lon =
              webMercToLatLng<double>((1.0 * cur->val()) / PREC, 0).getX();
          totalCheckCount += checkPairs;

          auto cacheSize = _geomCache->size();

          log(std::to_string(listEvents / 2) + " / " +
              std::to_string(numObjects) + " (" +
              std::to_string((((1.0 * listEvents) / (1.0 * numEvents)) * 100)) +
              "%, " +
              std::to_string((500000.0 / double(TOOK(t))) * 1000000000.0) +
              " geoms/s, " +
              std::to_string((checkPairs / double(TOOK(t))) * 1000000000.0) +
              " pairs/s), avg. " +
              std::to_string(((1.0 * totalCheckCount) / (1.0 * counts))) +
              " checks/geom, sweepLon=" + std::to_string(lon) + "°, |A|=" +
              std::to_string(actives[0].size() + actives[1].size()) +
              ", |JQ|=" + std::to_string(_jobs.size()) + " (x" +
              std::to_string(batchSize) +
              "), |A_mult|=" + std::to_string(_finishedMultis.size()) +
              ", |C|=" + std::to_string(cacheSize.first) + " (" +
              util::readableSize(cacheSize.second) + ")");
          t = TIME();
          checkPairs = 0;
        }

        if ((jj % 100 == 0) && _cfg.sweepProgressCb)
          _cfg.sweepProgressCb(listEvents / 2);
      } else {
        // OUT event
        actives[curSide].erase({cur->loY(), cur->upY()}, SweepVal(cur->id()));

        counts++;

        fillBatch(&curBatch, &actives[otherSide(curSide)], cur, curSide);

        if (curBatch.size() > batchSize) {
          checkPairs += curBatch.size();
          if (!_cfg.noGeometryChecks) _jobs.add(std::move(curBatch));
          curBatch.clear();  // std doesnt guarantee that after move
          batchSize = std::min(2 * batchSize, maxBatchSize);
          curBatch.reserve(batchSize + 100);
        }
      }
    }
  } catch (...) {
    // graceful handling of an exception during sweep

    // set the cancelled variable to true
    _cancelled = true;

    // the DONE element on the job queue to signal all threads to shut down
    _jobs.add({});

    // again wait for all workers to finish
    for (auto& thr : thrds)
      if (thr.joinable()) thr.join();

    // if a worker exception was caught, rethrow it!
    if (_workerException) std::rethrow_exception(_workerException);

    // rethrow exception
    throw;
  }

  if (!_cfg.noGeometryChecks && curBatch.size()) _jobs.add(std::move(curBatch));

  // the DONE element on the job queue to signal all threads to shut down
  _jobs.add({});

  // wait for all workers to finish
  for (auto& thr : thrds)
    if (thr.joinable()) thr.join();

  // if a worker exception was caught, rethrow it!
  if (_workerException) std::rethrow_exception(_workerException);

  // empty job queue
  _jobs.reset();

  try {
    // fire up new workers to clear multis
    for (size_t i = 0; i < thrds.size(); i++)
      thrds[i] = std::thread(&Sweeper::processQueue, this, i);

    // now also clear the multis
    clearMultis(true);
  } catch (...) {
    // if anything goes wrong, set _cancelled to true and let the
    // threads unspin, only then rethrow
    _cancelled = true;
    _jobs.add({});
    for (auto& thr : thrds)
      if (thr.joinable()) thr.join();
    throw;
  }

  // the DONE element on the job queue to signal all threads to shut down
  _jobs.add({});

  // again wait for all workers to finish
  for (auto& thr : thrds)
    if (thr.joinable()) thr.join();

  // if a worker exception was caught, rethrow it!
  if (_workerException) std::rethrow_exception(_workerException);

  // final check count aggregation
  totalCheckCount += checkPairs;

  // aggregate total stats
  Stats sum;
  for (auto s : _stats) sum += s;

  // aggregate total stats
  RelStats sumRel;
  for (auto s : _relStats) sumRel += s;

  if (_cfg.statsCb) {
    _cfg.statsCb(sum.toString() + "\n\n");
    _cfg.statsCb(sumRel.toString() + "\n");
  }

  return sumRel;
}

// _____________________________________________________________________________
sj::Area Sweeper::areaFromSimpleArea(const SimpleArea* sa) const {
  return {sa->id, 0, I32XSortedPolygon(sa->geom),
          (_cfg.useBoxIds ? BoxIdList{{1, 0}, {-getBoxId(sa->geom.front()), 0}}
                          : BoxIdList{})};
}

// _____________________________________________________________________________
util::geo::DE9IMatrix Sweeper::DE9IMCheck(const Area* a, const Area* b,
                                          size_t t) const {
  _stats[t].totalComps++;
  // cheap equivalence check
  if (a == b || a->geom == b->geom) {
    // equivalent!
    return util::geo::M2FFF1FFF2;
  }

  if (_cfg.useBoxIds) {
    auto ts = TIME();
    auto r = boxIdIsect(a->boxIds, b->boxIds);
    _stats[t].timeBoxIdIsectAreaArea += TOOK(ts);

    // all boxes of a are fully contained in b, a is fully contained in b
    if (r.first == a->boxIds.front().first) return util::geo::M2FF1FF212;

    // no box shared, we cannot have any spatial relation
    if (r.first + r.second == 0) return util::geo::MFF2FF1212;

    if (_dontNeedFullDE9IM) {
      // at least one box is fully contained, so we intersect
      // but the number of fully and partially contained boxes is smaller
      // than the number of boxes of A, so we cannot possible be contained
      if (r.first + r.second < a->boxIds.front().first && r.first > 0) {
        // we surely overlap if the area of b is greater than the area of a
        // or if the bounding box of b is not in a
        // otherwise, we cannot be sure
        if (b->geom.area() > a->geom.area() ||
            !util::geo::contains(b->geom.boundingBox(), a->geom.boundingBox()))
          // this is an incomplete matrix by design, specified to return true
          // for only intersects() and overlaps02()
          return util::geo::M2F2FFF2F2;
      }
    }
  }

  auto ts = TIME();
  auto res = DE9IM(b->geom, a->geom).transpose();

  _stats[t].timeFullGeoCheckAreaArea += TOOK(ts);
  _stats[t].fullGeoChecksAreaArea++;
  return res;
}

// _____________________________________________________________________________
util::geo::DE9IMatrix Sweeper::DE9IMCheck(const Line* a, const Area* b,
                                          size_t t) const {
  _stats[t].totalComps++;
  if (_cfg.useBoxIds) {
    auto ts = TIME();
    auto r = boxIdIsect(a->boxIds, b->boxIds);
    _stats[t].timeBoxIdIsectAreaLine += TOOK(ts);

    // all boxes of a are fully contained in b, we intersect and we are
    // contained
    if (r.first == a->boxIds.front().first) return util::geo::M1FF0FF212;

    // no box shared, we cannot contain or intersect
    if (r.first + r.second == 0) return util::geo::MFF1FF0212;

    // at least one box is fully contained, so we intersect
    // but the number of fully and partially contained boxes is smaller
    // than the number of boxes of A, so we cannot possible by contained, but
    // we cross
    if (_dontNeedFullDE9IM && r.first + r.second < a->boxIds.front().first &&
        r.first > 0) {
      // this is an incomplete matrix by design, specified to return true
      // for only intersects() and crosses1vs2()
      return util::geo::M1F1FFFFF2;
    }
  }

  auto ts = TIME();
  auto res = DE9IM(a->geom, b->geom);
  _stats[t].timeFullGeoCheckAreaLine += TOOK(ts);
  _stats[t].fullGeoChecksAreaLine++;

  return res;
}

// _____________________________________________________________________________
util::geo::DE9IMatrix Sweeper::DE9IMCheck(const Line* a, const Line* b,
                                          size_t t) const {
  _stats[t].totalComps++;
  // cheap equivalence check
  if (a == b || a->geom == b->geom) {
    // equivalent!
    return util::geo::M1FFF0FFF2;
  }

  if (_cfg.useBoxIds) {
    auto ts = TIME();
    auto r = boxIdIsect(a->boxIds, b->boxIds);
    _stats[t].timeBoxIdIsectLineLine += TOOK(ts);

    // no box shared, we cannot contain or intersect
    if (r.first + r.second == 0) return util::geo::MFF1FF0102;
  }

  auto ts = TIME();
  auto res = DE9IM(a->geom, b->geom);
  _stats[t].timeFullGeoCheckLineLine += TOOK(ts);
  _stats[t].fullGeoChecksLineLine++;

  return res;
}

// _____________________________________________________________________________
util::geo::DE9IMatrix Sweeper::DE9IMCheck(const LineSegment<int32_t>& a,
                                          const Area* b, size_t t) const {
  _stats[t].totalComps++;
  if (_cfg.useBoxIds) {
    auto ts = TIME();
    auto r = boxIdIsect({{1, 0}, {getBoxId(a.first), 0}}, b->boxIds);
    _stats[t].timeBoxIdIsectAreaLine += TOOK(ts);

    // all boxes of a are fully contained in b, we intersect and we are
    // contained
    if (r.first == 1) return util::geo::M1FF0FF212;

    // no box shared, we cannot contain or intersect
    if (r.first + r.second == 0) return util::geo::MFF1FF0212;
  }

  auto ts = TIME();
  auto res = DE9IM(I32XSortedLine(a), b->geom);
  _stats[t].timeFullGeoCheckAreaLine += TOOK(ts);
  _stats[t].fullGeoChecksAreaLine++;
  return res;
}

// _____________________________________________________________________________
util::geo::DE9IMatrix Sweeper::DE9IMCheck(const LineSegment<int32_t>& a,
                                          const LineSegment<int32_t>& b,
                                          size_t t) const {
  _stats[t].totalComps++;
  auto ts = TIME();

  // no need to do a full sweep for two simple lines with all the required
  // datastructures, just unroll the individual checks here

  auto r = util::geo::IntersectorLine<int32_t>::check(
      b, 32767, true, 32767, true, a, 32767, true, 32767, true);

  const bool weakIntersect = r;

  const bool strictIntersect = (r >> 0) & 1;
  const bool overlaps = (r >> 1) & 1;
  const bool crosses = (r >> 4) & 1;
  const bool strictIntersect2 = (r >> 5) & 1;
  const bool bFirstInA = (r >> 2) & 1;
  const bool bLastInA = (r >> 3) & 1;
  const bool aFirstInB = (r >> 6) & 1;
  const bool aLastInB = (r >> 7) & 1;

  const bool aInB = !crosses && !strictIntersect && weakIntersect;
  const bool bInA = !crosses && !strictIntersect2 && weakIntersect;

  bool aFirstOnBoundary = a.first == b.first || a.first == b.second;
  bool aLastOnBoundary = a.second == b.first || a.second == b.second;

  bool bFirstOnBoundary = b.first == a.first || b.first == a.second;
  bool bLastOnBoundary = b.second == a.first || b.second == a.second;

  uint16_t ii =
      overlaps ? util::geo::D1 : (crosses ? util::geo::D0 : util::geo::F);
  uint16_t ib = (bFirstInA || bLastInA) ? util::geo::D0 : util::geo::F;
  uint16_t ie = aInB ? util::geo::F : util::geo::D1;
  uint16_t bi =
      ((aFirstInB && !aFirstOnBoundary) || (aLastInB && !aLastOnBoundary))
          ? util::geo::D0
          : util::geo::F;
  uint16_t bb = (a.first == b.first || a.second == b.first ||
                 a.second == b.second || a.first == b.second)
                    ? util::geo::D0
                    : util::geo::F;
  uint16_t be =
      ((aFirstInB || aFirstOnBoundary) && (aLastInB || aLastOnBoundary))
          ? util::geo::F
          : util::geo::D0;
  uint16_t ei = bInA ? util::geo::F : util::geo::D1;
  uint16_t eb =
      ((bFirstInA || bFirstOnBoundary) && (bLastInA || bLastOnBoundary))
          ? util::geo::F
          : util::geo::D0;
  _stats[t].timeFullGeoCheckLineLine += TOOK(ts);
  _stats[t].fullGeoChecksLineLine++;

  return (ii << 0) | (ib << 2) | (ie << 4) | (bi << 6) | (bb << 8) |
         (be << 10) | (ei << 12) | (eb << 14);
}

// _____________________________________________________________________________
util::geo::DE9IMatrix Sweeper::DE9IMCheck(const LineSegment<int32_t>& a,
                                          const Line* b, size_t t) const {
  _stats[t].totalComps++;
  if (_cfg.useBoxIds) {
    auto ts = TIME();
    auto r = boxIdIsect({{1, 0}, {getBoxId(a.first), 0}}, b->boxIds);
    _stats[t].timeBoxIdIsectLineLine += TOOK(ts);

    // no box shared, we cannot contain or intersect
    if (r.first + r.second == 0) return util::geo::MFF1FF0102;
  }

  auto ts = TIME();
  auto res = DE9IM(I32XSortedLine(a), b->geom);
  _stats[t].timeFullGeoCheckLineLine += TOOK(ts);
  _stats[t].fullGeoChecksLineLine++;
  return res;
}

// _____________________________________________________________________________
util::geo::DE9IMatrix Sweeper::DE9IMCheck(const I32Point& a, const Line* b,
                                          size_t t) const {
  _stats[t].totalComps++;
  if (_cfg.useBoxIds) {
    auto ts = TIME();
    auto r = boxIdIsect({{1, 0}, {getBoxId(a), 0}}, b->boxIds);
    _stats[t].timeBoxIdIsectLinePoint += TOOK(ts);

    // no box shared, we cannot contain or intersect
    if (r.first + r.second == 0) return util::geo::MFF0FFF102;
  }

  auto ts = TIME();
  auto res = util::geo::DE9IM(a, b->geom);
  _stats[t].timeFullGeoCheckLinePoint += TOOK(ts);
  _stats[t].fullGeoChecksLinePoint++;

  return res;
}

// ____________________________________________________________________________
void Sweeper::writeRel(size_t t, const std::string& a, bool aSide,
                       const std::string& b, bool bSide,
                       const std::string& pred) {
  if (!_cfg.writeRelCb) return;

  auto ts = TIME();

  // in a non-self join, only write relations from the left to the right side
  if (_numSides == 2 && (aSide || !bSide)) return;

  _cfg.writeRelCb(t, a.c_str(), a.size(), b.c_str(), b.size(), pred.c_str(),
                  pred.size());

  _stats[t].timeWrite += TOOK(ts);
}

// ____________________________________________________________________________
void Sweeper::writeDE9IM(size_t t, const std::string& a, size_t aSub,
                         GeomOrigin aOrig, const std::string& b, size_t bSub,
                         GeomOrigin bOrig, util::geo::DE9IMatrix de9im,
                         bool expandB, bool selfExp) {
  selfExp = selfExp || (sameGeom(a, aOrig.side, b, bOrig.side) && aSub == bSub);

  if (!sameGeom(a, aOrig.side, b, bOrig.side) &&
      !(selfExp &&
        (b < a || (sameGeom(a, aOrig.side, b, bOrig.side) && bSub < aSub)))) {
    if ((bSub > 0 || aSub > 0)) {
      std::unique_lock<std::mutex> lock(_mutsDE9IM[t]);
      if (bSub > 0) {
        auto& m = _subDE9IM[bOrig.side][t][b];
        auto i = m.lower_bound(a);
        if (i == m.end() || i->first != a) {
          m.emplace_hint(i, a, de9im.transpose());
        } else if (aSub > 0) {
          i->second.elementwiseMax(de9im.transpose());
        } else {
          i->second.uniteRowGeoms(de9im.transpose());
        }
      }
      if (aSub > 0) {
        auto& m = _subDE9IM[aOrig.side][t][a];
        auto i = m.lower_bound(b);
        if (i == m.end() || i->first != b) {
          m.emplace_hint(i, b, de9im);
        } else if (bSub > 0) {
          i->second.elementwiseMax(de9im);
        } else {
          i->second.uniteRowGeoms(de9im);
        }
      }
    } else {
      if (_cfg.de9imFilter.matches(de9im)) {
        _relStats[t].de9im++;
        writeRel(t, a, aOrig.side, b, bOrig.side,
                 "\t" + de9im.toString() + "\t");
      }
      if (_cfg.de9imFilter.matches(de9im.transpose())) {
        _relStats[t].de9im++;
        writeRel(t, b, bOrig.side, a, aOrig.side,
                 "\t" + de9im.transpose().toString() + "\t");
      }
    }
  }

  // handle references

  if (!hasRefs(aOrig, bOrig)) return;

  const auto* referersA = _events[aOrig.side]->getRefs(aOrig.storeId, a, aSub);
  const auto* referersB = _events[bOrig.side]->getRefs(bOrig.storeId, b, bSub);

  if (expandB && referersB) {
    for (const auto& idB : *referersB) {
      writeDE9IM(t, a, aSub, aOrig, idB.first, idB.second, bOrig, de9im, true,
                 selfExp);
    }
  }

  // only expand the referers of a after b has been expanded completely,
  // otherwise pairs would be reached twice
  if (referersA) {
    for (const auto& idA : *referersA) {
      writeDE9IM(t, idA.first, idA.second, aOrig, b, bSub, bOrig, de9im, false,
                 selfExp);
    }
  }
}

// ____________________________________________________________________________
void Sweeper::writeDist(size_t t, const std::string& a, size_t aSub,
                        GeomOrigin aOrig, const std::string& b, size_t bSub,
                        GeomOrigin bOrig, double dist, bool expandB,
                        bool selfExp) {
  selfExp = selfExp || (sameGeom(a, aOrig.side, b, bOrig.side) && aSub == bSub);

  if (!sameGeom(a, aOrig.side, b, bOrig.side) &&
      !(selfExp &&
        (b < a || (sameGeom(a, aOrig.side, b, bOrig.side) && bSub < aSub)))) {
    if (bSub > 0 || aSub > 0) {
      std::unique_lock<std::mutex> lock(_mutsDistance[t]);

      if (bSub > 0) {
        auto& m = _subDistance[bOrig.side][t][b];
        auto i = m.lower_bound(a);
        if (i == m.end() || i->first != a) {
          m.emplace_hint(i, a, dist);
        } else if (dist < i->second) {
          i->second = dist;
        }
      }
      if (aSub > 0) {
        auto& m = _subDistance[aOrig.side][t][a];
        auto i = m.lower_bound(b);
        if (i == m.end() || i->first != b) {
          m.emplace_hint(i, b, dist);
        } else if (dist < i->second) {
          i->second = dist;
        }
      }
    } else {
      const auto& dStr = util::formatFloat(dist, 4);
      writeRel(t, a, aOrig.side, b, bOrig.side, "\t" + dStr + "\t");
      writeRel(t, b, bOrig.side, a, aOrig.side, "\t" + dStr + "\t");
    }
  }

  // handle references

  if (!hasRefs(aOrig, bOrig)) return;

  const auto* referersA = _events[aOrig.side]->getRefs(aOrig.storeId, a, aSub);
  const auto* referersB = _events[bOrig.side]->getRefs(bOrig.storeId, b, bSub);

  if (expandB && referersB) {
    for (const auto& idB : *referersB) {
      writeDist(t, a, aSub, aOrig, idB.first, idB.second, bOrig, dist, true,
                selfExp);
    }
  }

  // only expand the referers of a after b has been expanded completely,
  // otherwise pairs would be reached twice
  if (referersA) {
    for (const auto& idA : *referersA) {
      writeDist(t, idA.first, idA.second, aOrig, b, bSub, bOrig, dist, false,
                selfExp);
    }
  }
}

// ____________________________________________________________________________
void Sweeper::writeIntersect(size_t t, const std::string& a, size_t aSub,
                             GeomOrigin aOrig, const std::string& b,
                             size_t bSub, GeomOrigin bOrig, bool expandB,
                             bool selfExp) {
  selfExp = selfExp || (sameGeom(a, aOrig.side, b, bOrig.side) && aSub == bSub);

  if (!sameGeom(a, aOrig.side, b, bOrig.side) &&
      !(selfExp &&
        (b < a || (sameGeom(a, aOrig.side, b, bOrig.side) && bSub < aSub)))) {
    _relStats[t].intersects++;
    _relStats[t].intersects++;
    writeRel(t, a, aOrig.side, b, bOrig.side, _cfg.sepIsect);
    writeRel(t, b, bOrig.side, a, aOrig.side, _cfg.sepIsect);
  }

  if (!hasRefs(aOrig, bOrig)) return;

  // handle references

  const auto* referersA = _events[aOrig.side]->getRefs(aOrig.storeId, a, aSub);
  const auto* referersB = _events[bOrig.side]->getRefs(bOrig.storeId, b, bSub);

  if (expandB && referersB) {
    for (const auto& idB : *referersB) {
      writeIntersect(t, a, aSub, aOrig, idB.first, idB.second, bOrig, true,
                     selfExp);
    }
  }

  // only expand the referers of a after b has been expanded completely,
  // otherwise pairs would be reached twice
  if (referersA) {
    for (const auto& idA : *referersA) {
      writeIntersect(t, idA.first, idA.second, aOrig, b, bSub, bOrig, false,
                     selfExp);
    }
  }
}

// ____________________________________________________________________________
void Sweeper::selfCheck(const JobVal& cur, size_t t) {
  GeomId ref;
  if (cur.getType() == SELF_CHECK_AREA) {
    ref = _geomCache->getAreaId(cur.getId(), cur.storeId);
  } else if (cur.getType() == SELF_CHECK_LINE) {
    ref = _geomCache->getLineId(cur.getId(), cur.storeId);
  } else {
    throw std::runtime_error("Unsupported self check event type " +
                             std::to_string(cur.getType()));
  }

  selfCheck(ref.id, ref.subId, cur.origin(), cur.getType(), t);
}

// ____________________________________________________________________________
void Sweeper::selfCheck(const std::string& a, size_t subId, GeomOrigin origin,
                        GeomType type, size_t t) {
  if (_cfg.computeDE9IM) {
    if (type == SELF_CHECK_LINE)
      writeDE9IM(t, a, subId, origin, a, subId, origin, util::geo::M1FFF0FFF2);
    else if (type == SELF_CHECK_AREA)
      writeDE9IM(t, a, subId, origin, a, subId, origin, util::geo::M2FFF1FFF2);
    else if (type == SELF_CHECK_POINT)
      writeDE9IM(t, a, subId, origin, a, subId, origin, util::geo::M0FFFFFFF2);
    else {
      // LOG(WARN)
      // << "Input reference geometries not supported with DE-9IM computation";
    }
  } else if (_cfg.withinDist >= 0) {
    writeDist(t, a, subId, origin, a, subId, origin, 0);
  } else {
    writeIntersect(t, a, subId, origin, a, subId, origin);
    writeEquals(t, a, subId, origin, a, subId, origin);
    writeCovers(t, a, subId, origin, a, subId, origin);
    writeContains(t, a, subId, origin, a, subId, origin);
    writeNotCrosses(t, a, subId, origin, a, subId, origin);
  }
}

// ____________________________________________________________________________
void Sweeper::doDE9IMCheck(const JobVal cur, const JobVal sv, size_t t) {
  _checks[t]++;
  _curX[t] = cur.val;

  // every 10000 checks, update our position
  if (_checks[t] % 10000 == 0) _atomicCurX[t] = _curX[t];

  if (cur.getType() == SELF_CHECK || cur.getType() == SELF_CHECK_AREA ||
      cur.getType() == SELF_CHECK_LINE || cur.getType() == SELF_CHECK_POINT) {
    return selfCheck(cur, t);
  }

  if (cur.getType() == sv.getType() && cur.getId() == sv.getId() &&
      cur.storeId == sv.storeId && cur.side == sv.side)
    return;

  if (isPoint(cur.getType()) && isPoint(sv.getType())) {
    auto p1 = cur.point;
    auto p2 = sv.point;
    _stats[t].totalComps++;

    auto de9im = DE9IM(p1, p2);

    if (!de9im.disjoint()) {
      auto a = getPoint(cur, t);
      auto b = getPoint(sv, t);

      if (sameGeom(a->id, cur.side, b->id, sv.side))
        return;  // no self-checks in multigeometries

      writeDE9IM(t, a->id, a->subId, cur.origin(), b->id, b->subId, sv.origin(),
                 de9im);
    }
  } else if (isPoint(cur.getType()) && isArea(sv.getType())) {
    auto p = cur.point;

    std::shared_ptr<Area> a = getArea(sv, t);

    auto de9im = DE9IMCheck(p, a.get(), t);

    if (!de9im.disjoint()) {
      auto b = getPoint(cur, t);

      if (sameGeom(a->id, cur.side, b->id, sv.side))
        return;  // no self-checks in multigeometries

      writeDE9IM(t, b->id, b->subId, cur.origin(), a->id, a->subId, sv.origin(),
                 de9im);
    }
  } else if (isArea(cur.getType()) && isPoint(sv.getType())) {
    auto p = sv.point;
    std::shared_ptr<Area> a = getArea(cur, t);

    auto de9im = DE9IMCheck(p, a.get(), t).transpose();

    if (!de9im.disjoint()) {
      auto b = getPoint(sv, t);

      if (sameGeom(a->id, cur.side, b->id, sv.side))
        return;  // no self-checks in multigeometries

      writeDE9IM(t, a->id, a->subId, cur.origin(), b->id, b->subId, sv.origin(),
                 de9im);
    }
  } else if (isLine(cur.getType()) && isPoint(sv.getType())) {
    auto p = sv.point;

    if (isSimpleLine(cur.getType())) {
      auto de9im = DE9IMCheck(p, {cur.point, cur.point2}, t);

      if (!de9im.disjoint()) {
        auto a = getPoint(sv, t);

        auto ts = TIME();
        auto b = getSimpleLine(cur, t);
        _stats[t].timeGeoCacheRetrievalSimpleLine += TOOK(ts);

        if (sameGeom(a->id, cur.side, b->id, sv.side))
          return;  // no self-checks in multigeometries

        writeDE9IM(t, a->id, a->subId, sv.origin(), b->id, 0, cur.origin(),
                   de9im);
      }
    } else {
      auto ts = TIME();
      auto b = _geomCache->getLine(cur.getId(), cur.storeId);
      _stats[t].timeGeoCacheRetrievalLine += TOOK(ts);
      auto de9im = DE9IMCheck(p, b.get(), t);

      if (!de9im.disjoint()) {
        auto a = getPoint(sv, t);

        if (sameGeom(a->id, cur.side, b->id, sv.side))
          return;  // no self-checks in multigeometries

        writeDE9IM(t, a->id, a->subId, sv.origin(), b->id, b->subId,
                   cur.origin(), de9im);
      }
    }
  } else if (isLine(sv.getType()) && isPoint(cur.getType())) {
    auto p = cur.point;

    if (isSimpleLine(sv.getType())) {
      auto de9im = DE9IMCheck(p, {sv.point, sv.point2}, t);

      if (!de9im.disjoint()) {
        auto a = getPoint(cur, t);

        auto ts = TIME();
        auto b = getSimpleLine(sv, t);
        _stats[t].timeGeoCacheRetrievalSimpleLine += TOOK(ts);

        if (sameGeom(a->id, cur.side, b->id, sv.side))
          return;  // no self-checks in multigeometries

        writeDE9IM(t, a->id, a->subId, cur.origin(), b->id, 0, sv.origin(),
                   de9im);
      }
    } else {
      auto ts = TIME();
      auto b = _geomCache->getLine(sv.getId(), sv.storeId);
      _stats[t].timeGeoCacheRetrievalLine += TOOK(ts);
      auto de9im = DE9IMCheck(p, b.get(), t);

      if (!de9im.disjoint()) {
        auto a = getPoint(cur, t);

        if (sameGeom(a->id, cur.side, b->id, sv.side))
          return;  // no self-checks in multigeometries

        writeDE9IM(t, a->id, a->subId, cur.origin(), b->id, b->subId,
                   sv.origin(), de9im);
      }
    }
  } else if (sv.getType() == LINE && cur.getType() == LINE) {
    auto ts = TIME();
    auto a = _geomCache->getLine(sv.getId(), sv.storeId);
    auto b = _geomCache->getLine(cur.getId(), cur.storeId);
    _stats[t].timeGeoCacheRetrievalLine += TOOK(ts);

    if (sameGeom(a->id, cur.side, b->id, sv.side))
      return;  // no self-checks in multigeometries

    auto de9im = DE9IMCheck(a.get(), b.get(), t);

    if (!de9im.disjoint()) {
      writeDE9IM(t, a->id, a->subId, sv.origin(), b->id, b->subId, cur.origin(),
                 de9im);
    }
  } else if (isSimpleLine(sv.getType()) && isSimpleLine(cur.getType())) {
    auto de9im = DE9IMCheck({sv.point, sv.point2}, {cur.point, cur.point2}, t);

    if (!de9im.disjoint()) {
      auto ts = TIME();
      auto a = getSimpleLine(sv, t);
      auto b = getSimpleLine(cur, t);
      _stats[t].timeGeoCacheRetrievalSimpleLine += TOOK(ts);
      if (sameGeom(a->id, cur.side, b->id, sv.side))
        return;  // no self-checks in multigeometries
      writeDE9IM(t, a->id, 0, sv.origin(), b->id, 0, cur.origin(), de9im);
    }
  } else if (isSimpleLine(sv.getType()) && cur.getType() == LINE) {
    auto ts = TIME();
    auto a = getSimpleLine(sv, t);
    _stats[t].timeGeoCacheRetrievalSimpleLine += TOOK(ts);
    ts = TIME();
    auto b = _geomCache->getLine(cur.getId(), cur.storeId);
    _stats[t].timeGeoCacheRetrievalLine += TOOK(ts);

    if (sameGeom(a->id, cur.side, b->id, sv.side))
      return;  // no self-checks in multigeometries

    auto de9im = DE9IMCheck({sv.point, sv.point2}, b.get(), t);

    if (!de9im.disjoint()) {
      writeDE9IM(t, a->id, 0, sv.origin(), b->id, b->subId, cur.origin(),
                 de9im);
    }
  } else if (sv.getType() == LINE && isSimpleLine(cur.getType())) {
    auto ts = TIME();
    auto a = _geomCache->getLine(sv.getId(), sv.storeId);
    _stats[t].timeGeoCacheRetrievalLine += TOOK(ts);
    ts = TIME();
    auto b = getSimpleLine(cur, t);
    _stats[t].timeGeoCacheRetrievalSimpleLine += TOOK(ts);

    if (sameGeom(a->id, cur.side, b->id, sv.side))
      return;  // no self-checks in multigeometries

    auto de9im = DE9IMCheck({cur.point, cur.point2}, a.get(), t);

    if (!de9im.disjoint()) {
      writeDE9IM(t, a->id, a->subId, sv.origin(), b->id, 0, cur.origin(),
                 de9im.transpose());
    }
  } else if (isArea(sv.getType()) && isArea(cur.getType())) {
    std::shared_ptr<Area> a = getArea(cur, t);
    std::shared_ptr<Area> b = getArea(sv, t);

    if (sameGeom(a->id, cur.side, b->id, sv.side))
      return;  // no self-checks in multigeometries

    auto de9im = DE9IMCheck(a.get(), b.get(), t);

    if (!de9im.disjoint()) {
      writeDE9IM(t, a->id, a->subId, cur.origin(), b->id, b->subId, sv.origin(),
                 de9im);
    }
  } else if (sv.getType() == LINE && isArea(cur.getType())) {
    auto ts = TIME();
    auto a = _geomCache->getLine(sv.getId(), sv.storeId);
    _stats[t].timeGeoCacheRetrievalLine += TOOK(ts);

    std::shared_ptr<Area> b = getArea(cur, t);

    if (sameGeom(a->id, cur.side, b->id, sv.side))
      return;  // no self-checks in multigeometries

    auto de9im = DE9IMCheck(a.get(), b.get(), t);

    if (!de9im.disjoint()) {
      writeDE9IM(t, a->id, a->subId, sv.origin(), b->id, b->subId, cur.origin(),
                 de9im);
    }
  } else if (isArea(sv.getType()) && cur.getType() == LINE) {
    std::shared_ptr<Area> a = getArea(sv, t);

    auto ts = TIME();
    auto b = _geomCache->getLine(cur.getId(), cur.storeId);
    _stats[t].timeGeoCacheRetrievalLine += TOOK(ts);

    if (sameGeom(a->id, cur.side, b->id, sv.side))
      return;  // no self-checks in multigeometries

    auto de9im = DE9IMCheck(b.get(), a.get(), t);

    if (!de9im.disjoint()) {
      writeDE9IM(t, a->id, a->subId, sv.origin(), b->id, b->subId, cur.origin(),
                 de9im.transpose());
    }
  } else if (isSimpleLine(sv.getType()) && isArea(cur.getType())) {
    auto ts = TIME();
    auto a = getSimpleLine(sv, t);
    _stats[t].timeGeoCacheRetrievalSimpleLine += TOOK(ts);

    std::shared_ptr<Area> b = getArea(cur, t);

    if (sameGeom(a->id, cur.side, b->id, sv.side))
      return;  // no self-checks in multigeometries

    auto de9im = DE9IMCheck({sv.point, sv.point2}, b.get(), t);

    if (!de9im.disjoint()) {
      writeDE9IM(t, a->id, 0, sv.origin(), b->id, b->subId, cur.origin(),
                 de9im);
    }
  } else if (isArea(sv.getType()) && isSimpleLine(cur.getType())) {
    std::shared_ptr<Area> a = getArea(sv, t);

    auto ts = TIME();
    auto b = getSimpleLine(cur, t);
    _stats[t].timeGeoCacheRetrievalSimpleLine += TOOK(ts);

    if (sameGeom(a->id, cur.side, b->id, sv.side))
      return;  // no self-checks in multigeometries

    auto de9im = DE9IMCheck({cur.point, cur.point2}, a.get(), t);

    if (!de9im.disjoint()) {
      writeDE9IM(t, a->id, a->subId, sv.origin(), b->id, 0, cur.origin(),
                 de9im.transpose());
    }
  }
}

// ____________________________________________________________________________
void Sweeper::doDistCheck(const JobVal cur, const JobVal sv, size_t t) {
  const bool euclidean = _cfg.euclideanDist && !_cfg.haversineApprox;
  _checks[t]++;
  _curX[t] = cur.val;

  // every 10000 checks, update our position
  if (_checks[t] % 10000 == 0) _atomicCurX[t] = _curX[t];

  if (cur.getType() == SELF_CHECK || cur.getType() == SELF_CHECK_AREA ||
      cur.getType() == SELF_CHECK_LINE || cur.getType() == SELF_CHECK_POINT) {
    return selfCheck(cur, t);
  }

  if (cur.getType() == sv.getType() && cur.getId() == sv.getId() &&
      cur.storeId == sv.storeId && cur.side == sv.side)
    return;

  if (isPoint(cur.getType()) && isPoint(sv.getType())) {
    auto p1 = cur.point;
    auto p2 = sv.point;

    auto dist = euclidean ? euclideanDist(p1, p2, _cfg.withinDist) / PREC
                          : meterDist(p1, p2, _cfg.withinDist);

    if (dist <= _cfg.withinDist) {
      auto a = getPoint(cur, t);
      auto b = getPoint(sv, t);

      // no self checks
      if (sameGeom(a->id, cur.side, b->id, sv.side)) return;

      writeDist(t, a->id, a->subId, cur.origin(), b->id, b->subId, sv.origin(),
                dist);
    }
  } else if (isPoint(cur.getType()) && isArea(sv.getType())) {
    auto p = cur.point;

    std::shared_ptr<Area> a = getArea(sv, t);
    auto b = getPoint(cur, t);

    double dist = distCheck(p, b.get(), a.get(), cur.origin(), sv.origin(), t);

    if (dist <= _cfg.withinDist) {
      writeDist(t, a->id, a->subId, sv.origin(), b->id, b->subId, cur.origin(),
                dist);
    }
  } else if (isArea(cur.getType()) && isPoint(sv.getType())) {
    auto p = sv.point;

    std::shared_ptr<Area> a = getArea(cur, t);
    auto b = getPoint(sv, t);

    double dist = distCheck(p, b.get(), a.get(), sv.origin(), cur.origin(), t);

    if (dist <= _cfg.withinDist) {
      writeDist(t, a->id, a->subId, cur.origin(), b->id, b->subId, sv.origin(),
                dist);
    }
  } else if (isLine(cur.getType()) && isPoint(sv.getType())) {
    auto p = sv.point;

    double dist = std::numeric_limits<double>::max();

    if (isSimpleLine(cur.getType())) {
      dist = distCheck(p, {cur.point, cur.point2}, t);

      if (dist <= _cfg.withinDist) {
        auto a = getPoint(sv, t);
        auto b = getSimpleLine(cur, t);
        writeDist(t, a->id, a->subId, sv.origin(), b->id, 0, cur.origin(),
                  dist);
      }
    } else {
      auto b = _geomCache->getLine(cur.getId(), cur.storeId);
      auto a = getPoint(sv, t);
      dist = distCheck(p, a.get(), b.get(), sv.origin(), cur.origin(), t);

      if (dist <= _cfg.withinDist) {
        writeDist(t, a->id, a->subId, sv.origin(), b->id, b->subId,
                  cur.origin(), dist);
      }
    }
  } else if (isLine(sv.getType()) && isPoint(cur.getType())) {
    auto p = cur.point;

    double dist = std::numeric_limits<double>::max();

    if (isSimpleLine(sv.getType())) {
      dist = distCheck(p, {sv.point, sv.point2}, t);

      if (dist <= _cfg.withinDist) {
        auto a = getPoint(cur, t);
        auto b = getSimpleLine(sv, t);
        writeDist(t, a->id, a->subId, cur.origin(), b->id, 0, sv.origin(),
                  dist);
      }
    } else {
      auto b = _geomCache->getLine(sv.getId(), sv.storeId);
      auto a = getPoint(cur, t);

      dist = distCheck(p, a.get(), b.get(), cur.origin(), sv.origin(), t);

      if (dist <= _cfg.withinDist) {
        writeDist(t, a->id, a->subId, cur.origin(), b->id, b->subId,
                  sv.origin(), dist);
      }
    }
  } else if (sv.getType() == LINE && cur.getType() == LINE) {
    auto a = _geomCache->getLine(sv.getId(), sv.storeId);
    auto b = _geomCache->getLine(cur.getId(), cur.storeId);

    // no expensive self checks for multi geoms
    if (sameGeom(a->id, cur.side, b->id, sv.side)) return;

    auto dist = distCheck(a.get(), b.get(), sv.origin(), cur.origin(), t);

    if (dist <= _cfg.withinDist) {
      writeDist(t, a->id, a->subId, sv.origin(), b->id, b->subId, cur.origin(),
                dist);
    }
  } else if (isSimpleLine(sv.getType()) && isSimpleLine(cur.getType())) {
    auto dist = distCheck({sv.point, sv.point2}, {cur.point, cur.point2}, t);

    if (dist <= _cfg.withinDist) {
      auto a = getSimpleLine(sv, t);
      auto b = getSimpleLine(cur, t);
      writeDist(t, a->id, 0, sv.origin(), b->id, 0, cur.origin(), dist);
    }
  } else if (isSimpleLine(sv.getType()) && cur.getType() == LINE) {
    auto a = getSimpleLine(sv, t);
    auto b = _geomCache->getLine(cur.getId(), cur.storeId);
    auto dist = distCheck({sv.point, sv.point2}, b.get(), t);

    if (dist <= _cfg.withinDist) {
      writeDist(t, a->id, 0, sv.origin(), b->id, b->subId, cur.origin(), dist);
    }
  } else if (sv.getType() == LINE && isSimpleLine(cur.getType())) {
    auto a = _geomCache->getLine(sv.getId(), sv.storeId);

    auto dist = distCheck({cur.point, cur.point2}, a.get(), t);

    if (dist <= _cfg.withinDist) {
      auto b = getSimpleLine(cur, t);
      writeDist(t, a->id, a->subId, sv.origin(), b->id, 0, cur.origin(), dist);
    }
  } else if (isArea(sv.getType()) && isArea(cur.getType())) {
    std::shared_ptr<Area> a = getArea(cur, t);
    std::shared_ptr<Area> b = getArea(sv, t);

    // no expensive self checks for multi geoms
    if (sameGeom(a->id, cur.side, b->id, sv.side)) return;

    auto dist = distCheck(a.get(), b.get(), cur.origin(), sv.origin(), t);

    if (dist <= _cfg.withinDist) {
      writeDist(t, a->id, a->subId, cur.origin(), b->id, b->subId, sv.origin(),
                dist);
    }
  } else if (sv.getType() == LINE && isArea(cur.getType())) {
    auto a = _geomCache->getLine(sv.getId(), sv.storeId);

    std::shared_ptr<Area> b = getArea(cur, t);

    // no expensive self checks for multi geoms
    if (sameGeom(a->id, cur.side, b->id, sv.side)) return;

    auto dist = distCheck(a.get(), b.get(), sv.origin(), cur.origin(), t);

    if (dist <= _cfg.withinDist) {
      writeDist(t, a->id, a->subId, sv.origin(), b->id, b->subId, cur.origin(),
                dist);
    }
  } else if (isArea(sv.getType()) && cur.getType() == LINE) {
    std::shared_ptr<Area> a = getArea(sv, t);

    auto b = _geomCache->getLine(cur.getId(), cur.storeId);

    // no expensive self checks for multi geoms
    if (sameGeom(a->id, cur.side, b->id, sv.side)) return;

    auto dist = distCheck(b.get(), a.get(), cur.origin(), sv.origin(), t);

    if (dist <= _cfg.withinDist) {
      writeDist(t, a->id, a->subId, sv.origin(), b->id, b->subId, cur.origin(),
                dist);
    }
  } else if (isSimpleLine(sv.getType()) && isArea(cur.getType())) {
    std::shared_ptr<Area> b = getArea(cur, t);

    auto dist = distCheck({sv.point, sv.point2}, b.get(), t);

    if (dist <= _cfg.withinDist) {
      auto a = getSimpleLine(sv, t);
      writeDist(t, a->id, 0, sv.origin(), b->id, b->subId, cur.origin(), dist);
    }
  } else if (isArea(sv.getType()) && isSimpleLine(cur.getType())) {
    std::shared_ptr<Area> a = getArea(sv, t);

    auto dist = distCheck({cur.point, cur.point2}, a.get(), t);

    if (dist <= _cfg.withinDist) {
      auto b = getSimpleLine(cur, t);
      writeDist(t, a->id, a->subId, sv.origin(), b->id, 0, cur.origin(), dist);
    }
  }
}

// ____________________________________________________________________________
void Sweeper::doCheck(const JobVal cur, const JobVal sv, size_t t) {
  _checks[t]++;
  _curX[t] = cur.val;

  // every 10000 checks, update our position
  if (_checks[t] % 10000 == 0) _atomicCurX[t] = _curX[t];

  if (cur.getType() == SELF_CHECK || cur.getType() == SELF_CHECK_AREA ||
      cur.getType() == SELF_CHECK_LINE || cur.getType() == SELF_CHECK_POINT) {
    return selfCheck(cur, t);
  }

  if (cur.getType() == sv.getType() && cur.getId() == sv.getId() &&
      cur.storeId == sv.storeId && cur.side == sv.side)
    return;

  if (isArea(cur.getType()) && isArea(sv.getType())) {
    std::shared_ptr<Area> a = getArea(cur, t);
    std::shared_ptr<Area> b = getArea(sv, t);

    if (sameGeom(a->id, cur.side, b->id, sv.side))
      return;  // no self-checks in multigeometries

    _stats[t].areaCmps++;
    _stats[t].areaSizeSum += std::max(a->geom.area(), b->geom.area());

    _stats[t].anchorSum += std::max(a->geom.size() / 2, b->geom.size() / 2);

    _stats[t].totalComps++;

    auto res = DE9IMCheck(a.get(), b.get(), t);

    // intersects
    if (res.intersects()) {
      writeIntersect(t, a->id, a->subId, cur.origin(), b->id, b->subId,
                     sv.origin());
    }

    const bool equalArea =
        res.coveredBy() &&
        fabs(a->geom.area() - b->geom.area()) < util::geo::EPSILON;
    const bool bWithinA = res.contains() || equalArea;
    const bool bCoveredByA = res.covers() || equalArea;

    // contained
    if (res.within()) {
      writeContains(t, b->id, b->subId, sv.origin(), a->id, a->subId,
                    cur.origin());
    }
    if (bWithinA) {
      writeContains(t, a->id, a->subId, cur.origin(), b->id, b->subId,
                    sv.origin());
    }

    // covered
    if (res.coveredBy()) {
      writeCovers(t, b->id, b->subId, sv.origin(), a->id, a->subId,
                  cur.origin());
    }
    if (bCoveredByA) {
      writeCovers(t, a->id, a->subId, cur.origin(), b->id, b->subId,
                  sv.origin());
    }

    // equals
    if (res.coveredBy() && bCoveredByA) {
      writeEquals(t, a->id, a->subId, cur.origin(), b->id, b->subId,
                  sv.origin());
    }

    // touches
    if (res.touches()) {
      writeTouches(t, a->id, a->subId, cur.origin(), b->id, b->subId,
                   sv.origin());
    } else if (res.intersects()) {
      // if a (or b) is not a multi-geom, and is completey covered, we wont
      // be finding a touch as we assume non-self-intersecting geoms
      const bool aCovered = !_events[cur.side]->isRefed(cur.storeId, a->id) &&
                            a->subId == 0 && res.coveredBy();
      const bool bCovered = !_events[sv.side]->isRefed(sv.storeId, b->id) &&
                            b->subId == 0 && bCoveredByA;
      if (!aCovered && !bCovered) {
        writeNotTouches(t, a->id, a->subId, cur.origin(), b->id, b->subId,
                        sv.origin());
      }
    }

    // overlaps
    if (res.overlaps02()) {
      writeOverlaps(t, a->id, a->subId, cur.origin(), b->id, b->subId,
                    sv.origin());
    }
  } else if (cur.getType() == LINE && isArea(sv.getType())) {
    std::shared_ptr<Area> b = getArea(sv, t);

    auto ts = TIME();
    auto a = _geomCache->getLine(cur.getId(), cur.storeId);
    _stats[t].timeGeoCacheRetrievalLine += TOOK(ts);

    if (sameGeom(a->id, cur.side, b->id, sv.side))
      return;  // no self-checks in multigeometries

    _stats[t].areaCmps++;
    _stats[t].areaSizeSum += b->geom.area();

    _stats[t].lineCmps++;
    _stats[t].lineLenSum += a->geom.length();

    _stats[t].anchorSum += std::max(a->geom.size() / 2, b->geom.size() / 2);

    _stats[t].totalComps++;

    auto res = DE9IMCheck(a.get(), b.get(), t);

    // intersects
    if (res.intersects()) {
      writeIntersect(t, b->id, b->subId, sv.origin(), a->id, a->subId,
                     cur.origin());
    }

    // contains
    if (res.within()) {
      writeContains(t, b->id, b->subId, sv.origin(), a->id, a->subId,
                    cur.origin());
    }

    // covers
    if (res.coveredBy()) {
      writeCovers(t, b->id, b->subId, sv.origin(), a->id, a->subId,
                  cur.origin());
    }

    // touches
    if (res.touches()) {
      writeTouches(t, a->id, a->subId, cur.origin(), b->id, b->subId,
                   sv.origin());
    } else if (res.intersects()) {
      // if a is not a multi-geom, and is completey covered, we wont
      // be finding a touch as we assume non-self-intersecting geoms
      if (_events[cur.side]->isRefed(cur.storeId, a->id) ||
          !(a->subId == 0 && res.coveredBy())) {
        writeNotTouches(t, a->id, a->subId, cur.origin(), b->id, b->subId,
                        sv.origin());
      }
    }

    // crosses
    if (res.crosses1vs2()) {
      writeCrossesOneWay(t, a->id, a->subId, cur.origin(), b->id, b->subId,
                         sv.origin());
    }
  } else if (isSimpleLine(cur.getType()) && isArea(sv.getType())) {
    std::shared_ptr<Area> b = getArea(sv, t);

    auto ts = TIME();
    auto a = getSimpleLine(cur, t);
    _stats[t].timeGeoCacheRetrievalSimpleLine += TOOK(ts);

    if (sameGeom(a->id, cur.side, b->id, sv.side))
      return;  // no self-checks in multigeometries

    _stats[t].areaCmps++;
    _stats[t].areaSizeSum += b->geom.area();

    _stats[t].lineCmps++;
    _stats[t].lineLenSum += util::geo::dist(cur.point, cur.point2);

    _stats[t].anchorSum += std::max((size_t)2, b->geom.size() / 2);

    _stats[t].totalComps++;

    auto res = DE9IMCheck({cur.point, cur.point2}, b.get(), t);

    // intersects
    if (res.intersects()) {
      writeIntersect(t, a->id, 0, cur.origin(), b->id, b->subId, sv.origin());
    }

    // contains
    if (res.within()) {
      writeContains(t, b->id, b->subId, sv.origin(), a->id, 0, cur.origin());
    }

    // covers
    if (res.coveredBy()) {
      writeCovers(t, b->id, b->subId, sv.origin(), a->id, 0, cur.origin());
    }

    // touches
    if (res.touches()) {
      writeTouches(t, a->id, 0, cur.origin(), b->id, b->subId, sv.origin());
    } else if (res.intersects()) {
      if (_events[cur.side]->isRefed(cur.storeId, a->id) ||
          !(res.coveredBy())) {
        writeNotTouches(t, a->id, 0, cur.origin(), b->id, b->subId,
                        sv.origin());
      }
    }

    // crosses
    if (res.crosses1vs2()) {
      writeCrossesOneWay(t, a->id, 0, cur.origin(), b->id, b->subId,
                         sv.origin());
    }
  } else if (isArea(cur.getType()) && sv.getType() == LINE) {
    std::shared_ptr<Area> a = getArea(cur, t);

    auto ts = TIME();
    auto b = _geomCache->getLine(sv.getId(), sv.storeId);
    _stats[t].timeGeoCacheRetrievalLine += TOOK(ts);

    if (sameGeom(a->id, cur.side, b->id, sv.side))
      return;  // no self-checks in multigeometries

    _stats[t].areaCmps++;
    _stats[t].areaSizeSum += a->geom.area();

    _stats[t].lineCmps++;
    _stats[t].lineLenSum += b->geom.length();

    _stats[t].anchorSum += std::max(a->geom.size() / 2, b->geom.size() / 2);

    _stats[t].totalComps++;

    auto res = DE9IMCheck(b.get(), a.get(), t);

    // intersects
    if (res.intersects()) {
      writeIntersect(t, a->id, a->subId, cur.origin(), b->id, b->subId,
                     sv.origin());
    }

    // contains
    if (res.within()) {
      writeContains(t, a->id, a->subId, cur.origin(), b->id, b->subId,
                    sv.origin());
    }

    // covers
    if (res.coveredBy()) {
      writeCovers(t, a->id, a->subId, cur.origin(), b->id, b->subId,
                  sv.origin());
    }

    // touches
    if (res.touches()) {
      writeTouches(t, a->id, a->subId, cur.origin(), b->id, b->subId,
                   sv.origin());
    } else if (res.intersects()) {
      // if b is not a multi-geom, and is completey covered, we wont
      // be finding a touch as we assume non-self-intersecting geoms
      if (_events[cur.side]->isRefed(cur.storeId, a->id) ||
          !(b->subId == 0 && res.coveredBy())) {
        writeNotTouches(t, a->id, a->subId, cur.origin(), b->id, b->subId,
                        sv.origin());
      }
    }

    // crosses
    if (res.crosses1vs2()) {
      writeCrossesOneWay(t, b->id, b->subId, sv.origin(), a->id, a->subId,
                         cur.origin());
    }
  } else if (isArea(cur.getType()) && isSimpleLine(sv.getType())) {
    std::shared_ptr<Area> a = getArea(cur, t);

    auto ts = TIME();
    auto b = getSimpleLine(sv, t);
    _stats[t].timeGeoCacheRetrievalSimpleLine += TOOK(ts);

    _stats[t].areaCmps++;
    _stats[t].areaSizeSum += a->geom.area();

    _stats[t].lineCmps++;
    _stats[t].lineLenSum += util::geo::dist(sv.point, sv.point2);

    _stats[t].anchorSum += std::max(a->geom.size() / 2, (size_t)2);

    _stats[t].totalComps++;

    auto res = DE9IMCheck({sv.point, sv.point2}, a.get(), t);

    // intersects
    if (res.intersects()) {
      writeIntersect(t, a->id, a->subId, cur.origin(), b->id, 0, sv.origin());
    }

    // contains
    if (res.within()) {
      writeContains(t, a->id, a->subId, cur.origin(), b->id, 0, sv.origin());
    }

    // covers
    if (res.coveredBy()) {
      writeCovers(t, a->id, a->subId, cur.origin(), b->id, 0, sv.origin());
    }

    // touches
    if (res.touches()) {
      writeTouches(t, a->id, a->subId, cur.origin(), b->id, 0, sv.origin());
    } else if (res.intersects()) {
      if (_events[cur.side]->isRefed(cur.storeId, a->id) || !res.coveredBy()) {
        writeNotTouches(t, a->id, a->subId, cur.origin(), b->id, 0,
                        sv.origin());
      }
    }

    // crosses
    if (res.crosses1vs2()) {
      writeCrossesOneWay(t, b->id, 0, sv.origin(), a->id, a->subId,
                         cur.origin());
    }
  } else if (cur.getType() == LINE && sv.getType() == LINE) {
    auto ts = TIME();
    auto a = _geomCache->getLine(cur.getId(), cur.storeId);
    auto b = _geomCache->getLine(sv.getId(), sv.storeId);
    _stats[t].timeGeoCacheRetrievalLine += TOOK(ts);

    if (sameGeom(a->id, cur.side, b->id, sv.side))
      return;  // no self-checks in multigeometries

    _stats[t].lineCmps++;
    _stats[t].lineLenSum += std::max(a->geom.length(), b->geom.length());

    _stats[t].anchorSum += std::max(a->geom.size() / 2, b->geom.size() / 2);

    _stats[t].totalComps++;

    auto res = DE9IMCheck(a.get(), b.get(), t);

    // intersects
    if (res.intersects()) {
      writeIntersect(t, a->id, a->subId, cur.origin(), b->id, b->subId,
                     sv.origin());
    }

    // covers
    if (res.coveredBy()) {
      writeNotCrosses(t, a->id, a->subId, cur.origin(), b->id, b->subId,
                      sv.origin());
      if (a->subId == 0)
        writeNotOverlaps(t, a->id, a->subId, cur.origin(), b->id, b->subId,
                         sv.origin());

      writeCovers(t, b->id, b->subId, sv.origin(), a->id, a->subId,
                  cur.origin());
    }
    if (res.covers()) {
      writeNotCrosses(t, b->id, b->subId, sv.origin(), a->id, a->subId,
                      cur.origin());
      if (b->subId == 0)
        writeNotOverlaps(t, b->id, b->subId, sv.origin(), a->id, a->subId,
                         cur.origin());

      writeCovers(t, a->id, a->subId, cur.origin(), b->id, b->subId,
                  sv.origin());
    }

    if (res.coveredBy() && res.covers()) {
      // both lines were equivalent
      writeEquals(t, a->id, a->subId, cur.origin(), b->id, b->subId,
                  sv.origin());
    }

    // contains
    if (res.within()) {
      writeContains(t, b->id, b->subId, sv.origin(), a->id, a->subId,
                    cur.origin());
    }
    if (res.contains()) {
      writeContains(t, a->id, a->subId, cur.origin(), b->id, b->subId,
                    sv.origin());
    }

    // touches
    if (res.touches()) {
      writeTouches(t, a->id, a->subId, cur.origin(), b->id, b->subId,
                   sv.origin());
    } else if (res.intersects()) {
      writeNotTouches(t, a->id, a->subId, cur.origin(), b->id, b->subId,
                      sv.origin());
    }

    // crosses
    if (res.crosses1vs1()) {
      writeNotOverlaps(t, a->id, a->subId, cur.origin(), b->id, b->subId,
                       sv.origin());
      writeCrosses(t, a->id, a->subId, cur.origin(), b->id, b->subId,
                   sv.origin());
    }

    // overlaps
    if (res.overlaps1()) {
      if (!res.coveredBy())
        writeNotCrosses(t, a->id, a->subId, cur.origin(), b->id, b->subId,
                        sv.origin());
      writeOverlaps(t, a->id, a->subId, cur.origin(), b->id, b->subId,
                    sv.origin());
    }
  } else if (cur.getType() == LINE && isSimpleLine(sv.getType())) {
    auto ts = TIME();
    auto a = _geomCache->getLine(cur.getId(), cur.storeId);
    auto b = getSimpleLine(sv, t);
    _stats[t].timeGeoCacheRetrievalSimpleLine += TOOK(ts);

    _stats[t].lineCmps++;
    _stats[t].lineLenSum +=
        std::max(a->geom.length(), util::geo::dist(sv.point, sv.point2));

    _stats[t].anchorSum += std::max(a->geom.size() / 2, (size_t)2);

    _stats[t].totalComps++;

    auto res = DE9IMCheck({sv.point, sv.point2}, a.get(), t).transpose();

    // intersects
    if (res.intersects()) {
      writeIntersect(t, a->id, a->subId, cur.origin(), b->id, 0, sv.origin());
    }

    // covers
    if (res.coveredBy()) {
      writeCovers(t, b->id, 0, sv.origin(), a->id, a->subId, cur.origin());
      writeNotCrosses(t, a->id, a->subId, cur.origin(), b->id, 0, sv.origin());
    }
    if (res.covers()) {
      writeNotCrosses(t, b->id, 0, sv.origin(), a->id, a->subId, cur.origin());
      writeCovers(t, a->id, a->subId, cur.origin(), b->id, 0, sv.origin());
      writeNotOverlaps(t, b->id, 0, sv.origin(), a->id, a->subId, cur.origin());
    }

    if (res.coveredBy() && res.covers()) {
      // both lines were equivalent
      writeEquals(t, a->id, a->subId, cur.origin(), b->id, 0, sv.origin());
    }

    // contains
    if (res.within()) {
      writeContains(t, b->id, 0, sv.origin(), a->id, a->subId, cur.origin());
    }
    if (res.contains()) {
      writeContains(t, a->id, a->subId, cur.origin(), b->id, 0, sv.origin());
    }

    // touches
    if (res.touches()) {
      writeTouches(t, a->id, a->subId, cur.origin(), b->id, 0, sv.origin());
    } else if (res.intersects()) {
      writeNotTouches(t, a->id, a->subId, cur.origin(), b->id, 0, sv.origin());
    }

    // crosses
    if (res.crosses1vs1()) {
      writeNotOverlaps(t, a->id, a->subId, cur.origin(), b->id, 0, sv.origin());
      writeCrosses(t, a->id, a->subId, cur.origin(), b->id, 0, sv.origin());
    }

    // overlaps
    if (res.overlaps1()) {
      if (!res.coveredBy())
        writeNotCrosses(t, a->id, a->subId, cur.origin(), b->id, 0,
                        sv.origin());
      writeOverlaps(t, a->id, a->subId, cur.origin(), b->id, 0, sv.origin());
    }
  } else if (isSimpleLine(cur.getType()) && sv.getType() == LINE) {
    auto ts = TIME();
    auto a = getSimpleLine(cur, t);
    _stats[t].timeGeoCacheRetrievalSimpleLine += TOOK(ts);
    ts = TIME();
    auto b = _geomCache->getLine(sv.getId(), sv.storeId);
    _stats[t].timeGeoCacheRetrievalLine += TOOK(ts);

    _stats[t].lineCmps++;
    _stats[t].lineLenSum +=
        std::max(b->geom.length(), util::geo::dist(cur.point, cur.point2));

    _stats[t].anchorSum += std::max(b->geom.size() / 2, (size_t)2);

    _stats[t].totalComps++;

    auto res = DE9IMCheck({cur.point, cur.point2}, b.get(), t);

    // intersects
    if (res.intersects()) {
      writeIntersect(t, a->id, 0, cur.origin(), b->id, b->subId, sv.origin());
    }

    // covers
    if (res.coveredBy()) {
      writeNotCrosses(t, a->id, 0, cur.origin(), b->id, b->subId, sv.origin());
      writeCovers(t, b->id, b->subId, sv.origin(), a->id, 0, cur.origin());

      writeNotOverlaps(t, a->id, 0, cur.origin(), b->id, b->subId, sv.origin());
    }
    if (res.covers()) {
      writeCovers(t, a->id, 0, cur.origin(), b->id, b->subId, sv.origin());
      writeNotCrosses(t, b->id, b->subId, sv.origin(), a->id, 0, cur.origin());
    }

    if (res.coveredBy() && res.covers()) {
      writeEquals(t, a->id, 0, cur.origin(), b->id, b->subId, sv.origin());
    }

    // contains
    if (res.within()) {
      writeContains(t, b->id, b->subId, sv.origin(), a->id, 0, cur.origin());
    }
    if (res.contains()) {
      writeContains(t, a->id, 0, cur.origin(), b->id, b->subId, sv.origin());
    }

    // touches
    if (res.touches()) {
      writeTouches(t, a->id, 0, cur.origin(), b->id, b->subId, sv.origin());
    } else if (res.intersects()) {
      writeNotTouches(t, a->id, 0, cur.origin(), b->id, b->subId, sv.origin());
    }

    // crosses
    if (res.crosses1vs1()) {
      writeNotOverlaps(t, a->id, 0, cur.origin(), b->id, b->subId, sv.origin());
      writeCrosses(t, a->id, 0, cur.origin(), b->id, b->subId, sv.origin());
    }

    // overlaps
    if (res.overlaps1()) {
      if (!res.coveredBy())
        writeNotCrosses(t, a->id, 0, cur.origin(), b->id, b->subId,
                        sv.origin());
      writeOverlaps(t, a->id, 0, cur.origin(), b->id, b->subId, sv.origin());
    }
  } else if (isSimpleLine(cur.getType()) && isSimpleLine(sv.getType())) {
    auto ts = TIME();
    auto a = getSimpleLine(cur, t);
    auto b = getSimpleLine(sv, t);
    _stats[t].timeGeoCacheRetrievalSimpleLine += TOOK(ts);

    _stats[t].lineCmps++;
    _stats[t].lineLenSum += std::max(util::geo::dist(cur.point, cur.point2),
                                     util::geo::dist(sv.point, sv.point2));

    _stats[t].anchorSum += 2;

    _stats[t].totalComps++;

    auto res = DE9IMCheck({cur.point, cur.point2}, {sv.point, sv.point2}, t);

    if (res.intersects()) {
      writeIntersect(t, a->id, 0, cur.origin(), b->id, 0, sv.origin());
    }

    // covers
    if (res.coveredBy()) {
      writeCovers(t, b->id, 0, sv.origin(), a->id, 0, cur.origin());
    }
    if (res.covers()) {
      writeCovers(t, a->id, 0, cur.origin(), b->id, 0, sv.origin());
    }
    if (res.coveredBy() && res.covers()) {
      writeEquals(t, a->id, 0, cur.origin(), b->id, 0, sv.origin());
    }

    // contains
    if (res.within()) {
      writeContains(t, b->id, 0, sv.origin(), a->id, 0, cur.origin());
    }
    if (res.contains()) {
      writeContains(t, a->id, 0, cur.origin(), b->id, 0, sv.origin());
    }

    // touches
    if (res.touches()) {
      writeTouches(t, a->id, 0, cur.origin(), b->id, 0, sv.origin());
    }

    // crosses
    if (res.crosses1vs1()) {
      writeCrosses(t, a->id, 0, cur.origin(), b->id, 0, sv.origin());
    }

    // overlaps
    if (res.overlaps1()) {
      writeOverlaps(t, a->id, 0, cur.origin(), b->id, 0, sv.origin());
    }
  } else if (isPoint(cur.getType()) && isPoint(sv.getType())) {
    // point/point: trivial intersect & cover & contains

    auto a = getPoint(cur, t);
    auto b = getPoint(sv, t);

    _stats[t].anchorSum += 1;

    // no self-checks in multigeometries
    if (sameGeom(a->id, cur.side, b->id, sv.side)) return;

    _stats[t].totalComps++;

    writeIntersect(t, a->id, a->subId, cur.origin(), b->id, b->subId,
                   sv.origin());
    writeEquals(t, a->id, a->subId, cur.origin(), b->id, b->subId, sv.origin());

    writeCovers(t, b->id, b->subId, sv.origin(), a->id, a->subId, cur.origin());
    writeContains(t, b->id, b->subId, sv.origin(), a->id, a->subId,
                  cur.origin());

    writeCovers(t, a->id, a->subId, cur.origin(), b->id, b->subId, sv.origin());
    writeContains(t, a->id, a->subId, cur.origin(), b->id, b->subId,
                  sv.origin());
  } else if (isPoint(cur.getType()) && isSimpleLine(sv.getType())) {
    auto p = cur.point;

    _stats[t].lineCmps++;
    _stats[t].lineLenSum += util::geo::dist(sv.point, sv.point2);

    _stats[t].anchorSum += 2;

    if (util::geo::contains(p, LineSegment<int32_t>(sv.point, sv.point2))) {
      auto a = getPoint(cur, t);
      auto ts = TIME();
      auto b = getSimpleLine(sv, t);
      _stats[t].timeGeoCacheRetrievalSimpleLine += TOOK(ts);
      writeIntersect(t, a->id, a->subId, cur.origin(), b->id, 0, sv.origin());

      writeCovers(t, b->id, 0, sv.origin(), a->id, a->subId, cur.origin());

      if (p != sv.point && p != sv.point2) {
        writeContains(t, b->id, 0, sv.origin(), a->id, a->subId, cur.origin());

        writeNotTouches(t, a->id, a->subId, cur.origin(), b->id, 0,
                        sv.origin());
      } else {
        writeTouches(t, a->id, a->subId, cur.origin(), b->id, 0, sv.origin());
      }
    }
  } else if (isPoint(cur.getType()) && sv.getType() == LINE) {
    auto ts = TIME();
    auto a = cur.point;
    auto b = _geomCache->getLine(sv.getId(), sv.storeId);
    _stats[t].timeGeoCacheRetrievalLine += TOOK(ts);

    _stats[t].lineCmps++;
    _stats[t].lineLenSum += b->geom.length();

    _stats[t].anchorSum += b->geom.size() / 2;

    _stats[t].totalComps++;

    auto res = DE9IMCheck(a, b.get(), t);

    if (res.intersects()) {
      auto a = getPoint(cur, t);

      if (sameGeom(a->id, cur.side, b->id, sv.side))
        return;  // no self-checks in multigeometries

      writeIntersect(t, a->id, a->subId, cur.origin(), b->id, b->subId,
                     sv.origin());

      writeCovers(t, b->id, b->subId, sv.origin(), a->id, a->subId,
                  cur.origin());

      if (res.within()) {
        writeContains(t, b->id, b->subId, sv.origin(), a->id, a->subId,
                      cur.origin());
        writeNotTouches(t, a->id, a->subId, cur.origin(), b->id, b->subId,
                        sv.origin());
      } else {
        writeTouches(t, a->id, a->subId, cur.origin(), b->id, b->subId,
                     sv.origin());
      }

      if (b->geom.length() == 0) {
        // zero length line, point also covers line

        writeCovers(t, a->id, a->subId, cur.origin(), b->id, b->subId,
                    sv.origin());
      }
    }
  } else if (isPoint(cur.getType()) && isArea(sv.getType())) {
    std::shared_ptr<Area> b = getArea(sv, t);
    auto a = cur.point;

    _stats[t].totalComps++;

    auto res = DE9IMCheck(a, b.get(), t);

    if (res.coveredBy()) {
      auto a = getPoint(cur, t);

      writeCovers(t, b->id, b->subId, sv.origin(), a->id, a->subId,
                  cur.origin());
      writeIntersect(t, a->id, a->subId, cur.origin(), b->id, b->subId,
                     sv.origin());

      if (res.within()) {
        writeContains(t, b->id, b->subId, sv.origin(), a->id, a->subId,
                      cur.origin());

        if (_events[cur.side]->isRefed(cur.storeId, a->id) || a->subId != 0) {
          writeNotTouches(t, a->id, a->subId, cur.origin(), b->id, b->subId,
                          sv.origin());
        }
      } else {
        writeTouches(t, a->id, a->subId, cur.origin(), b->id, b->subId,
                     sv.origin());
      }
    }
  }
}

// _____________________________________________________________________________
void Sweeper::processQueue(size_t t) {
  JobBatch batch;
  while ((batch = _jobs.get()).size()) {
    // if cancelled, unspin without doing anyhting
    if (_cancelled) continue;

    try {
      size_t pf = 0;

      for (size_t i = 0; i < batch.size(); i++) {
        if (_cancelled) break;

        // prefetch until one past i+window size, but not outside the batch
        size_t pfEnd = std::min(batch.size(), i + 1 + PREFETCH_WINDOW);
        for (pf = std::max(pf, i + 1); pf < pfEnd; pf++) {
          prefetch(batch[pf], &batch[pf - 1]);
        }

        const auto& job = batch[i];

        if (job.multiOut.empty()) {
          if (_cfg.computeDE9IM) {
            doDE9IMCheck(job.boxVal, job.sweepVal, t);
          } else if (_cfg.withinDist >= 0) {
            doDistCheck(job.boxVal, job.sweepVal, t);
          } else {
            doCheck(job.boxVal, job.sweepVal, t);
          }
        } else {
          multiOut(t, job.multiOut, job.boxVal.origin());
        }
      }
    } catch (...) {
      // we store the exception, and _cancelled'ize the entire sweep,
      // the workerException will be later retrhown
      {
        std::lock_guard<std::mutex> lock(_workerExceptionMtx);
        if (!_workerException) _workerException = std::current_exception();
      }
      _cancelled = true;
    }
  }

  _atomicCurX[t] = _curX[t];
}

// _____________________________________________________________________________
void Sweeper::prefetch(const Job& job, const Job* prev) const {
  if (!job.multiOut.empty()) return;

  // dont pre-fetch the boxvals twice if we have long runs of equal BVs
  if (!prev || !prev->multiOut.empty() || prev->boxVal.id != job.boxVal.id ||
      prev->boxVal.storeId != job.boxVal.storeId) {
    _geomCache->prefetch(job.boxVal.id, job.boxVal.storeId);
  }

  _geomCache->prefetch(job.sweepVal.id, job.sweepVal.storeId);
}

// _____________________________________________________________________________
void Sweeper::fillBatch(
    JobBatch* batch, const util::geo::IntervalIdx<int32_t, SweepVal>* actives,
    const BoxVal* cur, bool side) const {
  const auto& overlaps = actives->overlap_find_all({cur->loY(), cur->upY()});
  const auto& curB45 = cur->b45();

  for (const auto& p : overlaps) {
    // check if diagonal boxes intersect, if not, ignore this pair.
    if (!p.v.b45.isNull() && !curB45.isNull() &&
        !util::geo::intersects(p.v.b45, curB45))
      continue;

    JobVal a(*cur, side);
    JobVal b(p.v);

    // for simple lines, already check if the lines intersect, if not,
    // ignore. But only in non-withing-distance mode!
    if (_cfg.withinDist < 0 && isSimpleLine(a.getType()) &&
        isSimpleLine(b.getType()) &&
        !util::geo::IntersectorLine<int32_t>::check(
            LineSegment<int32_t>(a.point, a.point2), 32767, true, 32767, true,
            LineSegment<int32_t>(b.point, b.point2), 32767, true, 32767, true))
      continue;

    batch->push_back({a, b, ""});
  }
}

// _____________________________________________________________________________
void Sweeper::writeOverlaps(size_t t, const std::string& a, size_t aSub,
                            GeomOrigin aOrig, const std::string& b, size_t bSub,
                            GeomOrigin bOrig, bool expandB) {
  if (!sameGeom(a, aOrig.side, b, bOrig.side)) {
    if (aSub == 0 && bSub == 0) {
      _relStats[t].overlaps++;
      writeRel(t, a, aOrig.side, b, bOrig.side, _cfg.sepOverlaps);
      _relStats[t].overlaps++;
      writeRel(t, b, bOrig.side, a, aOrig.side, _cfg.sepOverlaps);
    } else {
      std::unique_lock<std::mutex> lock(_mutsOverlaps[t]);

      if (bSub != 0) _subOverlaps[bOrig.side][t][b].insert(a);
      if (aSub != 0) _subOverlaps[aOrig.side][t][a].insert(b);
    }
  }

  if (!hasRefs(aOrig, bOrig)) return;

  // handle references

  const auto* referersA = _events[aOrig.side]->getRefs(aOrig.storeId, a, aSub);
  const auto* referersB = _events[bOrig.side]->getRefs(bOrig.storeId, b, bSub);

  if (expandB && referersB) {
    for (const auto& idB : *referersB) {
      writeOverlaps(t, a, aSub, aOrig, idB.first, idB.second, bOrig, true);
    }
  }

  // only expand the referers of a after b has been expanded completely,
  // otherwise pairs would be reached twice
  //
  // for a self pair, there is also no need to check the same direction again
  if (!sameGeom(a, aOrig.side, b, bOrig.side) || aSub != bSub) {
    if (referersA) {
      for (const auto& idA : *referersA) {
        writeOverlaps(t, idA.first, idA.second, aOrig, b, bSub, bOrig, false);
      }
    }
  }
}

// _____________________________________________________________________________
void Sweeper::writeNotOverlaps(size_t t, const std::string& a, size_t aSub,
                               GeomOrigin aOrig, const std::string& b,
                               size_t bSub, GeomOrigin bOrig, bool expandB,
                               bool expandRefs) {
  if (!sameGeom(a, aOrig.side, b, bOrig.side) && (aSub != 0 || bSub != 0)) {
    std::unique_lock<std::mutex> lock(_mutsNotOverlaps[t]);

    if (bSub != 0) _subNotOverlaps[bOrig.side][t][b].insert(a);
    if (aSub != 0) _subNotOverlaps[aOrig.side][t][a].insert(b);
  }

  if (!expandRefs || !hasRefs(aOrig, bOrig)) return;

  // handle references

  const auto* referersA = _events[aOrig.side]->getRefs(aOrig.storeId, a, aSub);
  const auto* referersB = _events[bOrig.side]->getRefs(bOrig.storeId, b, bSub);

  if (expandB && referersB) {
    for (const auto& idB : *referersB) {
      writeNotOverlaps(t, a, aSub, aOrig, idB.first, idB.second, bOrig, true);
    }
  }

  if (referersA) {
    for (const auto& idA : *referersA) {
      writeNotOverlaps(t, idA.first, idA.second, aOrig, b, bSub, bOrig, false);
    }
  }
}

// _____________________________________________________________________________
void Sweeper::writeCrosses(size_t t, const std::string& a, size_t aSub,
                           GeomOrigin aOrig, const std::string& b, size_t bSub,
                           GeomOrigin bOrig, bool expandB) {
  if (sameGeom(a, aOrig.side, b, bOrig.side)) return;

  if (aSub == 0 && bSub == 0) {
    _relStats[t].crosses++;
    writeRel(t, a, aOrig.side, b, bOrig.side, _cfg.sepCrosses);
    _relStats[t].crosses++;
    writeRel(t, b, bOrig.side, a, aOrig.side, _cfg.sepCrosses);
  } else {
    std::unique_lock<std::mutex> lock(_mutsCrosses[t]);

    if (bSub != 0) _subCrosses[bOrig.side][t][b].insert(a);
    if (aSub != 0) _subCrosses[aOrig.side][t][a].insert(b);
  }

  if (!hasRefs(aOrig, bOrig)) return;

  // handle references

  const auto* referersA = _events[aOrig.side]->getRefs(aOrig.storeId, a, aSub);
  const auto* referersB = _events[bOrig.side]->getRefs(bOrig.storeId, b, bSub);

  if (expandB && referersB) {
    for (const auto& idB : *referersB) {
      writeCrosses(t, a, aSub, aOrig, idB.first, idB.second, bOrig, true);
    }
  }

  // only expand the referers of a after b has been expanded completely,
  // otherwise pairs would be reached twice
  //
  // for a self pair, there is also no need to check the same direction again
  if (!sameGeom(a, aOrig.side, b, bOrig.side) || aSub != bSub) {
    if (referersA) {
      for (const auto& idA : *referersA) {
        writeCrosses(t, idA.first, idA.second, aOrig, b, bSub, bOrig, false);
      }
    }
  }
}

// _____________________________________________________________________________
void Sweeper::writeNotCrosses(size_t t, const std::string& a, size_t aSub,
                              GeomOrigin aOrig, const std::string& b,
                              size_t bSub, GeomOrigin bOrig, bool expandB) {
  if (!sameGeom(a, aOrig.side, b, bOrig.side) && (aSub != 0 || bSub != 0)) {
    std::unique_lock<std::mutex> lock(_mutsNotCrosses[t]);

    if (bSub != 0) _subNotCrosses[bOrig.side][t][b].insert(a);
    if (aSub != 0) _subNotCrosses[aOrig.side][t][a].insert(b);
  }

  if (!hasRefs(aOrig, bOrig)) return;

  // handle references

  const auto* referersA = _events[aOrig.side]->getRefs(aOrig.storeId, a, aSub);
  const auto* referersB = _events[bOrig.side]->getRefs(bOrig.storeId, b, bSub);

  if (expandB && referersB) {
    for (const auto& idB : *referersB) {
      writeNotCrosses(t, a, aSub, aOrig, idB.first, idB.second, bOrig, true);
    }
  }

  // only expand the referers of a after b has been expanded completely,
  // otherwise pairs would be reached twice
  //
  // for a self pair, there is also no need to check the same direction again
  if (!sameGeom(a, aOrig.side, b, bOrig.side) || aSub != bSub) {
    if (referersA) {
      for (const auto& idA : *referersA) {
        writeNotCrosses(t, idA.first, idA.second, aOrig, b, bSub, bOrig, false);
      }
    }
  }
}

// _____________________________________________________________________________
void Sweeper::writeCrossesOneWay(size_t t, const std::string& a, size_t aSub,
                                 GeomOrigin aOrig, const std::string& b,
                                 size_t bSub, GeomOrigin bOrig, bool expandB) {
  if (!sameGeom(a, aOrig.side, b, bOrig.side)) {
    _relStats[t].crosses++;
    writeRel(t, a, aOrig.side, b, bOrig.side, _cfg.sepCrosses);
  }

  if (!hasRefs(aOrig, bOrig)) return;

  // handle references

  const auto* referersA = _events[aOrig.side]->getRefs(aOrig.storeId, a, aSub);
  const auto* referersB = _events[bOrig.side]->getRefs(bOrig.storeId, b, bSub);

  if (expandB && referersB) {
    for (const auto& idB : *referersB) {
      writeCrossesOneWay(t, a, aSub, aOrig, idB.first, idB.second, bOrig, true);
    }
  }

  // only expand the referers of a after b has been expanded completely,
  // otherwise pairs would be reached twice
  if (referersA) {
    for (const auto& idA : *referersA) {
      writeCrossesOneWay(t, idA.first, idA.second, aOrig, b, bSub, bOrig,
                         false);
    }
  }
}

// _____________________________________________________________________________
void Sweeper::writeTouches(size_t t, const std::string& a, size_t aSub,
                           GeomOrigin aOrig, const std::string& b, size_t bSub,
                           GeomOrigin bOrig, bool expandB) {
  if (sameGeom(a, aOrig.side, b, bOrig.side)) return;

  if (aSub == 0 && bSub == 0) {
    _relStats[t].touches++;
    writeRel(t, a, aOrig.side, b, bOrig.side, _cfg.sepTouches);
    _relStats[t].touches++;
    writeRel(t, b, bOrig.side, a, aOrig.side, _cfg.sepTouches);
  } else {
    std::unique_lock<std::mutex> lock(_mutsTouches[t]);

    if (bSub != 0) _subTouches[bOrig.side][t][b].insert(a);
    if (aSub != 0) _subTouches[aOrig.side][t][a].insert(b);
  }

  if (!hasRefs(aOrig, bOrig)) return;

  // handle references

  const auto* referersA = _events[aOrig.side]->getRefs(aOrig.storeId, a, aSub);
  const auto* referersB = _events[bOrig.side]->getRefs(bOrig.storeId, b, bSub);

  if (expandB && referersB) {
    for (const auto& idB : *referersB) {
      writeTouches(t, a, aSub, aOrig, idB.first, idB.second, bOrig, true);
    }
  }

  // only expand the referers of a after b has been expanded completely,
  // otherwise pairs would be reached twice
  //
  // for a self pair, there is also no need to check the same direction again
  if (!sameGeom(a, aOrig.side, b, bOrig.side) || aSub != bSub) {
    if (referersA) {
      for (const auto& idA : *referersA) {
        writeTouches(t, idA.first, idA.second, aOrig, b, bSub, bOrig, false);
      }
    }
  }
}

// _____________________________________________________________________________
void Sweeper::writeNotTouches(size_t t, const std::string& a, size_t aSub,
                              GeomOrigin aOrig, const std::string& b,
                              size_t bSub, GeomOrigin bOrig, bool expandB) {
  if (!sameGeom(a, aOrig.side, b, bOrig.side) && (aSub != 0 || bSub != 0)) {
    std::unique_lock<std::mutex> lock(_mutsNotTouches[t]);

    if (bSub != 0) _subNotTouches[bOrig.side][t][b].insert(a);
    if (aSub != 0) _subNotTouches[aOrig.side][t][a].insert(b);
  }

  if (!hasRefs(aOrig, bOrig)) return;

  // handle references

  const auto* referersA = _events[aOrig.side]->getRefs(aOrig.storeId, a, aSub);
  const auto* referersB = _events[bOrig.side]->getRefs(bOrig.storeId, b, bSub);

  if (expandB && referersB) {
    for (const auto& idB : *referersB) {
      writeNotTouches(t, a, aSub, aOrig, idB.first, idB.second, bOrig, true);
    }
  }

  // only expand the referers of a after b has been expanded completely,
  // otherwise pairs would be reached twice
  //
  // for a self pair, there is also no need to check the same direction again
  if (!sameGeom(a, aOrig.side, b, bOrig.side) || aSub != bSub) {
    if (referersA) {
      for (const auto& idA : *referersA) {
        writeNotTouches(t, idA.first, idA.second, aOrig, b, bSub, bOrig, false);
      }
    }
  }
}

// _____________________________________________________________________________
void Sweeper::writeEquals(size_t t, const std::string& a, size_t aSub,
                          GeomOrigin aOrig, const std::string& b, size_t bSub,
                          GeomOrigin bOrig, bool expandB, bool selfExp) {
  selfExp = selfExp || (sameGeom(a, aOrig.side, b, bOrig.side) && aSub == bSub);

  if (!sameGeom(a, aOrig.side, b, bOrig.side) &&
      !(selfExp &&
        (b < a || (sameGeom(a, aOrig.side, b, bOrig.side) && bSub < aSub)))) {
    if (aSub == 0 && bSub == 0) {
      writeRel(t, a, aOrig.side, b, bOrig.side, _cfg.sepEquals);
      _relStats[t].equals++;
      writeRel(t, b, bOrig.side, a, aOrig.side, _cfg.sepEquals);
      _relStats[t].equals++;
    } else if (aSub == 0 || bSub == 0) {
      writeNotOverlaps(t, a, aSub, aOrig, b, bSub, bOrig);
    } else if (subSize(a, aOrig.side) != subSize(b, bOrig.side)) {
    } else {
      std::unique_lock<std::mutex> lock(_mutsEquals[t]);

      _subEquals[bOrig.side][t][b][a].insert(aSub);
      _subEquals[aOrig.side][t][a][b].insert(bSub);
    }
  }

  if (!hasRefs(aOrig, bOrig)) return;

  // handle references

  const auto* referersA = _events[aOrig.side]->getRefs(aOrig.storeId, a, aSub);
  const auto* referersB = _events[bOrig.side]->getRefs(bOrig.storeId, b, bSub);

  if (expandB && referersB) {
    for (const auto& idB : *referersB) {
      writeEquals(t, a, aSub, aOrig, idB.first, idB.second, bOrig, true,
                  selfExp);
    }
  }

  // only expand the referers of a after b has been expanded completely,
  // otherwise pairs would be reached twice
  if (referersA) {
    for (const auto& idA : *referersA) {
      writeEquals(t, idA.first, idA.second, aOrig, b, bSub, bOrig, false,
                  selfExp);
    }
  }
}

// _____________________________________________________________________________
void Sweeper::writeCovers(size_t t, const std::string& a, size_t aSub,
                          GeomOrigin aOrig, const std::string& b, size_t bSub,
                          GeomOrigin bOrig, bool expandB) {
  if (!sameGeom(a, aOrig.side, b, bOrig.side)) {
    if (bSub > 0) {
      std::unique_lock<std::mutex> lock(_mutsCovers[t]);
      _subCovered[bOrig.side][t][b][a].insert(bSub);
    } else {
      writeRel(t, a, aOrig.side, b, bOrig.side, _cfg.sepCovers);
      _relStats[t].covers++;
    }
  }

  if (!hasRefs(aOrig, bOrig)) return;

  // handle references

  const auto* referersA = _events[aOrig.side]->getRefs(aOrig.storeId, a, aSub);
  const auto* referersB = _events[bOrig.side]->getRefs(bOrig.storeId, b, bSub);

  if (expandB && referersB) {
    for (const auto& idB : *referersB) {
      writeCovers(t, a, aSub, aOrig, idB.first, idB.second, bOrig, true);
    }
  }

  if (referersA) {
    for (const auto& idA : *referersA) {
      writeCovers(t, idA.first, idA.second, aOrig, b, bSub, bOrig, false);
    }
  }
}

// _____________________________________________________________________________
void Sweeper::writeContains(size_t t, const std::string& a, size_t aSub,
                            GeomOrigin aOrig, const std::string& b, size_t bSub,
                            GeomOrigin bOrig, bool expandB) {
  if (!sameGeom(a, aOrig.side, b, bOrig.side)) {
    if (bSub > 0) {
      std::unique_lock<std::mutex> lock(_mutsContains[t]);
      _subContains[bOrig.side][t][b][a].insert(bSub);
    } else {
      writeRel(t, a, aOrig.side, b, bOrig.side, _cfg.sepContains);
      _relStats[t].contains++;
    }
  }

  if (!hasRefs(aOrig, bOrig)) return;

  // handle references
  const auto* referersA = _events[aOrig.side]->getRefs(aOrig.storeId, a, aSub);
  const auto* referersB = _events[bOrig.side]->getRefs(bOrig.storeId, b, bSub);

  if (expandB && referersB) {
    for (const auto& idB : *referersB) {
      writeContains(t, a, aSub, aOrig, idB.first, idB.second, bOrig, true);
    }
  }

  if (referersA) {
    for (const auto& idA : *referersA) {
      writeContains(t, idA.first, idA.second, aOrig, b, bSub, bOrig, false);
    }
  }
}

// _____________________________________________________________________________
bool Sweeper::notCrosses(const std::string& a, bool aSide,
                         const std::string& b) {
  for (size_t t = 0; t < _cfg.numThreads + 1; t++) {
    std::unique_lock<std::mutex> lock(_mutsNotCrosses[t]);
    auto i = _subNotCrosses[aSide][t].find(a);
    if (i != _subNotCrosses[aSide][t].end() && i->second.count(b)) return true;
  }

  return false;
}

// _____________________________________________________________________________
bool Sweeper::notTouches(const std::string& a, bool aSide,
                         const std::string& b) {
  for (size_t t = 0; t < _cfg.numThreads + 1; t++) {
    std::unique_lock<std::mutex> lock(_mutsNotTouches[t]);
    auto i = _subNotTouches[aSide][t].find(a);
    if (i != _subNotTouches[aSide][t].end() && i->second.count(b)) return true;
  }

  return false;
}

// _____________________________________________________________________________
bool Sweeper::coversAll(const std::string& a, const std::string& b,
                        bool bSide) {
  // does a cover *every* sub geometry of the multi geometry b? Note that this
  // can already be answered while b is still being swept, as long as a is
  // complete: no check between a and b can happen after a was flushed
  if (!isMulti(b, bSide)) return false;

  size_t covered = 0;

  for (size_t t = 0; t < _cfg.numThreads + 1; t++) {
    std::unique_lock<std::mutex> lock(_mutsCovers[t]);
    auto i = _subCovered[bSide][t].find(b);
    if (i == _subCovered[bSide][t].end()) continue;
    auto j = i->second.find(a);
    if (j != i->second.end()) covered += j->second.size();
  }

  return covered == subSize(b, bSide);
}

// _____________________________________________________________________________
bool Sweeper::notOverlaps(const std::string& a, bool aSide,
                          const std::string& b) {
  for (size_t t = 0; t < _cfg.numThreads + 1; t++) {
    std::unique_lock<std::mutex> lock(_mutsNotOverlaps[t]);
    auto i = _subNotOverlaps[aSide][t].find(a);
    if (i != _subNotOverlaps[aSide][t].end() &&
        i->second.find(b) != i->second.end())
      return true;
  }

  return false;
}

// _____________________________________________________________________________
void Sweeper::log(const std::string& msg) {
  if (_cfg.logCb) _cfg.logCb(msg);
}

// _____________________________________________________________________________
std::pair<double, double> Sweeper::getMinMaxLocalScaleFactors(
    const I32Box& boxA, const I32Box& boxB, double distanceUpperBound) {
  auto withinBox = util::geo::extendBox(boxA, boxB);

  // convert distanceUpperBound (meters) to maximum latitude padding (degrees)
  // we have to "pad" each box by -dy and dy because the distance path could
  // be within that padded box, and thus the distortions have to be computed
  // based on that path
  double dLat =
      distanceUpperBound / util::geo::MIN_METERS_PER_LAT_RAD * util::geo::IRAD;

  // the lower extrema of the bounding boxes are padded by dLat
  auto withinLow = util::geo::webMercToLatLng<double>(
      0.0, withinBox.getLowerLeft().getY() * 1.0 / PREC);
  auto aLow = util::geo::webMercToLatLng<double>(
      0.0, boxA.getLowerLeft().getY() * 1.0 / PREC);
  aLow.setY(aLow.getY() - dLat);
  auto bLow = util::geo::webMercToLatLng<double>(
      0.0, boxB.getLowerLeft().getY() * 1.0 / PREC);
  bLow.setY(bLow.getY() - dLat);

  // the upper extrema of the bounding boxes are padded by dLat
  auto withinUp = util::geo::webMercToLatLng<double>(
      0.0, withinBox.getUpperRight().getY() * 1.0 / PREC);
  auto aUp = util::geo::webMercToLatLng<double>(
      0.0, boxA.getUpperRight().getY() * 1.0 / PREC);
  aUp.setY(aUp.getY() + dLat);
  auto bUp = util::geo::webMercToLatLng<double>(
      0.0, boxB.getUpperRight().getY() * 1.0 / PREC);
  bUp.setY(bUp.getY() + dLat);

  double yRangeMin = std::min(
      90.0 - util::geo::EPSILON,
      std::max(withinLow.getY() * 1.0, std::max(aLow.getY(), bLow.getY())));
  double yRangeMax = std::max(
      -90.0 - util::geo::EPSILON,
      std::min(withinUp.getY() * 1.0, std::min(aUp.getY(), bUp.getY())));

  double a = cos(yRangeMin * util::geo::RAD);
  double b = cos(yRangeMax * util::geo::RAD);

  // if we crossed the pole, we encountered a scale factor of 1!
  if (withinLow.getY() < 0 && withinUp.getY() > 0) {
    return {std::min(a, b), std::max(1.0, std::max(a, b))};
  }

  return {std::min(a, b), std::max(a, b)};
}

// _____________________________________________________________________________
double Sweeper::noSearchPadding(double euclideanDistanceUpperBound, double,
                                const I32Box&, const I32Box&) {
  return euclideanDistanceUpperBound;
}

// _____________________________________________________________________________
double Sweeper::localSearchPadding(double euclideanDistanceUpperBound,
                                   double distanceUpperBound,
                                   const I32Box& boxA, const I32Box& boxB) {
  auto minScaleALow =
      getMinMaxLocalScaleFactors(util::geo::getBoundingBox(boxA.getLowerLeft()),
                                 boxB, distanceUpperBound)
          .second;
  auto minScaleAUp = getMinMaxLocalScaleFactors(
                         util::geo::getBoundingBox(boxA.getUpperRight()), boxB,
                         distanceUpperBound)
                         .second;
  auto minScaleBLow =
      getMinMaxLocalScaleFactors(util::geo::getBoundingBox(boxB.getLowerLeft()),
                                 boxA, distanceUpperBound)
          .second;
  auto minScaleBUp = getMinMaxLocalScaleFactors(
                         util::geo::getBoundingBox(boxB.getUpperRight()), boxA,
                         distanceUpperBound)
                         .second;

  double min = std::min(std::min(minScaleALow, minScaleAUp),
                        std::min(minScaleBLow, minScaleBUp));
  auto a = getMinMaxLocalScaleFactors(boxA, boxB, distanceUpperBound);
  double max = a.second;

  double factorNew2 = max / min;

  double minEuclideanXDist = util::geo::distX(boxA, boxB);
  double minEuclideanYDist = util::geo::distY(boxA, boxB);

  double padding = factorNew2 * euclideanDistanceUpperBound;
  auto xPadding = (sqrt(std::max(
      0.0, padding * padding - minEuclideanYDist * minEuclideanYDist)));
  auto yPadding = (sqrt(std::max(
      0.0, padding * padding - minEuclideanXDist * minEuclideanXDist)));

  auto paddedA = util::geo::pad(boxA, xPadding, yPadding);

  auto boxBStar = util::geo::intersection(paddedA, boxB);

  double min2 = std::numeric_limits<double>::infinity();
  double max2 = 0;

  std::vector<I32Point> cornerA = {boxA.getLowerLeft(), boxA.getLowerRight(),
                                   boxA.getUpperRight(), boxA.getUpperLeft()};
  std::vector<I32Point> cornerB = {
      boxBStar.getLowerLeft(), boxBStar.getLowerRight(),
      boxBStar.getUpperRight(), boxBStar.getUpperLeft()};

  for (size_t i = 0; i < cornerA.size(); i++) {
    for (size_t j = 0; j < cornerB.size(); j++) {
      double eucD = util::geo::dist(cornerA[i], cornerB[j]);
      double mD = meterDist(cornerA[i], cornerB[j],
                            std::numeric_limits<double>::infinity());
      if (mD / eucD < min2) min2 = mD / eucD;
      if (mD / eucD > max2) max2 = mD / eucD;
    }
  }

  double factorNew3 = max2 / min2;

  if (factorNew2 < factorNew3) return factorNew2 * euclideanDistanceUpperBound;

  return factorNew3 * euclideanDistanceUpperBound;
}

// _____________________________________________________________________________
const util::geo::DistFunc<int32_t> Sweeper::EUCLIDEAN_DIST_FUNC{
    &Sweeper::euclideanDist, true};

// _____________________________________________________________________________
const util::geo::DistFunc<int32_t> Sweeper::METER_DIST_FUNC{&Sweeper::meterDist,
                                                            false};

// _____________________________________________________________________________
double Sweeper::euclideanDist(const I32Point& p1, const I32Point& p2, double) {
  // in raw coordinate units, the maximum distance is then withinDist * PREC
  return util::geo::dist(p1, p2);
}

// _____________________________________________________________________________
double Sweeper::meterDist(const I32Point& p1, const I32Point& p2, double) {
  return util::geo::haversineWebMerc(
      DPoint{(p1.getX() * 1.0) / (PREC * 1.0), (p1.getY() * 1.0) / (PREC * 1.0)},
      DPoint{(p2.getX() * 1.0) / (PREC * 1.0),
             (p2.getY() * 1.0) / (PREC * 1.0)});
}

// _____________________________________________________________________________
double Sweeper::distCheck(const I32Point& a, const Point* aMeta, const Area* b,
                          GeomOrigin aOrig, GeomOrigin bOrig, size_t t) {
  const bool euclidean = _cfg.euclideanDist && !_cfg.haversineApprox;
  double maxD = euclidean ? _cfg.withinDist * PREC : _cfg.withinDist;
  bool noSharedBox = false;
  if (_cfg.useBoxIds) {
    auto ts = TIME();
    auto r = boxIdIsect({{1, 0}, {getBoxId(a), 0}}, b->boxIds);
    _stats[t].timeBoxIdIsectAreaPoint += TOOK(ts);
    noSharedBox = r.first + r.second == 0;

    // all boxes of a are fully contained in b, we are contained
    if (r.first) return 0;

    // no box shared, we cannot be within distance 0
    if (_cfg.withinDist == 0 && r.first + r.second == 0)
      return std::nextafter(_cfg.withinDist,
                            std::numeric_limits<double>::infinity());
  }

  auto ts = TIME();

  maxD = std::min(
      maxD, getMaxMultiDist(aMeta->id, aMeta->subId, aOrig, a, b->id, b->subId,
                            bOrig, b->geom.getOuter().rawRing().front().p, t));

  auto scale = euclidean
                   ? std::pair<double, double>{1, 1}
                   : getMinMaxLocalScaleFactors(util::geo::getBoundingBox(a),
                                                b->geom.boundingBox(), maxD);

  double maxEuclideanDist = euclidean ? maxD + 1 : maxD / scale.first * PREC;

  // no box shared, and a or b is contained in a single cell with at least the
  // search distance to its borders, or no box of b is within the search
  // distance of a box of a, we cannot be within distance
  if (noSharedBox) {
    auto ts = TIME();
    bool tooFar =
        inCellWithPadding(util::geo::getBoundingBox(a), maxEuclideanDist) ||
        inCellWithPadding(b->geom.boundingBox(), maxEuclideanDist) ||
        !boxIdIsectPadded({{1, 0}, {getBoxId(a), 0}}, b->boxIds,
                          maxEuclideanDist);
    _stats[t].timeBoxIdIsectAreaPoint += TOOK(ts);
    if (tooFar)
      return std::nextafter(_cfg.withinDist,
                            std::numeric_limits<double>::infinity());
  }

  auto dist = util::geo::withinDist<int32_t>(
      a, b->geom, maxD,
      _cfg.euclideanDist ? &Sweeper::noSearchPadding
                         : &Sweeper::localSearchPadding,
      maxEuclideanDist, euclidean ? EUCLIDEAN_DIST_FUNC : METER_DIST_FUNC);

  _stats[t].timeFullGeoCheckAreaPoint += TOOK(ts);
  _stats[t].fullGeoChecksAreaPoint++;

  return euclidean ? dist / PREC : dist;
}

// _____________________________________________________________________________
util::geo::DE9IMatrix Sweeper::DE9IMCheck(const I32Point& a, const Area* b,
                                          size_t t) const {
  _stats[t].totalComps++;
  if (_cfg.useBoxIds) {
    auto ts = TIME();
    auto r = boxIdIsect({{1, 0}, {getBoxId(a), 0}}, b->boxIds);
    _stats[t].timeBoxIdIsectAreaPoint += TOOK(ts);

    // all boxes of a are fully contained in b, we are contained
    if (r.first) return util::geo::M0FFFFF212;

    // no box shared, we cannot contain or intersect
    if (r.first + r.second == 0) return util::geo::MFF0FFF212;
  }

  auto ts = TIME();
  auto res = util::geo::DE9IM(a, b->geom);
  _stats[t].timeFullGeoCheckAreaPoint += TOOK(ts);
  _stats[t].fullGeoChecksAreaPoint++;

  return res;
}

// _____________________________________________________________________________
double Sweeper::distCheck(const I32Point& a, const Point* aMeta, const Line* b,
                          GeomOrigin aOrig, GeomOrigin bOrig, size_t t) {
  const bool euclidean = _cfg.euclideanDist && !_cfg.haversineApprox;
  double maxD = euclidean ? _cfg.withinDist * PREC : _cfg.withinDist;
  bool noSharedBox = false;
  if (_cfg.useBoxIds) {
    auto ts = TIME();
    auto r = boxIdIsect({{1, 0}, {getBoxId(a), 0}}, b->boxIds);
    _stats[t].timeBoxIdIsectLinePoint += TOOK(ts);
    noSharedBox = r.first + r.second == 0;
  }

  auto ts = TIME();

  maxD = std::min(
      maxD, getMaxMultiDist(aMeta->id, aMeta->subId, aOrig, a, b->id, b->subId,
                            bOrig, b->geom.rawLine().front().p, t));

  auto scale = euclidean
                   ? std::pair<double, double>{1.0, 1.0}
                   : getMinMaxLocalScaleFactors(util::geo::getBoundingBox(a),
                                                b->geom.boundingBox(), maxD);

  double maxEuclideanDist = euclidean ? maxD + 1 : maxD / scale.first * PREC;

  // no box shared, and a or b is contained in a single cell with at least the
  // search distance to its borders, or no box of b is within the search
  // distance of a box of a, we cannot be within distance
  if (noSharedBox) {
    auto ts = TIME();
    bool tooFar =
        inCellWithPadding(util::geo::getBoundingBox(a), maxEuclideanDist) ||
        inCellWithPadding(b->geom.boundingBox(), maxEuclideanDist) ||
        !boxIdIsectPadded({{1, 0}, {getBoxId(a), 0}}, b->boxIds,
                          maxEuclideanDist);
    _stats[t].timeBoxIdIsectLinePoint += TOOK(ts);
    if (tooFar)
      return std::nextafter(_cfg.withinDist,
                            std::numeric_limits<double>::infinity());
  }

  auto dist = util::geo::withinDist<int32_t>(
      a, b->geom, maxD,
      _cfg.euclideanDist ? &Sweeper::noSearchPadding
                         : &Sweeper::localSearchPadding,
      maxEuclideanDist, euclidean ? EUCLIDEAN_DIST_FUNC : METER_DIST_FUNC);

  _stats[t].timeFullGeoCheckLinePoint += TOOK(ts);
  _stats[t].fullGeoChecksLinePoint++;

  return euclidean ? dist / PREC : dist;
}

// _____________________________________________________________________________
util::geo::DE9IMatrix Sweeper::DE9IMCheck(const I32Point& a,
                                          const LineSegment<int32_t>& b,
                                          size_t t) const {
  _stats[t].totalComps++;
  auto ts = TIME();
  auto res = util::geo::DE9IM(a, util::geo::XSortedLine<int32_t>(b));
  _stats[t].timeFullGeoCheckLinePoint += TOOK(ts);
  _stats[t].fullGeoChecksLinePoint++;

  return res;
}

// _____________________________________________________________________________
double Sweeper::distCheck(const I32Point& a, const LineSegment<int32_t>& b,
                          size_t t) {
  const bool euclidean = _cfg.euclideanDist && !_cfg.haversineApprox;
  double maxD = euclidean ? _cfg.withinDist * PREC : _cfg.withinDist;
  auto ts = TIME();

  auto p2 = projectOn(b.first, a, b.second);

  auto dist = euclidean ? Sweeper::euclideanDist(a, p2, maxD)
                        : Sweeper::meterDist(a, p2, maxD);

  _stats[t].timeFullGeoCheckLinePoint += TOOK(ts);
  _stats[t].fullGeoChecksLinePoint++;

  return euclidean ? dist / PREC : dist;
}

// _____________________________________________________________________________
double Sweeper::distCheck(const LineSegment<int32_t>& a,
                          const LineSegment<int32_t>& b, size_t t) {
  const bool euclidean = _cfg.euclideanDist && !_cfg.haversineApprox;
  auto ts = TIME();

  auto dist = util::geo::dist<int32_t>(
      a, b, euclidean ? EUCLIDEAN_DIST_FUNC : METER_DIST_FUNC);

  _stats[t].timeFullGeoCheckLineLine += TOOK(ts);
  _stats[t].fullGeoChecksLineLine++;

  return euclidean ? dist / PREC : dist;
}

// _____________________________________________________________________________
double Sweeper::distCheck(const LineSegment<int32_t>& a, const Line* b,
                          size_t t) {
  const bool euclidean = _cfg.euclideanDist && !_cfg.haversineApprox;
  double maxD = euclidean ? _cfg.withinDist * PREC : _cfg.withinDist;
  auto ts = TIME();

  bool noSharedBox = false;
  if (_cfg.useBoxIds) {
    auto ts = TIME();
    auto r = boxIdIsect({{1, 0}, {getBoxId(a.first), 0}}, b->boxIds);
    _stats[t].timeBoxIdIsectLineLine += TOOK(ts);
    noSharedBox = r.first + r.second == 0;

    // no box shared, we cannot be within distance 0
    if (_cfg.withinDist == 0 && noSharedBox)
      return std::nextafter(_cfg.withinDist,
                            std::numeric_limits<double>::infinity());
  }

  auto scale = euclidean
                   ? std::pair<double, double>{1.0, 1.0}
                   : getMinMaxLocalScaleFactors(util::geo::getBoundingBox(a),
                                                b->geom.boundingBox(), maxD);

  double maxEuclideanDist = euclidean ? maxD + 1 : maxD / scale.first * PREC;

  // no box shared, and a or b is contained in a single cell with at least the
  // search distance to its borders, or no box of b is within the search
  // distance of a box of a, we cannot be within distance
  if (noSharedBox) {
    auto ts = TIME();
    bool tooFar =
        inCellWithPadding(util::geo::getBoundingBox(a), maxEuclideanDist) ||
        inCellWithPadding(b->geom.boundingBox(), maxEuclideanDist) ||
        !boxIdIsectPadded({{1, 0}, {getBoxId(a.first), 0}}, b->boxIds,
                          maxEuclideanDist);
    _stats[t].timeBoxIdIsectLineLine += TOOK(ts);
    if (tooFar)
      return std::nextafter(_cfg.withinDist,
                            std::numeric_limits<double>::infinity());
  }

  auto dist = util::geo::withinDist<int32_t>(
      I32XSortedLine(a), b->geom, maxD,
      _cfg.euclideanDist ? &Sweeper::noSearchPadding
                         : &Sweeper::localSearchPadding,
      maxEuclideanDist, euclidean ? EUCLIDEAN_DIST_FUNC : METER_DIST_FUNC);

  _stats[t].timeFullGeoCheckAreaLine += TOOK(ts);
  _stats[t].fullGeoChecksAreaLine++;

  return euclidean ? dist / PREC : dist;
}

// _____________________________________________________________________________
double Sweeper::distCheck(const Line* a, const Line* b, GeomOrigin aOrig,
                          GeomOrigin bOrig, size_t t) {
  const bool euclidean = _cfg.euclideanDist && !_cfg.haversineApprox;
  double maxD = euclidean ? _cfg.withinDist * PREC : _cfg.withinDist;
  auto ts = TIME();

  // cheap equivalence check
  if (a == b || a->geom == b->geom) {
    // equivalent!
    return 0;
  }

  bool noSharedBox = false;
  if (_cfg.useBoxIds) {
    auto ts = TIME();
    auto r = boxIdIsect(a->boxIds, b->boxIds);
    _stats[t].timeBoxIdIsectLineLine += TOOK(ts);
    noSharedBox = r.first + r.second == 0;

    // no box shared, we cannot be within distance 0
    if (_cfg.withinDist == 0 && noSharedBox)
      return std::nextafter(_cfg.withinDist,
                            std::numeric_limits<double>::infinity());
  }

  maxD = std::min(
      maxD,
      getMaxMultiDist(a->id, a->subId, aOrig, a->geom.rawLine().front().p,
                      b->id, b->subId, bOrig, b->geom.rawLine().front().p, t));

  auto scale = euclidean
                   ? std::pair<double, double>{1.0, 1.0}
                   : getMinMaxLocalScaleFactors(a->geom.boundingBox(),
                                                b->geom.boundingBox(), maxD);

  double maxEuclideanDist = euclidean ? maxD + 1 : maxD / scale.first * PREC;

  // no box shared, and a or b is contained in a single cell with at least the
  // search distance to its borders, or no box of b is within the search
  // distance of a box of a, we cannot be within distance
  if (noSharedBox) {
    auto ts = TIME();
    bool tooFar = inCellWithPadding(a->geom.boundingBox(), maxEuclideanDist) ||
                  inCellWithPadding(b->geom.boundingBox(), maxEuclideanDist) ||
                  !boxIdIsectPadded(a->boxIds, b->boxIds, maxEuclideanDist);
    _stats[t].timeBoxIdIsectLineLine += TOOK(ts);
    if (tooFar)
      return std::nextafter(_cfg.withinDist,
                            std::numeric_limits<double>::infinity());
  }

  auto dist = util::geo::withinDist<int32_t>(
      a->geom, b->geom, maxD,
      _cfg.euclideanDist ? &Sweeper::noSearchPadding
                         : &Sweeper::localSearchPadding,
      maxEuclideanDist, euclidean ? EUCLIDEAN_DIST_FUNC : METER_DIST_FUNC);

  _stats[t].timeFullGeoCheckLineLine += TOOK(ts);
  _stats[t].fullGeoChecksLineLine++;

  return euclidean ? dist / PREC : dist;
}

// _____________________________________________________________________________
double Sweeper::distCheck(const LineSegment<int32_t>& a, const Area* b,
                          size_t t) {
  const bool euclidean = _cfg.euclideanDist && !_cfg.haversineApprox;
  double maxD = euclidean ? _cfg.withinDist * PREC : _cfg.withinDist;
  auto ts = TIME();

  bool noSharedBox = false;
  if (_cfg.useBoxIds) {
    auto ts = TIME();
    auto r = boxIdIsect({{1, 0}, {getBoxId(a.first), 0}}, b->boxIds);
    _stats[t].timeBoxIdIsectAreaLine += TOOK(ts);
    noSharedBox = r.first + r.second == 0;

    if (r.first) return 0;

    // no box shared, we cannot be within dist 0
    if (_cfg.withinDist == 0 && r.first + r.second == 0)
      return std::nextafter(_cfg.withinDist,
                            std::numeric_limits<double>::infinity());
  }

  auto scale = euclidean
                   ? std::pair<double, double>{1.0, 1.0}
                   : getMinMaxLocalScaleFactors(util::geo::getBoundingBox(a),
                                                b->geom.boundingBox(), maxD);

  double maxEuclideanDist = euclidean ? maxD + 1 : maxD / scale.first * PREC;

  // no box shared, and a or b is contained in a single cell with at least the
  // search distance to its borders, or no box of b is within the search
  // distance of a box of a, we cannot be within distance
  if (noSharedBox) {
    auto ts = TIME();
    bool tooFar =
        inCellWithPadding(util::geo::getBoundingBox(a), maxEuclideanDist) ||
        inCellWithPadding(b->geom.boundingBox(), maxEuclideanDist) ||
        !boxIdIsectPadded({{1, 0}, {getBoxId(a.first), 0}}, b->boxIds,
                          maxEuclideanDist);
    _stats[t].timeBoxIdIsectAreaLine += TOOK(ts);
    if (tooFar)
      return std::nextafter(_cfg.withinDist,
                            std::numeric_limits<double>::infinity());
  }

  auto dist = util::geo::withinDist<int32_t>(
      I32XSortedLine(a), b->geom, maxD,
      _cfg.euclideanDist ? &Sweeper::noSearchPadding
                         : &Sweeper::localSearchPadding,
      maxEuclideanDist, euclidean ? EUCLIDEAN_DIST_FUNC : METER_DIST_FUNC);

  _stats[t].timeFullGeoCheckAreaLine += TOOK(ts);
  _stats[t].fullGeoChecksAreaLine++;

  return euclidean ? dist / PREC : dist;
}

// _____________________________________________________________________________
double Sweeper::distCheck(const Line* a, const Area* b, GeomOrigin aOrig,
                          GeomOrigin bOrig, size_t t) {
  const bool euclidean = _cfg.euclideanDist && !_cfg.haversineApprox;
  double maxD = euclidean ? _cfg.withinDist * PREC : _cfg.withinDist;
  auto ts = TIME();

  bool noSharedBox = false;
  if (_cfg.useBoxIds) {
    auto ts = TIME();
    auto r = boxIdIsect(a->boxIds, b->boxIds);
    _stats[t].timeBoxIdIsectAreaLine += TOOK(ts);
    noSharedBox = r.first + r.second == 0;

    // all boxes of a are fully contained in b, we intersect and we are
    // contained
    if (r.first) return 0;

    // no box shared, we cannot be within distance 0
    if (_cfg.withinDist == 0 && r.first + r.second == 0)
      return std::nextafter(_cfg.withinDist,
                            std::numeric_limits<double>::infinity());
  }

  maxD = std::min(
      maxD, getMaxMultiDist(a->id, a->subId, aOrig, a->geom.rawLine().front().p,
                            b->id, b->subId, bOrig,
                            b->geom.getOuter().rawRing().front().p, t));

  auto scale = euclidean
                   ? std::pair<double, double>{1.0, 1.0}
                   : getMinMaxLocalScaleFactors(a->geom.boundingBox(),
                                                b->geom.boundingBox(), maxD);

  double maxEuclideanDist = euclidean ? maxD + 1 : maxD / scale.first * PREC;

  // no box shared, and a or b is contained in a single cell with at least the
  // search distance to its borders, or no box of b is within the search
  // distance of a box of a, we cannot be within distance
  if (noSharedBox) {
    auto ts = TIME();
    bool tooFar = inCellWithPadding(a->geom.boundingBox(), maxEuclideanDist) ||
                  inCellWithPadding(b->geom.boundingBox(), maxEuclideanDist) ||
                  !boxIdIsectPadded(a->boxIds, b->boxIds, maxEuclideanDist);
    _stats[t].timeBoxIdIsectAreaLine += TOOK(ts);
    if (tooFar)
      return std::nextafter(_cfg.withinDist,
                            std::numeric_limits<double>::infinity());
  }

  auto dist = util::geo::withinDist<int32_t>(
      a->geom, b->geom, maxD,
      _cfg.euclideanDist ? &Sweeper::noSearchPadding
                         : &Sweeper::localSearchPadding,
      maxEuclideanDist, euclidean ? EUCLIDEAN_DIST_FUNC : METER_DIST_FUNC);

  _stats[t].timeFullGeoCheckAreaLine += TOOK(ts);
  _stats[t].fullGeoChecksAreaLine++;

  return euclidean ? dist / PREC : dist;
}

// _____________________________________________________________________________
double Sweeper::distCheck(const Area* a, const Area* b, GeomOrigin aOrig,
                          GeomOrigin bOrig, size_t t) {
  const bool euclidean = _cfg.euclideanDist && !_cfg.haversineApprox;
  double maxD = euclidean ? _cfg.withinDist * PREC : _cfg.withinDist;
  auto ts = TIME();

  // cheap equivalence check
  if (a == b || a->geom == b->geom) {
    return 0;
  }

  bool noSharedBox = false;
  if (_cfg.useBoxIds) {
    auto ts = TIME();
    auto r = boxIdIsect(a->boxIds, b->boxIds);
    _stats[t].timeBoxIdIsectAreaArea += TOOK(ts);
    noSharedBox = r.first + r.second == 0;

    // all boxes of a are fully contained in b, we intersect and we are
    // contained and we do not touch or overlap
    if (r.first) return 0;

    // no box shared, we cannot be within distance 0
    if (_cfg.withinDist == 0 && r.first + r.second == 0)
      return std::nextafter(_cfg.withinDist,
                            std::numeric_limits<double>::infinity());
  }

  maxD = std::min(
      maxD,
      getMaxMultiDist(a->id, a->subId, aOrig,
                      a->geom.getOuter().rawRing().front().p, b->id, b->subId,
                      bOrig, b->geom.getOuter().rawRing().front().p, t));

  auto scale = euclidean
                   ? std::pair<double, double>{1.0, 1.0}
                   : getMinMaxLocalScaleFactors(a->geom.boundingBox(),
                                                b->geom.boundingBox(), maxD);

  double maxEuclideanDist = euclidean ? maxD + 1 : maxD / scale.first * PREC;

  // no box shared, and a or b is contained in a single cell with at least the
  // search distance to its borders, or no box of b is within the search
  // distance of a box of a, we cannot be within distance
  if (noSharedBox) {
    auto ts = TIME();
    bool tooFar = inCellWithPadding(a->geom.boundingBox(), maxEuclideanDist) ||
                  inCellWithPadding(b->geom.boundingBox(), maxEuclideanDist) ||
                  !boxIdIsectPadded(a->boxIds, b->boxIds, maxEuclideanDist);
    _stats[t].timeBoxIdIsectAreaArea += TOOK(ts);
    if (tooFar)
      return std::nextafter(_cfg.withinDist,
                            std::numeric_limits<double>::infinity());
  }

  auto dist = util::geo::withinDist<int32_t>(
      a->geom, b->geom, maxD,
      _cfg.euclideanDist ? &Sweeper::noSearchPadding
                         : &Sweeper::localSearchPadding,
      maxEuclideanDist, euclidean ? EUCLIDEAN_DIST_FUNC : METER_DIST_FUNC);
  _stats[t].timeFullGeoCheckAreaArea += TOOK(ts);
  _stats[t].fullGeoChecksAreaArea++;

  return euclidean ? dist / PREC : dist;
}

// _____________________________________________________________________________
std::shared_ptr<sj::Point> Sweeper::getPoint(const JobVal& j, size_t t) const {
  std::shared_ptr<sj::Point> ret;
  auto ts = TIME();
  if (j.getType() == sj::FOLDED_POINT) {
    ret = std::make_shared<sj::Point>(sj::Point{unfoldString(j.getId()), 0});
  } else {
    ret = _geomCache->getPoint(j.getId(), j.storeId);
  }
  _stats[t].timeGeoCacheRetrievalPoint += TOOK(ts);

  return ret;
}

// _____________________________________________________________________________
std::shared_ptr<sj::SimpleLine> Sweeper::getSimpleLine(const JobVal& cur,
                                                       size_t) const {
  if (sj::isFoldedSimpleLine(cur.getType())) {
    return std::make_shared<sj::SimpleLine>(
        sj::SimpleLine{unfoldString(cur.getId())});
  }

  return _geomCache->getSimpleLine(cur.getId(), cur.storeId);
}

// _____________________________________________________________________________
std::shared_ptr<sj::Area> Sweeper::getArea(const JobVal& sv, size_t t) const {
  auto ts = TIME();
  std::shared_ptr<Area> asp;

  if (sv.getType() == SIMPLE_POLYGON) {
    auto p = _geomCache->getSimpleArea(sv.getId(), sv.storeId);
    asp = std::make_shared<sj::Area>(sj::Area(areaFromSimpleArea(p.get())));
  } else if (sv.getType() == FOLDED_BOX_POLYGON) {
    SimpleArea sa;
    sa.id = unfoldString(sv.getId());
    sa.geom = util::geo::Polygon<int32_t>(
                  getBoundingBox(util::geo::Line<int32_t>{sv.point, sv.point2}))
                  .getOuter();
    asp = std::make_shared<sj::Area>(sj::Area(areaFromSimpleArea(&sa)));
  } else {
    asp = _geomCache->getArea(sv.getId(), sv.storeId);
  }

  _stats[t].timeGeoCacheRetrievalArea += TOOK(ts);

  return asp;
}

// _____________________________________________________________________________
double Sweeper::getMaxMultiDist(const std::string& idA, size_t aSub,
                                GeomOrigin aOrig, const I32Point& leftAPoint,
                                const std::string& idB, size_t bSub,
                                GeomOrigin bOrig, const I32Point& leftBPoint,
                                size_t t) {
  const bool euclidean = _cfg.euclideanDist && !_cfg.haversineApprox;
  double maxD = euclidean ? _cfg.withinDist * PREC : _cfg.withinDist;
  if (aSub == 0 && bSub == 0) return maxD;

  // TODO: why do we return here directly for euclidean, check this!
  if (euclidean) return maxD;

  if (_events[aOrig.side]->isRefed(aOrig.storeId, idA) ||
      _events[bOrig.side]->isRefed(bOrig.storeId, idB))
    return maxD;

  // for multigeometries, we may already have a minimum distance above which we
  // are not required to search
  if (aSub > 0) {
    const auto& rightPointA = multiRightPoint(idA, aOrig.side);
    double d = euclidean ? Sweeper::euclideanDist(rightPointA, leftBPoint, maxD)
                         : Sweeper::meterDist(rightPointA, leftBPoint, maxD);
    maxD = std::min(maxD, d);
  }
  if (bSub > 0) {
    const auto& rightPointB = multiRightPoint(idB, bOrig.side);
    double d = euclidean ? Sweeper::euclideanDist(rightPointB, leftAPoint, maxD)
                         : Sweeper::meterDist(rightPointB, leftAPoint, maxD);
    maxD = std::min(maxD, d);
  }

  const double scale = euclidean ? PREC : 1;

  std::unique_lock<std::mutex> lock(_mutsDistance[t]);

  if (aSub > 0) {
    auto i = _subDistance[aOrig.side][t].find(idA);
    if (i != _subDistance[aOrig.side][t].end()) {
      auto j = i->second.find(idB);
      if (j != i->second.end()) maxD = std::min(maxD, j->second * scale);
    }
  }
  if (bSub > 0) {
    auto i = _subDistance[bOrig.side][t].find(idB);
    if (i != _subDistance[bOrig.side][t].end()) {
      auto j = i->second.find(idA);
      if (j != i->second.end()) maxD = std::min(maxD, j->second * scale);
    }
  }

  return maxD;
}

// _____________________________________________________________________________
std::string Sweeper::unfoldString(size_t folded) {
  // the byte below the type bits stores the size
  size_t n = (folded >> FOLD_LEN_SHIFT) & 0xFF;

  std::string ret;
  ret.reserve(n);

  for (size_t i = 0; i < n; i++) {
    ret.push_back(static_cast<char>(folded >> (i * 8)) & 0xFF);
  }

  return ret;
}
