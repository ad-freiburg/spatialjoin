// Copyright 2024, University of Freiburg,
// Chair of Algorithms and Data Structures.
// Authors: Patrick Brosi <brosi@informatik.uni-freiburg.de>

#include "WKTParse.h"

#include <fcntl.h>
#include <unistd.h>
#ifndef SPATIALJOIN_NO_ZLIB
#include <zlib.h>
#endif
#ifndef SPATIALJOIN_NO_BZIP2
#include <bzlib.h>
#endif

#include <stdexcept>
#include <string>
#include <vector>
#ifdef __cpp_lib_string_view
#include <string_view>
#endif

#include "util/Misc.h"

// size of the read buffer used by the parseFile() methods
static const size_t READ_BUFF_SIZE = 1024 * 1024;
static const size_t MAX_BATCH_BYTES = 16 * 1024;

using sj::WKTParser;
using sj::WKTParserBase;

// _____________________________________________________________________________
WKTParser::WKTParser(sj::GeometryStore* store, sj::PreparedGeomMetaCb metaCb,
                     size_t numThreads, bool strict)
    : WKTParser(store, std::move(metaCb), numThreads, strict, false) {}

// _____________________________________________________________________________
WKTParser::WKTParser(sj::GeometryStore* store, sj::PreparedGeomMetaCb metaCb,
                     size_t numThreads, bool strict, bool encodeIds)
    : WKTParserBase<ParseJob>(store, std::move(metaCb), numThreads),
      _strict(strict),
      _encodeIds(encodeIds) {
  try {
    for (size_t i = 0; i < _thrds.size(); i++) {
      _thrds[i] = std::thread(&WKTParser::processQueue, this, i);
    }
  } catch (...) {
    _cancelled = true;
    _jobs.add({});
    for (auto& thr : _thrds)
      if (thr.joinable()) thr.join();
    throw;
  }
}

// _____________________________________________________________________________
WKTParser::~WKTParser() {
  _cancelled = true;

  // end event
  _jobs.add({});

  // wait for all workers to finish
  for (auto& thr : _thrds)
    if (thr.joinable()) thr.join();
}

// _____________________________________________________________________________
void WKTParser::flushDangling() {
  // the last line
  if (_dangling.size()) {
    _curBatch.push_back({_dangling, _gid, {0, 0}});
    _dangling.clear();
    _gid++;
  }
}

// _____________________________________________________________________________
void WKTParser::processQueue(size_t t) {
  ParseBatch batch;
  while ((batch = _jobs.get()).size()) {
    // if cancelled, unspin
    if (_cancelled) continue;

    try {
      sj::WriteBatch w;
      for (const auto& job : batch) {
        if (_cancelled) break;

        if (job.str.size()) {
          parseLine(job.str.c_str(), job.line, t, w, _encodeIds, _strict);
        } else {
          // parse point directly
          auto mercPoint = latLngToWebMerc(job.point);

          util::geo::I32Point addPoint{
              static_cast<int>(std::lround(mercPoint.getX() * PREC)),
              static_cast<int>(std::lround(mercPoint.getY() * PREC))};
          std::string id = std::to_string(job.line);
          if (_encodeIds) id = idEnhance(id);
          addBox(_store->add(addPoint, id, w), t);
        }
      }

      _store->addBatch(w, t, _metaCb);
    } catch (...) {
      {
        std::lock_guard<std::mutex> lock(_workerExceptionMtx);
        if (!_workerException) _workerException = std::current_exception();
      }
      _cancelled = true;
    }
  }
}

// _____________________________________________________________________________
void WKTParser::parseWKT(const char* c, size_t id) {
  if (_done) throw std::runtime_error("WKTParser: input after done()");

  // dont parse empty strings
  if (*c == 0) return;

  _curBatch.reserve(10000);
  _curBatch.push_back({std::string(c), id, {0, 0}});

  if (_curBatch.size() > 10000) {
    _jobs.add(std::move(_curBatch));
    _curBatch.clear();
  }
}

// _____________________________________________________________________________
void WKTParser::parseWKT(const std::string& str, size_t id) {
  if (_done) throw std::runtime_error("WKTParser: input after done()");

  if (str.empty()) return;

  _curBatch.reserve(10000);
  _curBatch.push_back({str, id, {0, 0}});

  if (_curBatch.size() > 10000) {
    _jobs.add(std::move(_curBatch));
    _curBatch.clear();
  }
}

#ifdef __cpp_lib_string_view
// _____________________________________________________________________________
void WKTParser::parseWKT(const std::string_view str, size_t id) {
  if (_done) throw std::runtime_error("WKTParser: input after done()");

  // dont parse empty strings
  if (str.empty()) return;

  _curBatch.reserve(10000);
  _curBatch.push_back({std::string{str}, id, {0, 0}});

  if (_curBatch.size() > 10000) {
    _jobs.add(std::move(_curBatch));
    _curBatch.clear();
  }
}

#endif

// _____________________________________________________________________________
void WKTParser::parsePoint(util::geo::DPoint point, size_t id) {
  if (_done) throw std::runtime_error("WKTParser: input after done()");

  _curBatch.reserve(10000);
  _curBatch.push_back({"", id, point});

  if (_curBatch.size() > 10000) {
    _jobs.add(std::move(_curBatch));
    _curBatch.clear();
  }
}

// _____________________________________________________________________________
void WKTParser::parseFd(int fd) {
  std::vector<unsigned char, util::no_init_allocator<unsigned char>> buf(
      READ_BUFF_SIZE);
  ssize_t len = 0;

  while (!_cancelled.load(std::memory_order_relaxed) &&
         (len = util::readAll(fd, buf.data(), buf.size())) > 0) {
    parse(reinterpret_cast<char*>(buf.data()), len);
  }

  if (len < 0) throw std::runtime_error("Could not read input");
}

// _____________________________________________________________________________
void WKTParser::parseFile(const std::string& path) {
  if (_done) throw std::runtime_error("WKTParser: input after done()");

  if (util::endsWith(path, ".bz2")) {
    parseBz2File(path);
  } else if (util::endsWith(path, ".gz")) {
    parseGzFile(path);
  } else {
    int f = open(path.c_str(), O_RDONLY);
    if (f < 0) throw std::runtime_error("Could not open input file " + path);

    try {
      parseFd(f);
    } catch (const std::runtime_error&) {
      close(f);
      throw std::runtime_error("Could not read input file " + path);
    } catch (...) {
      close(f);
      throw;
    }

    close(f);
  }

  done();
}

// _____________________________________________________________________________
void WKTParser::parseGzFile(const std::string& path) {
#ifndef SPATIALJOIN_NO_ZLIB
  std::vector<unsigned char, util::no_init_allocator<unsigned char>> buf(
      READ_BUFF_SIZE);
  ssize_t len = 0;

  gzFile f = gzopen(path.c_str(), "r");
  if (f == Z_NULL) {
    throw std::runtime_error("Could not open input file " + path);
  }

  try {
    while (!_cancelled.load(std::memory_order_relaxed) &&
           (len = util::zreadAll(f, buf.data(), buf.size())) > 0) {
      parse(reinterpret_cast<char*>(buf.data()), len);
    }
  } catch (...) {
    gzclose(f);
    throw;
  }

  gzclose(f);

  if (len < 0) throw std::runtime_error("Could not read input file " + path);
#else
  throw std::runtime_error("Could not open input file " + path +
                           ", spatialjoin was compiled without gzip support");
#endif
}

// _____________________________________________________________________________
void WKTParser::parseBz2File(const std::string& path) {
#ifndef SPATIALJOIN_NO_BZIP2
  std::vector<unsigned char, util::no_init_allocator<unsigned char>> buf(
      READ_BUFF_SIZE);
  ssize_t len = 0;

  auto fh = fopen(path.c_str(), "r");
  if (!fh) throw std::runtime_error("Could not open input file " + path);

  int err;
  BZFILE* f = BZ2_bzReadOpen(&err, fh, 0, 0, NULL, 0);
  if (!f || err != BZ_OK) {
    fclose(fh);
    throw std::runtime_error("Could not open input file " + path);
  }

  try {
    while (!_cancelled.load(std::memory_order_relaxed) &&
           (len = util::bz2readAll(f, buf.data(), buf.size())) > 0) {
      parse(reinterpret_cast<char*>(buf.data()), len);
    }
  } catch (...) {
    BZ2_bzReadClose(&err, f);
    fclose(fh);
    throw;
  }

  BZ2_bzReadClose(&err, f);
  fclose(fh);

  if (len < 0) throw std::runtime_error("Could not read input file " + path);
#else
  throw std::runtime_error("Could not open input file " + path +
                           ", spatialjoin was compiled without BZip2 support");
#endif
}

// _____________________________________________________________________________
void WKTParser::parse(char* c, size_t size) {
  if (_done) throw std::runtime_error("WKTParser: input after done()");

  if (_cancelled.load(std::memory_order_relaxed)) return;

  size_t p = 0;
  size_t batchStart = 0;

  while (true) {
    char* newLine = reinterpret_cast<char*>(memchr(c + p, '\n', size - p));

    if (newLine) {
      size_t pNext = newLine - c;
      c[pNext] = 0;

      if (_dangling.size()) {
        _dangling += (c + p);  // guaranteed to be null terminated
        _curBatch.push_back({_dangling, _gid, {0, 0}});
        _dangling.clear();
      } else {
        if (*(c + p)) _curBatch.push_back({c + p, _gid, {0, 0}});

        if (_curBatch.size() > 1000 || pNext - batchStart > MAX_BATCH_BYTES) {
          _jobs.add(std::move(_curBatch));
          _curBatch.clear();  // std doesnt guarantee that after move
          _curBatch.reserve(1000);
          batchStart = pNext + 1;
        }
      }

      p = pNext + 1;

      _gid++;
    } else {
      size_t oldSize = _dangling.size();
      _dangling.resize(oldSize + (size - p));
      memcpy(&_dangling[oldSize], (c + p), size - p);

      if (_curBatch.size()) {
        _jobs.add(std::move(_curBatch));
        _curBatch.clear();  // std doesnt guarantee that after move
        _curBatch.reserve(1000);
      }

      return;
    }
  }
}

namespace sj {
template class WKTParserBase<ParseJob>;
}
