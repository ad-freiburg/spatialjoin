// Copyright 2023, University of Freiburg
// Authors: Patrick Brosi <brosi@cs.uni-freiburg.de>

#include "GeometryStore.h"

#include <errno.h>
#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <type_traits>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "BoxIds.h"
#include "util/Misc.h"
#include "util/geo/Geo.h"
#include "util/protobuf/Protobuf.h"

using sj::GeometryStore;
using sj::GeomType;
using sj::boxids::boxIdIsect;
using sj::boxids::BoxIdList;
using sj::boxids::getBoxId;
using sj::boxids::getBoxIds;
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
using util::geo::I32Collection;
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

namespace sj {
// reads the payload of a single record from a mem buffer
class RecordReader {
 public:
  RecordReader(const char* data, size_t size, bool compressed)
      : _cur(data), _end(data + size), _compressed(compressed) {}

  void read(char* out, size_t n) {
    if (n > static_cast<size_t>(_end - _cur)) {
      throw std::runtime_error("Corrupt geometry store");
    }
    if (n) memcpy(out, _cur, n);
    _cur += n;
  }

  uint64_t readVarUInt() {
    auto c = reinterpret_cast<unsigned char*>(const_cast<char*>(_cur));
    uint64_t ret;
    try {
      ret = util::protobuf::parseVarUInt(
          c, reinterpret_cast<const unsigned char*>(_end));
    } catch (const std::runtime_error&) {
      throw std::runtime_error("Corrupt geometry store");
    }
    _cur = reinterpret_cast<const char*>(c);
    return ret;
  }

  int64_t readVarInt() {
    uint64_t i = readVarUInt();
    return static_cast<int64_t>(i >> 1) ^ -static_cast<int64_t>(i & 1);
  }

  size_t remaining() const { return _end - _cur; }
  bool compressed() const { return _compressed; }

 private:
  const char* _cur;
  const char* _end;
  bool _compressed;
};

inline size_t readSubId(RecordReader& str) {
  if (str.compressed()) return str.readVarUInt();
  size_t ret = 0;
  str.read(reinterpret_cast<char*>(&ret), sizeof(size_t));
  return ret;
}
}  // namespace sj

// ____________________________________________________________________________
template <>
std::pair<size_t, sj::SimpleLine>
sj::TypedGeometryStore<sj::SimpleLine>::decode(RecordReader& str) const {
  sj::SimpleLine ret;

  // id
  uint16_t len = 0;
  str.read(reinterpret_cast<char*>(&len), sizeof(uint16_t));
  ret.id.resize(len);

  if (len) {
    str.read(reinterpret_cast<char*>(&ret.id[0]), len * sizeof(char));
  }

  return {sizeof(char) * len, std::move(ret)};
}

// ____________________________________________________________________________
template <>
std::pair<size_t, sj::MultiGeom> sj::TypedGeometryStore<sj::MultiGeom>::decode(
    RecordReader& str) const {
  sj::MultiGeom ret;

  // id
  uint16_t len = 0;
  str.read(reinterpret_cast<char*>(&len), sizeof(uint16_t));
  ret.id.resize(len);

  if (len) {
    str.read(reinterpret_cast<char*>(&ret.id[0]), len * sizeof(char));
  }

  size_t estSize = len * sizeof(char);

  // sweep events
  estSize += readBoxVals(str, ret.events);

  if (str.remaining()) {
    uint8_t flags = 0;
    str.read(reinterpret_cast<char*>(&flags), sizeof(uint8_t));
    ret.notSelfIntersecting = flags & MULTI_NOT_SELF_INTERSECTING;
  }

  return {estSize, std::move(ret)};
}

// ____________________________________________________________________________
template <>
std::pair<size_t, sj::Point> sj::TypedGeometryStore<sj::Point>::decode(
    RecordReader& str) const {
  sj::Point ret;

  // id
  uint16_t len = 0;
  str.read(reinterpret_cast<char*>(&len), sizeof(uint16_t));
  ret.id.resize(len);

  if (len) {
    str.read(reinterpret_cast<char*>(&ret.id[0]), len * sizeof(char));
  }

  // sub id
  ret.subId = readSubId(str);

  return {len * sizeof(char) + sizeof(size_t), std::move(ret)};
}

// ____________________________________________________________________________
template <>
std::pair<size_t, sj::SimpleArea>
sj::TypedGeometryStore<sj::SimpleArea>::decode(RecordReader& str) const {
  sj::SimpleArea ret;

  // id
  uint16_t len = 0;
  str.read(reinterpret_cast<char*>(&len), sizeof(uint16_t));
  ret.id.resize(len);

  if (len) {
    str.read(reinterpret_cast<char*>(&ret.id[0]), len * sizeof(char));
  }

  // geom
  size_t estSize = readTuples(str, ret.geom);

  return {sizeof(uint32_t) + estSize + len * sizeof(char), ret};
}

// ____________________________________________________________________________
template <>
std::pair<size_t, sj::Line> sj::TypedGeometryStore<sj::Line>::decode(
    RecordReader& str) const {
  sj::Line ret;
  size_t estSize = 0;

  // id
  uint16_t len = 0;
  str.read(reinterpret_cast<char*>(&len), sizeof(uint16_t));
  ret.id.resize(len);

  if (len) {
    str.read(reinterpret_cast<char*>(&ret.id[0]), len * sizeof(char));
    estSize += len * sizeof(char);
  }

  // sub id
  ret.subId = readSubId(str);
  estSize += sizeof(size_t);

  // geom
  estSize += readLine(str, ret.geom);

  // boxIds
  estSize += readBoxIds(str, ret.boxIds);

  return {estSize, std::move(ret)};
}

// ____________________________________________________________________________
template <>
std::pair<size_t, sj::Area> sj::TypedGeometryStore<sj::Area>::decode(
    RecordReader& str) const {
  sj::Area ret;
  size_t estSize = 0;

  // id
  uint16_t len = 0;
  str.read(reinterpret_cast<char*>(&len), sizeof(uint16_t));
  ret.id.resize(len);

  if (len) {
    str.read(reinterpret_cast<char*>(&ret.id[0]), len * sizeof(char));
    estSize += len * sizeof(char);
  }

  // sub id
  ret.subId = readSubId(str);
  estSize += sizeof(size_t);

  // geom
  estSize += readPoly(str, ret.geom);

  // boxIds
  estSize += readBoxIds(str, ret.boxIds);

  return {estSize, std::move(ret)};
}

// ____________________________________________________________________________
template <>
size_t sj::TypedGeometryStore<sj::Point>::writeTo(const sj::Point& val,
                                                  std::ostream& str) const {
  size_t ret = 0;

  // id
  if (val.id.size() > std::numeric_limits<uint16_t>::max()) {
    throw std::out_of_range(
        "Geometry ID is longer than " +
        std::to_string(std::numeric_limits<uint16_t>::max()));
  }
  uint16_t s = val.id.size();
  str.write(reinterpret_cast<const char*>(&s), sizeof(uint16_t));
  ret += sizeof(uint16_t);
  str.write(reinterpret_cast<const char*>(val.id.c_str()),
            val.id.size() * sizeof(char));
  ret += sizeof(char) * val.id.size();

  // sub id
  util::protobuf::writeVarUInt(val.subId, str);
  ret += util::protobuf::varUIntNumBytes(val.subId);

  return ret;
}

// ____________________________________________________________________________
template <>
size_t sj::TypedGeometryStore<sj::MultiGeom>::writeTo(const sj::MultiGeom& val,
                                                      std::ostream& str) const {
  size_t ret = 0;

  // id
  if (val.id.size() > std::numeric_limits<uint16_t>::max()) {
    throw std::out_of_range(
        "Geometry ID is longer than " +
        std::to_string(std::numeric_limits<uint16_t>::max()));
  }
  uint16_t s = val.id.size();
  str.write(reinterpret_cast<const char*>(&s), sizeof(uint16_t));
  ret += sizeof(uint16_t);
  str.write(reinterpret_cast<const char*>(val.id.c_str()),
            val.id.size() * sizeof(char));
  ret += sizeof(char) * val.id.size();

  // sweep events
  if (val.events.size() > std::numeric_limits<uint32_t>::max()) {
    throw std::out_of_range(
        "Multi geometry has more than " +
        std::to_string(std::numeric_limits<uint32_t>::max()) + " sweep events");
  }
  ret += writeBoxVals(val.events, str);

  // flags
  uint8_t flags = val.notSelfIntersecting ? MULTI_NOT_SELF_INTERSECTING : 0;
  str.write(reinterpret_cast<const char*>(&flags), sizeof(uint8_t));
  ret += sizeof(uint8_t);

  return ret;
}

// ____________________________________________________________________________
template <typename W>
size_t sj::TypedGeometryStore<W>::add(const std::string& raw,
                                      std::shared_ptr<W> val) {
  if (!_inMemory && !_geomsF.is_open()) {
    throw std::runtime_error("Geometry store file " + _fName +
                             " is not open (anymore) for writing");
  }

  size_t ret = _geomsOffset;
  _geomsOffset += sizeof(RecordHeader) + raw.size();

  if (_inMemory) {
    // cache for later use
    if (val) {
      _memStore[ret] = std::move(val);
    } else {
      RecordReader r(raw.data(), raw.size(), true);
      auto des = decode(r);
      _memStore[ret] = std::make_shared<W>(std::move(des.second));
    }

    if (_geomsOffset > _maxMemCacheSize) {
      _inMemory = false;
      openFile();

      writeMemStore(_geomsF);

      // clear mem store
      _memStore = {};
    }

    return typedId(ret, geomType());
  }

  writeRecord(raw, _geomsF);
  if (!_geomsF) {
    throw std::runtime_error("Could not write geometry store file " + _fName);
  }

  return typedId(ret, geomType());
}

// ____________________________________________________________________________
template <>
size_t sj::TypedGeometryStore<sj::SimpleArea>::writeTo(
    const sj::SimpleArea& val, std::ostream& str) const {
  size_t ret = 0;

  // id
  if (val.id.size() > std::numeric_limits<uint16_t>::max()) {
    throw std::out_of_range(
        "Geometry ID is longer than " +
        std::to_string(std::numeric_limits<uint16_t>::max()));
  }
  uint16_t s = val.id.size();
  str.write(reinterpret_cast<const char*>(&s), sizeof(uint16_t));
  ret += sizeof(uint16_t);
  str.write(reinterpret_cast<const char*>(val.id.c_str()),
            val.id.size() * sizeof(char));
  ret += sizeof(char) * val.id.size();

  // geom
  ret += writeTuples(val.geom, str);

  return ret;
}

// ____________________________________________________________________________

template <>
size_t sj::TypedGeometryStore<sj::SimpleLine>::writeTo(
    const sj::SimpleLine& val, std::ostream& str) const {
  size_t ret = 0;

  // id
  if (val.id.size() > std::numeric_limits<uint16_t>::max()) {
    throw std::out_of_range(
        "Geometry ID is longer than " +
        std::to_string(std::numeric_limits<uint16_t>::max()));
  }
  uint16_t s = val.id.size();
  str.write(reinterpret_cast<const char*>(&s), sizeof(uint16_t));
  ret += sizeof(uint16_t);
  str.write(reinterpret_cast<const char*>(val.id.c_str()),
            val.id.size() * sizeof(char));
  ret += sizeof(char) * val.id.size();

  return ret;
}

// ____________________________________________________________________________
template <>
size_t sj::TypedGeometryStore<sj::Line>::writeTo(const sj::Line& val,
                                                 std::ostream& str) const {
  size_t ret = 0;

  // id
  if (val.id.size() > std::numeric_limits<uint16_t>::max()) {
    throw std::out_of_range(
        "Geometry ID is longer than " +
        std::to_string(std::numeric_limits<uint16_t>::max()));
  }
  uint16_t s = val.id.size();
  str.write(reinterpret_cast<const char*>(&s), sizeof(uint16_t));
  ret += sizeof(uint16_t);
  str.write(reinterpret_cast<const char*>(val.id.c_str()),
            val.id.size() * sizeof(char));
  ret += sizeof(char) * val.id.size();

  // sub id
  util::protobuf::writeVarUInt(val.subId, str);
  ret += util::protobuf::varUIntNumBytes(val.subId);

  // geoms
  ret += writeLine(val.geom, str);

  // boxIds
  ret += writeBoxIds(val.boxIds, str);

  return ret;
}

// ____________________________________________________________________________
template <>
size_t sj::TypedGeometryStore<sj::Area>::writeTo(const sj::Area& val,
                                                 std::ostream& str) const {
  size_t ret = 0;

  // id
  if (val.id.size() > std::numeric_limits<uint16_t>::max()) {
    throw std::out_of_range(
        "Geometry ID is longer than " +
        std::to_string(std::numeric_limits<uint16_t>::max()));
  }
  uint16_t s = val.id.size();
  str.write(reinterpret_cast<const char*>(&s), sizeof(uint16_t));
  ret += sizeof(uint16_t);

  str.write(reinterpret_cast<const char*>(val.id.c_str()),
            val.id.size() * sizeof(char));
  ret += sizeof(char) * val.id.size();

  // sub id
  util::protobuf::writeVarUInt(val.subId, str);
  ret += util::protobuf::varUIntNumBytes(val.subId);

  // geoms
  ret += writePoly(val.geom, str);

  // boxIds
  ret += writeBoxIds(val.boxIds, str);

  return ret;
}

// ____________________________________________________________________________
template <typename W>
std::pair<size_t, sj::GeomId> sj::TypedGeometryStore<W>::decodeId(
    RecordReader& str) const {
  // all geometry types are serialized starting with the gid, followed by the
  // sub id for those types which have one
  constexpr bool hasSubId = std::is_same<W, sj::Area>::value ||
                            std::is_same<W, sj::Line>::value ||
                            std::is_same<W, sj::Point>::value;

  sj::GeomId ret{"", 0};

  // id
  uint16_t len = 0;
  str.read(reinterpret_cast<char*>(&len), sizeof(uint16_t));
  ret.id.resize(len);

  if (len) {
    str.read(reinterpret_cast<char*>(&ret.id[0]), len * sizeof(char));
  }

  // sub id
  if (hasSubId) ret.subId = readSubId(str);

  return {len * sizeof(char) + sizeof(size_t), std::move(ret)};
}

// ____________________________________________________________________________
template <typename W>
std::pair<size_t, sj::GeomId> sj::TypedGeometryStore<W>::getId(
    size_t off) const {
  if (_inMemory) {
    const auto& val = getFromMem(off);
    return {val->id.size() * sizeof(char) + sizeof(size_t),
            {val->id, val->subId}};
  }
  auto r = readRecord(untypedId(off), MAX_ID_PAYLOAD);
  return decodeId(r);
}

// ____________________________________________________________________________
template <>
std::pair<size_t, sj::GeomId> sj::TypedGeometryStore<sj::SimpleArea>::getId(
    size_t off) const {
  // no sub id
  if (_inMemory) {
    const auto& val = getFromMem(off);
    return {val->id.size() * sizeof(char) + sizeof(size_t), {val->id, 0}};
  }
  auto r = readRecord(untypedId(off), MAX_ID_PAYLOAD);
  return decodeId(r);
}

// ____________________________________________________________________________
template <>
std::pair<size_t, sj::GeomId> sj::TypedGeometryStore<sj::SimpleLine>::getId(
    size_t off) const {
  // no sub id
  if (_inMemory) {
    const auto& val = getFromMem(off);
    return {val->id.size() * sizeof(char) + sizeof(size_t), {val->id, 0}};
  }
  auto r = readRecord(untypedId(off), MAX_ID_PAYLOAD);
  return decodeId(r);
}

// ____________________________________________________________________________
template <>
std::pair<size_t, sj::GeomId> sj::TypedGeometryStore<sj::MultiGeom>::getId(
    size_t off) const {
  // no sub id
  if (_inMemory) {
    const auto& val = getFromMem(off);
    return {val->id.size() * sizeof(char) + sizeof(size_t), {val->id, 0}};
  }
  auto r = readRecord(untypedId(off), MAX_ID_PAYLOAD);
  return decodeId(r);
}

// ____________________________________________________________________________
template <typename W>
sj::TypedGeometryStore<W>::TypedGeometryStore(const std::string& path)
    : _fName(path) {
  _inMemory = false;

  struct stat st;
  if (stat(path.c_str(), &st) != 0) {
    throw std::runtime_error("Could not open geometry store file " + path);
  }
  _geomsOffset = st.st_size;

  _readFd = open(path.c_str(), O_RDONLY);
  if (_readFd < 0) {
    throw std::runtime_error("Could not open geometry store file " + path);
  }
#ifdef __unix__
  posix_fadvise(_readFd, 0, 0, POSIX_FADV_RANDOM);
#endif
}

// ____________________________________________________________________________
template <typename W>
void sj::TypedGeometryStore<W>::prefetch(size_t off) const {
  if (_inMemory || _readFd < 0) return;
#ifdef __unix__
  posix_fadvise(_readFd, untypedId(off), READ_AHEAD, POSIX_FADV_WILLNEED);
#else
  UNUSED(off);
#endif
}

// ____________________________________________________________________________
template <typename W>
sj::RecordReader sj::TypedGeometryStore<W>::readRecord(size_t off,
                                                       size_t maxLen) const {
  static thread_local std::vector<char> buf;
  if (buf.size() < READ_AHEAD) buf.resize(READ_AHEAD);

  ssize_t n = preadAll(_readFd, reinterpret_cast<unsigned char*>(buf.data()),
                       READ_AHEAD, off);
  if (n < static_cast<ssize_t>(sizeof(RecordHeader))) {
    throw std::runtime_error("Could not read geometry store record");
  }

  // read the header to get size
  RecordHeader header;
  memcpy(&header, buf.data(), sizeof(RecordHeader));

  const size_t len = std::min<size_t>(header.storedLen, maxLen);
  const size_t total = sizeof(RecordHeader) + len;

  if (total > static_cast<size_t>(n)) {
    // note, buf is thread_local and will stay the max size
    if (buf.size() < total) buf.resize(total);

    // read rest if not part of READ_AHEAD
    ssize_t m =
        preadAll(_readFd, reinterpret_cast<unsigned char*>(buf.data()) + n,
                 total - n, off + n);
    if (m < 0 || static_cast<size_t>(m) != total - n) {
      throw std::runtime_error("Could not read geometry store record");
    }
  }

  return RecordReader(buf.data() + sizeof(RecordHeader), len,
                      header.rawLen & RECORD_COMPRESSED);
}

// ____________________________________________________________________________
template <typename W>
size_t sj::TypedGeometryStore<W>::writeRecord(const std::string& payload,
                                              std::ostream& str) {
  // upper bit stores whether compressed, so check here
  if (payload.size() >= RECORD_COMPRESSED) {
    throw std::out_of_range("Serialized geometry is larger than " +
                            std::to_string(RECORD_COMPRESSED - 1) + " bytes");
  }

  // payloads serialized by writeTo() are always compressed
  RecordHeader header{
      static_cast<uint32_t>(payload.size()),
      static_cast<uint32_t>(payload.size()) | RECORD_COMPRESSED};
  str.write(reinterpret_cast<const char*>(&header), sizeof(RecordHeader));
  str.write(payload.data(), payload.size());

  return sizeof(RecordHeader) + payload.size();
}

// ____________________________________________________________________________
template <typename W>
void sj::TypedGeometryStore<W>::writeMemStore(std::ostream& str) const {
  size_t pos = 0;
  for (const auto& val : _memStore) {
    if (val.first != pos) {
      throw std::logic_error("Error while writing geometry record to disk");
    }
    std::ostringstream payload;
    writeTo(*val.second.get(), payload);
    pos += writeRecord(payload.str(), str);
  }
  if (pos != _geomsOffset) {
    throw std::logic_error("Error while writing geometry record to disk");
  }
}

// ____________________________________________________________________________
template <typename W>
std::pair<size_t, W> sj::TypedGeometryStore<W>::getFrom(size_t off) const {
  auto r = readRecord(untypedId(off), std::numeric_limits<size_t>::max());
  return decode(r);
}

// ____________________________________________________________________________
template <typename W>
void sj::TypedGeometryStore<W>::flush() {
  if (_geomsF.is_open()) {
    _geomsF.flush();
    _geomsF.close();

    if (!_geomsF) {
      throw std::runtime_error("Could not write geometry store file " +
                               _fName);
    }
  }

  if (_inMemory && _persistOnDisk) {
    const auto fName = persistFName(_dir, _prefix);
    std::ofstream out(fName,
                      std::ios::out | std::ios::binary | std::ios::trunc);

    writeMemStore(out);
    out.close();

    if (!out) {
      throw std::runtime_error("Could not write geometry store file " + fName);
    }
  }
}

// ____________________________________________________________________________
template <typename W>
std::string sj::TypedGeometryStore<W>::getFName() const {
  return util::getTmpFName(_dir, _prefix, typeName());
}

// ____________________________________________________________________________
template <typename W>
std::string sj::TypedGeometryStore<W>::persistFName(const std::string& dir,
                                                    const std::string& prefix) {
  std::string d = dir == "<tmp>" ? util::getTmpDir() : dir;
  if (d.size() && d.back() != '/') d += "/";
  return d + prefix + typeName();
}

// ____________________________________________________________________________
template <typename W>
size_t sj::TypedGeometryStore<W>::readPoly(
    RecordReader& str, util::geo::I32XSortedPolygon& ret) const {
  size_t estSize = 0;

  util::geo::I32Box box;
  str.read(reinterpret_cast<char*>(&box), sizeof(util::geo::I32Box));
  estSize += sizeof(util::geo::I32Box);

  double maxSegLen = 0;
  str.read(reinterpret_cast<char*>(&maxSegLen), sizeof(double));
  estSize += sizeof(double);
  ret.getOuter().setMaxSegLen(maxSegLen);

  // outer area (including the flag bits)
  double area = 0;
  str.read(reinterpret_cast<char*>(&area), sizeof(double));
  estSize += sizeof(double);
  ret.getOuter().setRawAreaAndFlags(area);

  estSize += readXSortedTuples(str, ret.getOuter().rawRing());
  if (ret.getOuter().rawRing().size()) ret.getOuter().setBoundingBox(box);

  uint32_t numInners = 0;
  str.read(reinterpret_cast<char*>(&numInners), sizeof(uint32_t));
  estSize += sizeof(uint32_t);

  double innerMaxSegLen = 0;
  str.read(reinterpret_cast<char*>(&innerMaxSegLen), sizeof(double));
  estSize += sizeof(double);

  ret.setInnerMaxSegLen(innerMaxSegLen);

  // TODO: careful, resize initializes entire vector!
  ret.getInners().resize(numInners);
  ret.getInnerBoxes().resize(numInners);
  ret.getInnerBoxIdx().resize(numInners);
  ret.getInnerAreas().resize(numInners);

  if (numInners) {
    str.read(reinterpret_cast<char*>(&ret.getInnerBoxes()[0]),
             sizeof(util::geo::Box<int32_t>) * numInners);
    estSize += sizeof(util::geo::Box<int32_t>) * numInners;
    for (auto& idx : ret.getInnerBoxIdx()) {
      int32_t first;
      uint64_t second;
      str.read(reinterpret_cast<char*>(&first), sizeof(int32_t));
      str.read(reinterpret_cast<char*>(&second), sizeof(uint64_t));
      idx = {first, static_cast<size_t>(second)};
    }
    estSize += sizeof(std::pair<int32_t, size_t>) * numInners;
    str.read(reinterpret_cast<char*>(&ret.getInnerAreas()[0]),
             sizeof(double) * numInners);
    estSize += sizeof(double) * numInners;
  }

  for (uint32_t j = 0; j < numInners; j++) {
    double maxSegLen = 0;
    str.read(reinterpret_cast<char*>(&maxSegLen), sizeof(double));
    ret.getInners()[j].setMaxSegLen(maxSegLen);
    estSize += sizeof(double);

    estSize += sizeof(uint32_t);
    estSize +=
        readXSortedTuples(str, ret.getInners()[j].rawRing());
    if (ret.getInners()[j].rawRing().size()) {
      ret.getInners()[j].setBoundingBox(ret.getInnerBoxes()[j]);
    }

    ret.getInners()[j].setRawAreaAndFlags(ret.getInnerAreas()[j]);
    ret.getInnerAreas()[j] = ret.getInners()[j].area();
  }

  return estSize;
}

// ____________________________________________________________________________
template <typename W>
size_t sj::TypedGeometryStore<W>::writePoly(
    const util::geo::I32XSortedPolygon& geom, std::ostream& str) {
  size_t ret = 0;

  // outer envelope
  const auto box = geom.boundingBox();
  str.write(reinterpret_cast<const char*>(&box), sizeof(util::geo::I32Box));
  ret += sizeof(util::geo::I32Box);

  // max seg len
  double maxSegLen = geom.getOuter().getMaxSegLen();
  str.write(reinterpret_cast<const char*>(&maxSegLen), sizeof(double));
  ret += sizeof(double);

  // outer area (including the flag bits)
  double area = geom.getOuter().rawAreaAndFlags();
  str.write(reinterpret_cast<const char*>(&area), sizeof(double));
  ret += sizeof(double);

  ret += writeXSortedTuples(geom.getOuter().rawRing(), str);

  // geom, inners
  uint32_t locSize = geom.getInners().size();
  str.write(reinterpret_cast<const char*>(&locSize), sizeof(uint32_t));
  ret += sizeof(uint32_t);

  // inner max box seg len
  double innerMaxSegLen = geom.getInnerMaxSegLen();
  str.write(reinterpret_cast<const char*>(&innerMaxSegLen), sizeof(double));
  ret += sizeof(double);

  // inner boxes
  if (locSize) {
    str.write(reinterpret_cast<const char*>(&geom.getInnerBoxes()[0]),
              sizeof(util::geo::Box<int32_t>) * locSize);
    ret += sizeof(util::geo::Box<int32_t>) * locSize;

    // inner box idx
    for (const auto& idx : geom.getInnerBoxIdx()) {
      int32_t first = idx.first;
      uint64_t second = idx.second;
      str.write(reinterpret_cast<const char*>(&first), sizeof(int32_t));
      str.write(reinterpret_cast<const char*>(&second), sizeof(uint64_t));
    }
    ret += (sizeof(int32_t) + sizeof(uint64_t)) * locSize;

    // inner areas (including the flag bits)
    for (const auto& inner : geom.getInners()) {
      double area = inner.rawAreaAndFlags();
      str.write(reinterpret_cast<const char*>(&area), sizeof(double));
    }
    ret += sizeof(double) * locSize;
  }

  for (const auto& inner : geom.getInners()) {
    double maxSegLen = inner.getMaxSegLen();
    str.write(reinterpret_cast<const char*>(&maxSegLen), sizeof(double));
    ret += sizeof(double);

    ret += writeXSortedTuples(inner.rawRing(), str);
  }

  return ret;
}

// ____________________________________________________________________________
template <typename W>
size_t sj::TypedGeometryStore<W>::readLine(
    RecordReader& str, util::geo::I32XSortedLine& ret) const {
  size_t estSize = 0;

  util::geo::I32Box box;
  str.read(reinterpret_cast<char*>(&box), sizeof(util::geo::I32Box));
  estSize += sizeof(util::geo::I32Box);
  ret.setBoundingBox(box);

  // length (including the flag bits)
  double length = 0;
  str.read(reinterpret_cast<char*>(&length), sizeof(double));
  estSize += sizeof(double);
  ret.setRawLengthAndFlags(length);

  double maxSegLen = 0;
  str.read(reinterpret_cast<char*>(&maxSegLen), sizeof(double));
  estSize += sizeof(double);
  ret.setMaxSegLen(maxSegLen);

  util::geo::I32Point firstPoint;
  util::geo::I32Point lastPoint;
  str.read(reinterpret_cast<char*>(&firstPoint), sizeof(uint32_t) * 2);
  estSize += sizeof(uint32_t) * 2;
  str.read(reinterpret_cast<char*>(&lastPoint), sizeof(uint32_t) * 2);
  estSize += sizeof(uint32_t) * 2;
  ret.setFirstPoint(firstPoint);
  ret.setLastPoint(lastPoint);

  estSize += sizeof(uint32_t);
  estSize += readXSortedTuples(str, ret.rawLine());

  return estSize;
}

// ____________________________________________________________________________
template <typename W>
size_t sj::TypedGeometryStore<W>::readXSortedTuples(
    RecordReader& str, std::vector<util::geo::XSortedTuple<int32_t>>& ret) {
  if (!str.compressed()) {
    // raw format of older versions
    uint32_t size = 0;
    str.read(reinterpret_cast<char*>(&size), sizeof(uint32_t));

    // TODO: careful, resize initializes entire vector!
    ret.resize(size);

    if (size) {
      str.read(reinterpret_cast<char*>(&ret[0]),
               sizeof(util::geo::XSortedTuple<int32_t>) * size);
    }

    return sizeof(util::geo::XSortedTuple<int32_t>) * size;
  }

  uint64_t size = str.readVarUInt();

  if (size > str.remaining()) {
    throw std::runtime_error("Corrupt geometry store");
  }

  // TODO: careful, resize initializes entire vector!
  ret.resize(size);

  int64_t x = std::numeric_limits<int32_t>::min();
  int64_t y = 0;

  for (size_t i = 0; i < size; i++) {
    auto& t = ret[i];
    uint64_t first = str.readVarUInt();

    // back-encoded out event
    if (first & 1) {
      uint64_t backD = first >> 1;
      if (backD == 0 || backD > i) {
        throw std::runtime_error("Corrupt geometry store");
      }

      t = ret[i - backD];

      // make it OUT event
      std::swap(t.p, t.other);
      t.vals ^= 3;

      x = t.p.getX();
      y = t.p.getY();
      continue;
    }

    // normal event
    x += (first >> 1);

    if (x > std::numeric_limits<int32_t>::max()) {
      throw std::runtime_error("Corrupt geometry store");
    }

    y += str.readVarInt();
    t.p = util::geo::I32Point(static_cast<int32_t>(x), static_cast<int32_t>(y));

    int64_t otherX = x + str.readVarInt();
    int64_t otherY = y + str.readVarInt();
    t.other = util::geo::I32Point(static_cast<int32_t>(otherX),
                                  static_cast<int32_t>(otherY));

    str.read(reinterpret_cast<char*>(&t.outAngle), sizeof(int16_t));
    str.read(reinterpret_cast<char*>(&t.inAngle), sizeof(int16_t));
    str.read(reinterpret_cast<char*>(&t.vals), sizeof(uint8_t));
  }

  return sizeof(util::geo::XSortedTuple<int32_t>) * size;
}

// ____________________________________________________________________________
template <typename W>
size_t sj::TypedGeometryStore<W>::writeLine(
    const util::geo::I32XSortedLine& geom, std::ostream& str) {
  size_t ret = 0;

  // outer envelope
  const auto box = geom.boundingBox();
  str.write(reinterpret_cast<const char*>(&box), sizeof(util::geo::I32Box));
  ret += sizeof(util::geo::I32Box);

  // length (including the flag bits)
  double length = geom.rawLengthAndFlags();
  str.write(reinterpret_cast<const char*>(&length), sizeof(double));
  ret += sizeof(double);

  double maxSegLen = geom.getMaxSegLen();
  str.write(reinterpret_cast<const char*>(&maxSegLen), sizeof(double));
  ret += sizeof(double);

  auto firstPoint = geom.firstPoint();
  auto lastPoint = geom.lastPoint();
  str.write(reinterpret_cast<const char*>(&firstPoint), sizeof(uint32_t) * 2);
  str.write(reinterpret_cast<const char*>(&lastPoint), sizeof(uint32_t) * 2);
  ret += 2 * sizeof(uint32_t) * 2;

  ret += writeXSortedTuples(geom.rawLine(), str);

  return ret;
}

// ____________________________________________________________________________
template <typename W>
size_t sj::TypedGeometryStore<W>::writeXSortedTuples(
    const std::vector<util::geo::XSortedTuple<int32_t>>& tuples,
    std::ostream& str) {
  std::vector<unsigned char> buf(10 + tuples.size() *
                                          (4 * 5 + 2 * sizeof(int16_t) + 1));

  unsigned char* c = buf.data();

  util::protobuf::writeVarUInt(tuples.size(), c);

  std::unordered_map<int32_t, size_t> inEvents;

  // tuples are sorted by x, so x deltas are never negative
  int64_t x = std::numeric_limits<int32_t>::min();
  int64_t y = 0;

  for (size_t i = 0; i < tuples.size(); i++) {
    const auto& t = tuples[i];
    if (t.p.getX() < x) throw std::runtime_error("Tuples aren't sorted by x!");

    if (t.out()) {
      size_t j = i;

      // avoid the map lookup/write for the common case where
      // the OUT event is within d=2 to the IN event
      if (i >= 1 && t.isMyIn(tuples[i - 1])) {
        j = i - 1;
      } else if (i >= 2 && t.isMyIn(tuples[i - 2])) {
        j = i - 2;
      } else {
        auto it = inEvents.find(t.other.getX());

        // note: we map from x values to index for simplicity, if that
        // was wrong, simply dont back-encode it but write it raw
        if (it != inEvents.end() && t.isMyIn(tuples[it->second])) {
          j = it->second;
        }
      }

      if (j != i) {
        util::protobuf::writeVarUInt(((i - j) << 1) | 1, c);
        x = t.p.getX();
        y = t.p.getY();
        continue;
      }
    } else if (!(i + 1 < tuples.size() && tuples[i + 1].isMyIn(t)) &&
               !(i + 2 < tuples.size() && tuples[i + 2].isMyIn(t))) {
      inEvents[t.p.getX()] = i;
    }

    util::protobuf::writeVarUInt(static_cast<uint64_t>(t.p.getX() - x) << 1,
                                 c);
    util::protobuf::writeVarInt(t.p.getY() - y, c);
    util::protobuf::writeVarInt(
        static_cast<int64_t>(t.other.getX()) - t.p.getX(), c);
    util::protobuf::writeVarInt(
        static_cast<int64_t>(t.other.getY()) - t.p.getY(), c);

    memcpy(c, &t.outAngle, sizeof(int16_t));
    c += sizeof(int16_t);
    memcpy(c, &t.inAngle, sizeof(int16_t));
    c += sizeof(int16_t);
    *c = t.vals;
    c++;

    x = t.p.getX();
    y = t.p.getY();
  }

  size_t written = c - buf.data();
  str.write(reinterpret_cast<const char*>(buf.data()), written);

  return written;
}

// ____________________________________________________________________________
template <typename W>
size_t sj::TypedGeometryStore<W>::readTuples(
    RecordReader& str, std::vector<util::geo::I32Point>& ret) {
  if (!str.compressed()) {
    // raw format of older versions
    uint32_t size = 0;
    str.read(reinterpret_cast<char*>(&size), sizeof(uint32_t));
    ret.resize(size);

    if (size) {
      str.read(reinterpret_cast<char*>(&ret[0]),
               size * sizeof(util::geo::I32Point));
    }

    return size * sizeof(util::geo::I32Point);
  }

  uint64_t size = str.readVarUInt();

  if (size > str.remaining() / 2) {
    throw std::runtime_error("Corrupt geometry store");
  }

  ret.resize(size);

  int64_t x = 0;
  int64_t y = 0;

  for (auto& p : ret) {
    x += str.readVarInt();
    y += str.readVarInt();
    p = util::geo::I32Point(static_cast<int32_t>(x), static_cast<int32_t>(y));
  }

  return size * sizeof(util::geo::I32Point);
}

// ____________________________________________________________________________
template <typename W>
size_t sj::TypedGeometryStore<W>::writeTuples(
    const std::vector<util::geo::I32Point>& tuples, std::ostream& str) {
  std::vector<unsigned char> buf(10 + tuples.size() * 2 * 5);

  unsigned char* c = buf.data();

  util::protobuf::writeVarUInt(tuples.size(), c);

  int64_t x = 0;
  int64_t y = 0;

  for (const auto& p : tuples) {
    util::protobuf::writeVarInt(p.getX() - x, c);
    util::protobuf::writeVarInt(p.getY() - y, c);
    x = p.getX();
    y = p.getY();
  }

  size_t written = c - buf.data();
  str.write(reinterpret_cast<const char*>(buf.data()), written);

  return written;
}

// ____________________________________________________________________________
template <typename W>
size_t sj::TypedGeometryStore<W>::readBoxIds(RecordReader& str,
                                             sj::boxids::BoxIdList& ret) {
  if (!str.compressed()) {
    // raw format
    uint32_t size = 0;
    str.read(reinterpret_cast<char*>(&size), sizeof(uint32_t));
    ret.resize(size);

    if (size) {
      str.read(reinterpret_cast<char*>(&ret[0]),
               sizeof(sj::boxids::BoxId) * size);
    }

    return sizeof(sj::boxids::BoxId) * size;
  }

  uint64_t size = str.readVarUInt();

  if (size > str.remaining() / 2) {
    throw std::runtime_error("Corrupt geometry store");
  }

  ret.resize(size);

  int64_t prev = 0;

  for (auto& b : ret) {
    // delta of the abs value, then the sign (whether fully
    // contained or only intersecting for polys)
    uint64_t head = str.readVarUInt();
    uint64_t zz = head >> 1;
    int64_t abs = prev + (static_cast<int64_t>(zz >> 1) ^
                          -static_cast<int64_t>(zz & 1));

    if (abs > std::numeric_limits<int32_t>::max() || abs < 0) {
      throw std::runtime_error("Corrupt geometry store");
    }

    b.first = static_cast<int32_t>((head & 1) ? -abs : abs);
    str.read(reinterpret_cast<char*>(&b.second), sizeof(uint8_t));
    prev = abs;
  }

  return sizeof(sj::boxids::BoxId) * size;
}

// ____________________________________________________________________________
template <typename W>
size_t sj::TypedGeometryStore<W>::writeBoxIds(
    const sj::boxids::BoxIdList& boxIds, std::ostream& str) {
  std::vector<unsigned char> buf(10 + boxIds.size() * (10 + 1));

  unsigned char* c = buf.data();

  util::protobuf::writeVarUInt(boxIds.size(), c);

  int64_t prev = 0;

  // delta encoded
  for (const auto& b : boxIds) {
    int64_t abs = std::abs(static_cast<int64_t>(b.first));
    int64_t d = abs - prev;
    uint64_t zz =
        (static_cast<uint64_t>(d) << 1) ^ static_cast<uint64_t>(d >> 63);
    util::protobuf::writeVarUInt((zz << 1) | (b.first < 0), c);
    *c = b.second;
    c++;
    prev = abs;
  }

  size_t written = c - buf.data();
  str.write(reinterpret_cast<const char*>(buf.data()), written);

  return written;
}

// ____________________________________________________________________________
template <typename W>
size_t sj::TypedGeometryStore<W>::readBoxVals(RecordReader& str,
                                              std::vector<BoxVal>& ret) {
  if (!str.compressed()) {
    // raw format
    uint32_t size = 0;
    str.read(reinterpret_cast<char*>(&size), sizeof(uint32_t));
    ret.resize(size);

    if (size) {
      str.read(reinterpret_cast<char*>(&ret[0]), size * sizeof(BoxVal));
    }

    return size * sizeof(BoxVal);
  }

  uint64_t size = str.readVarUInt();

  if (size > str.remaining()) {
    throw std::runtime_error("Corrupt geometry store");
  }

  ret.resize(size);

  int64_t val = std::numeric_limits<int32_t>::min();

  for (size_t i = 0; i < size; i++) {
    uint64_t first = str.readVarUInt();

    // back-encoded out event
    if (first & 1) {
      uint64_t backD = first >> 1;
      if (backD == 0 || backD > i) {
        throw std::runtime_error("Corrupt geometry store");
      }

      val += str.readVarUInt();
      if (val > std::numeric_limits<int32_t>::max()) {
        throw std::runtime_error("Corrupt geometry store");
      }

      const auto& in = ret[i - backD];
      util::geo::I32Point p;
      if (in.hasB45()) {
        int64_t x = str.readVarInt();
        int64_t y = str.readVarInt();
        p = {static_cast<int32_t>(x), static_cast<int32_t>(y)};
      }
      ret[i] = outFromIn(in, static_cast<int32_t>(val), p);
      continue;
    }

    // normal event
    val += first >> 1;
    if (val > std::numeric_limits<int32_t>::max()) {
      throw std::runtime_error("Corrupt geometry store");
    }

    uint8_t type = 0;
    str.read(reinterpret_cast<char*>(&type), sizeof(uint8_t));
    size_t id = (static_cast<size_t>(type) << ID_TYPE_SHIFT) |
                (str.readVarUInt() & ID_MASK);

    int64_t loY = str.readVarInt();
    int64_t upY = loY + str.readVarInt();

    uint64_t outAndStore = str.readVarUInt();

    int64_t x = str.readVarInt();
    int64_t y = str.readVarInt();

    size_t numAnchors = str.readVarUInt();

    int32_t ext[4];
    for (auto& e : ext) e = static_cast<int32_t>(str.readVarInt());

    ret[i] = BoxVal(id, static_cast<int32_t>(loY), static_cast<int32_t>(upY),
                    static_cast<int32_t>(val), outAndStore & 1,
                    static_cast<uint8_t>(outAndStore >> 1),
                    {static_cast<int32_t>(x), static_cast<int32_t>(y)});
    ret[i].setNumAnchors(numAnchors);
    ret[i].setRawExt(ext);
  }

  return size * sizeof(BoxVal);
}

// ____________________________________________________________________________
template <typename W>
size_t sj::TypedGeometryStore<W>::writeBoxVals(const std::vector<BoxVal>& vals,
                                               std::ostream& str) {
  std::vector<unsigned char> buf(10 + vals.size() * (11 * 10 + 1));

  unsigned char* c = buf.data();

  util::protobuf::writeVarUInt(vals.size(), c);

  std::unordered_map<size_t, size_t> inEvents;

  // val deltas are never negative b/o sorting
  int64_t val = std::numeric_limits<int32_t>::min();

  for (size_t i = 0; i < vals.size(); i++) {
    const auto& b = vals[i];
    if (b.val() < val) throw std::runtime_error("Events aren't sorted by val!");

    if (b.out()) {
      auto it = inEvents.find(b.id());
      if (it != inEvents.end()) {
        size_t j = it->second;
        const auto& in = vals[j];
        BoxVal cand = outFromIn(in, b.val(), b.point());

        if (memcmp(&cand, &b, sizeof(BoxVal)) == 0) {
          util::protobuf::writeVarUInt(((i - j) << 1) | 1, c);
          util::protobuf::writeVarUInt(b.val() - val, c);
          if (in.hasB45()) {
            util::protobuf::writeVarInt(b.point().getX(), c);
            util::protobuf::writeVarInt(b.point().getY(), c);
          }
          val = b.val();
          continue;
        }
      }
    } else {
      inEvents[b.id()] = i;
    }

    util::protobuf::writeVarUInt(static_cast<uint64_t>(b.val() - val) << 1, c);

    *c = static_cast<uint8_t>(b.id() >> ID_TYPE_SHIFT);
    c++;
    util::protobuf::writeVarUInt(b.id() & ID_MASK, c);

    util::protobuf::writeVarInt(b.loY(), c);
    util::protobuf::writeVarInt(static_cast<int64_t>(b.upY()) - b.loY(), c);

    util::protobuf::writeVarUInt((static_cast<uint64_t>(b.storeId()) << 1) |
                                     b.out(),
                                 c);

    util::protobuf::writeVarInt(b.point().getX(), c);
    util::protobuf::writeVarInt(b.point().getY(), c);

    util::protobuf::writeVarUInt(b.numAnchors(), c);

    for (size_t k = 0; k < 4; k++) {
      util::protobuf::writeVarInt(b.rawExt()[k], c);
    }

    val = b.val();
  }

  size_t written = c - buf.data();
  str.write(reinterpret_cast<const char*>(buf.data()), written);

  return written;
}

// ____________________________________________________________________________
template <>
std::string sj::TypedGeometryStore<sj::Area>::typeName() {
  return "areas";
}

// ____________________________________________________________________________
template <>
std::string sj::TypedGeometryStore<sj::Line>::typeName() {
  return "lines";
}

// ____________________________________________________________________________
template <>
std::string sj::TypedGeometryStore<sj::Point>::typeName() {
  return "points";
}

// ____________________________________________________________________________
template <>
std::string sj::TypedGeometryStore<sj::SimpleLine>::typeName() {
  return "simplelines";
}

// ____________________________________________________________________________
template <>
std::string sj::TypedGeometryStore<sj::SimpleArea>::typeName() {
  return "simpleareas";
}

// ____________________________________________________________________________
template <>
sj::MultiGeom sj::TypedGeometryStore<sj::MultiGeom>::getMulti(
    size_t off) const {
  if (_inMemory) return *getFromMem(off);

  return getFrom(off).second;
}

// ____________________________________________________________________________
template <>
std::string sj::TypedGeometryStore<sj::MultiGeom>::typeName() {
  return "multis";
}

// ____________________________________________________________________________
template <>
sj::GeomType sj::TypedGeometryStore<sj::Area>::geomType() {
  return sj::POLYGON;
}

// ____________________________________________________________________________
template <>
sj::GeomType sj::TypedGeometryStore<sj::Line>::geomType() {
  return sj::LINE;
}

// ____________________________________________________________________________
template <>
sj::GeomType sj::TypedGeometryStore<sj::Point>::geomType() {
  return sj::POINT;
}

// ____________________________________________________________________________
template <>
sj::GeomType sj::TypedGeometryStore<sj::SimpleLine>::geomType() {
  return sj::SIMPLE_LINE_RISING;
}

// ____________________________________________________________________________
template <>
sj::GeomType sj::TypedGeometryStore<sj::SimpleArea>::geomType() {
  return sj::SIMPLE_POLYGON;
}

// ____________________________________________________________________________
template <>
sj::GeomType sj::TypedGeometryStore<sj::MultiGeom>::geomType() {
  return sj::MULTI;
}

// _____________________________________________________________________________
template <typename G>
bool GeometryStore::intersectsFilterBox(
    const std::vector<G>& members) const {
  for (const auto& m : members) {
    if (util::geo::intersects(
            getPaddedBoundingBox(util::geo::getBoundingBox(m)), _filterBox))
      return true;
  }
  return false;
}

// _____________________________________________________________________________
bool GeometryStore::intersectsFilterBox(const I32Collection& col) const {
  auto in = [this](const util::geo::I32Box& box) {
    return util::geo::intersects(getPaddedBoundingBox(box), _filterBox);
  };

  for (const auto& a : col) {
    if (a.getType() == 0 && in(util::geo::getBoundingBox(a.getPoint())))
      return true;
    if (a.getType() == 1 && in(util::geo::getBoundingBox(a.getLine())))
      return true;
    if (a.getType() == 2 && in(util::geo::getBoundingBox(a.getPolygon())))
      return true;
    if (a.getType() == 3 && intersectsFilterBox(a.getMultiLine()))
      return true;
    if (a.getType() == 4 && intersectsFilterBox(a.getMultiPolygon()))
      return true;
    if (a.getType() == 5 && intersectsFilterBox(a.getCollection()))
      return true;
    if (a.getType() == 6 && intersectsFilterBox(a.getMultiPoint()))
      return true;
  }
  return false;
}

// _____________________________________________________________________________
I32Box GeometryStore::add(const I32MultiPolygon& a, const std::string& gid,
                          WriteBatch& batch) const {
  // a subid of 0 means "single polygon"
  if (a.size() < 2) return add(a, gid, 0, batch);

  if (!intersectsFilterBox(a)) return {};

  WriteBatch members;
  auto box = add(a, gid, 1, members);
  addMulti(std::move(members), box, gid, batch,
           !util::geo::XSortedCollection<int32_t>(a).selfIntersects());
  return box;
}

// _____________________________________________________________________________
I32Box GeometryStore::add(const I32MultiLine& a, const std::string& gid,
                          WriteBatch& batch) const {
  // a subid of 0 means "single line"
  if (a.size() < 2) return add(a, gid, 0, batch);

  if (!intersectsFilterBox(a)) return {};

  WriteBatch members;
  auto box = add(a, gid, 1, members);
  addMulti(std::move(members), box, gid, batch,
           !util::geo::XSortedCollection<int32_t>(a).selfIntersects());
  return box;
}

// _____________________________________________________________________________
I32Box GeometryStore::add(const I32MultiPoint& a, const std::string& gid,
                          WriteBatch& batch) const {
  // a subid of 0 means "single point"
  if (a.size() < 2) return add(a, gid, 0, batch);

  if (!intersectsFilterBox(a)) return {};

  WriteBatch members;
  auto box = add(a, gid, 1, members);
  addMulti(std::move(members), box, gid, batch,
           !util::geo::XSortedCollection<int32_t>(a).selfIntersects());
  return box;
}

// _____________________________________________________________________________
static size_t numMembers(const I32Collection& c) {
  size_t ret = 0;
  for (const auto& a : c) {
    if (a.getType() == 0 || a.getType() == 1 || a.getType() == 2) ret++;
    if (a.getType() == 3) ret += a.getMultiLine().size();
    if (a.getType() == 4) ret += a.getMultiPolygon().size();
    if (a.getType() == 5) ret += numMembers(a.getCollection());
    if (a.getType() == 6) ret += a.getMultiPoint().size();
  }
  return ret;
}

// _____________________________________________________________________________
I32Box GeometryStore::add(const I32Collection& col, const std::string& gid,
                          WriteBatch& batch) const {
  size_t numGeoms = numMembers(col);

  // a subid of 0 means "single geometry"
  size_t subId = numGeoms > 1 ? 1 : 0;

  if (numGeoms > 1 && !intersectsFilterBox(col)) return {};

  // the members of a multi collection are kept together
  WriteBatch members;
  auto colBox = addMembers(col, gid, subId, numGeoms > 1 ? members : batch);

  if (numGeoms > 1) addMulti(std::move(members), colBox, gid, batch);

  return colBox;
}

// _____________________________________________________________________________
I32Box GeometryStore::addMembers(const I32Collection& col,
                                 const std::string& gid, size_t& subId,
                                 WriteBatch& target) const {
  I32Box colBox;

  for (const auto& a : col) {
    if (a.getType() == 0)
      colBox =
          util::geo::extendBox(add(a.getPoint(), gid, subId, target), colBox);
    if (a.getType() == 1)
      colBox =
          util::geo::extendBox(add(a.getLine(), gid, subId, target), colBox);
    if (a.getType() == 2)
      colBox =
          util::geo::extendBox(add(a.getPolygon(), gid, subId, target), colBox);
    if (a.getType() == 3)
      colBox = util::geo::extendBox(add(a.getMultiLine(), gid, subId, target),
                                    colBox);
    if (a.getType() == 4)
      colBox = util::geo::extendBox(
          add(a.getMultiPolygon(), gid, subId, target), colBox);
    if (a.getType() == 5)
      // nested collections are flattened, their members take the next sub IDs
      colBox = util::geo::extendBox(
          addMembers(a.getCollection(), gid, subId, target), colBox);
    if (a.getType() == 6)
      colBox = util::geo::extendBox(add(a.getMultiPoint(), gid, subId, target),
                                    colBox);

    // the members of a multi element each take their own sub ID
    if (a.getType() == 3)
      subId += a.getMultiLine().size();
    else if (a.getType() == 4)
      subId += a.getMultiPolygon().size();
    else if (a.getType() == 6)
      subId += a.getMultiPoint().size();
    else if (a.getType() != 5)  // already advanced by addMembers()
      subId++;
  }

  return colBox;
}

// _____________________________________________________________________________
I32Box GeometryStore::add(const I32MultiPolygon& a, const std::string& gid,
                          size_t subId, WriteBatch& batch) const {
  I32Box ret;
  for (const auto& poly : a) {
    auto box = add(poly, gid, subId, batch);
    if (box.isNull()) continue;
    ret = util::geo::extendBox(box, ret);
    subId++;
  }

  return ret;
}

// _____________________________________________________________________________
I32Box GeometryStore::add(const I32MultiLine& a, const std::string& gid,
                          size_t subId, WriteBatch& batch) const {
  I32Box ret;
  for (const auto& line : a) {
    if (line.size() < 2) continue;
    auto box = add(line, gid, subId, batch);
    if (box.isNull()) continue;
    ret = util::geo::extendBox(box, ret);
    subId++;
  }

  return ret;
}

// _____________________________________________________________________________
I32Box GeometryStore::add(const I32MultiPoint& a, const std::string& gid,
                          size_t subid, WriteBatch& batch) const {
  I32Box ret;
  size_t newId = subid;
  for (const auto& point : a) {
    auto box = add(point, gid, newId, batch);
    if (box.isNull()) continue;
    ret = util::geo::extendBox(box, ret);
    newId++;
  }

  return ret;
}

// _____________________________________________________________________________
I32Box GeometryStore::add(const I32Polygon& poly, const std::string& gid,
                          WriteBatch& batch) const {
  return add(poly, gid, 0, batch);
}

// _____________________________________________________________________________
I32Box GeometryStore::add(const I32Polygon& poly, const std::string& gid,
                          size_t subid, WriteBatch& batch) const {
  if (poly.getOuter().size() < 2) return {};

  WriteCand cur;
  const auto& densePoly = util::geo::densifyX(poly, 500 * PREC);
  I32XSortedPolygon spoly(densePoly);
  const auto& rawBox = spoly.boundingBox();
  const auto& box = getPaddedBoundingBox(rawBox);
  if (subid == 0 && !util::geo::intersects(box, _filterBox)) return {};

  if (spoly.empty()) return box;

  size_t polySize = poly.size();
  double areaSize = area(poly);

  double outerAreaSize = outerArea(poly);
  BoxIdList boxIds;

  if (_cfg.useBoxIds) {
    boxIds = packBoxIds(getBoxIds(spoly, rawBox, outerAreaSize));
  }

  I32Box box45;
  if (_cfg.useDiagBox) {
    auto polyR =
        util::geo::rotateSinCos(poly, sj::SIN45, sj::COS45, I32Point(0, 0));
    box45 = util::geo::getBoundingBox(polyR);
  }

  cur.subid = subid;
  cur.gid = gid;
  cur.meta.bbox = rawBox;
  cur.meta.box45 = box45;

  if (poly.getInners().size() == 0 && subid == 0 &&
      gid.size() <= FOLD_MAX_LEN &&
      poly.getOuter().size() == densePoly.getOuter().size() &&
      (!_cfg.useBoxIds || boxIds.front().first == 1) &&
      area(rawBox) == areaSize) {
    cur.type = FOLDED_BOX_POLYGON;
    cur.meta.numAnchors = poly.size();
    batch.foldedBoxAreas.emplace_back(cur);
  } else if (poly.getInners().size() == 0 && poly.getOuter().size() < 10 &&
             poly.getOuter().size() == densePoly.getOuter().size() &&
             subid == 0 && (!_cfg.useBoxIds || boxIds.front().first == 1)) {
    auto geom = std::make_shared<SimpleArea>(SimpleArea{gid, poly.getOuter()});
    std::stringstream str;
    _simpleAreaStore.writeTo(*geom, str);
    cur.raw = str.str();
    cur.geom = std::move(geom);

    auto rightPoint = poly.getOuter().front();

    for (const auto& p : poly.getOuter()) {
      if (p.getX() > rightPoint.getX()) rightPoint = p;
    }

    cur.type = SIMPLE_POLYGON;
    cur.rightPoint = rightPoint;
    cur.meta.numAnchors = poly.size();
    batch.simpleAreas.emplace_back(std::move(cur));
  } else {
    // careful, assign this before move below
    auto rightPoint = spoly.getOuter().rawRing().back().p;

    auto geom = std::make_shared<Area>(
        Area{gid, subid, std::move(spoly), std::move(boxIds)});
    std::stringstream str;
    _areaStore.writeTo(*geom, str);
    cur.raw = str.str();
    cur.geom = std::move(geom);

    cur.type = POLYGON;
    cur.rightPoint = rightPoint;
    cur.meta.numAnchors = polySize;
    batch.areas.emplace_back(std::move(cur));
  }

  return box;
}

// _____________________________________________________________________________
I32Box GeometryStore::add(const I32Line& line, const std::string& gid,
                          WriteBatch& batch) const {
  return add(line, gid, 0, batch);
}

// _____________________________________________________________________________
I32Box GeometryStore::add(const I32Line& line, const std::string& gid,
                          size_t subid, WriteBatch& batch) const {
  if (line.size() < 2) return {};

  WriteCand cur;

  const auto& denseLine = util::geo::densifyX(line, 500 * PREC);
  I32XSortedLine sline(denseLine);

  const auto& rawBox = sline.boundingBox();
  const auto& box = getPaddedBoundingBox(rawBox);

  if (subid == 0 && !util::geo::intersects(box, _filterBox)) return {};
  BoxIdList boxIds;

  if (_cfg.useBoxIds) {
    boxIds = packBoxIds(getBoxIds(sline, rawBox));
  }

  size_t lineSize = line.size();

  I32Box box45;
  if (_cfg.useDiagBox) {
    auto lineR =
        util::geo::rotateSinCos(line, sj::SIN45, sj::COS45, I32Point(0, 0));
    box45 = util::geo::getBoundingBox(lineR);
  }

  cur.subid = subid;
  cur.gid = gid;
  cur.meta.bbox = rawBox;
  cur.meta.box45 = box45;

  if (line.size() == 2 && denseLine.size() == line.size() &&
      (!_cfg.useBoxIds || boxIds.front().first == 1) && subid == 0) {
    // simple line

    const auto& right =
        line.front().getX() < line.back().getX() ? line.back() : line.front();
    const auto& left =
        line.front().getX() < line.back().getX() ? line.front() : line.back();
    const bool rising = right.getY() >= left.getY();

    cur.type = rising ? SIMPLE_LINE_RISING : SIMPLE_LINE_FALLING;
    cur.meta.numAnchors = lineSize;

    // check if we can fold the gid into the offset id, because the gid is all
    // we store in the cache for points
    if (subid == 0 && gid.size() <= FOLD_MAX_LEN) {
      cur.type =
          rising ? FOLDED_SIMPLE_LINE_RISING : FOLDED_SIMPLE_LINE_FALLING;
      batch.foldedSimpleLines.emplace_back(cur);
    } else {
      auto geom = std::make_shared<SimpleLine>(SimpleLine{gid});
      std::stringstream str;
      _simpleLineStore.writeTo(*geom, str);
      cur.raw = str.str();
      cur.geom = std::move(geom);

      batch.simpleLines.emplace_back(std::move(cur));
    }
  } else {
    // normal line
    if (line.empty()) return {};
    if (sline.rawLine().empty()) return {};
    auto rightPoint = sline.rawLine().back().p;

    auto geom = std::make_shared<Line>(
        Line{gid, subid, std::move(sline), std::move(boxIds)});
    std::stringstream str;
    _lineStore.writeTo(*geom, str);
    cur.raw = str.str();
    cur.geom = std::move(geom);

    cur.type = LINE;
    cur.rightPoint = rightPoint;
    cur.meta.numAnchors = lineSize;
    batch.lines.emplace_back(std::move(cur));
  }

  return box;
}

// _____________________________________________________________________________
I32Box GeometryStore::add(const I32Point& point, const std::string& gid,
                          WriteBatch& batch) const {
  return add(point, gid, 0, batch);
}

// _____________________________________________________________________________
I32Box GeometryStore::add(const I32Point& point, const std::string& gid,
                          size_t subid, WriteBatch& batch) const {
  if (_cfg.de9imFilter.maxExteriorDim() < 2) return {};

  if (point.empty()) return {};

  WriteCand cur;

  const auto& rawBox = getBoundingBox(point);
  const auto& box = getPaddedBoundingBox(rawBox);

  cur.subid = subid;

  if (subid == 0 && !util::geo::intersects(box, _filterBox)) return {};

  auto pointR =
      util::geo::rotateSinCos(point, sj::SIN45, sj::COS45, I32Point(0, 0));
  cur.meta.bbox = rawBox;
  cur.type = POINT;
  cur.meta.box45 = util::geo::getBoundingBox(pointR);
  cur.meta.numAnchors = 1;

  cur.gid = gid;

  // check if we can fold the gid into the offset id, because the gid is all
  // we store in the cache for points
  if (subid == 0 && gid.size() <= FOLD_MAX_LEN) {
    cur.type = FOLDED_POINT;
    batch.foldedPoints.emplace_back(cur);
  } else {
    auto geom = std::make_shared<Point>(Point{gid, subid});
    std::stringstream str;
    _pointStore.writeTo(*geom, str);
    cur.raw = str.str();
    cur.geom = std::move(geom);

    batch.points.emplace_back(std::move(cur));
  }

  return box;
}

// _____________________________________________________________________________
void GeometryStore::addMulti(WriteBatch&& members, const I32Box& box,
                             const std::string& gid, WriteBatch& batch,
                             bool notSelfIntersecting) const {
  if (members.size() == 0) return;

  notSelfIntersecting = notSelfIntersecting && members.size() > 1;

  batch.multiGeoms.push_back(
      {gid, 0, box, std::move(members), notSelfIntersecting});
}

// _____________________________________________________________________________
void GeometryStore::addBatch(WriteBatch& cands, size_t t,
                             const PreparedGeomMetaCb& metaCb) {
  // we go over each class of candidates. Note that in .multiGeoms, multi-geoms
  // are kept together, and each class (POINT, POLYGON...) may appear there,
  // too. The id is written into the candidate and will be available at the
  // end of this method for further processing, see below

  {
    for (auto& cand : cands.foldedPoints) {
      cand.meta.id = typedId(foldString(cand.gid), cand.type);
    }
    // note: folded geoms can never be multi
  }

  {
    std::unique_lock<std::mutex> lock(_pointGeomCacheWriteMtx);
    for (auto& cand : cands.points) {
      cand.meta.id =
          _pointStore.add(cand.raw, std::static_pointer_cast<Point>(cand.geom));
    }
    for (auto& multi : cands.multiGeoms) {
      for (auto& cand : multi.members.points) {
        cand.meta.id = _pointStore.add(
            cand.raw, std::static_pointer_cast<Point>(cand.geom));
      }
    }
  }

  {
    std::unique_lock<std::mutex> lock(_lineGeomCacheWriteMtx);
    for (auto& cand : cands.lines) {
      cand.meta.id =
          _lineStore.add(cand.raw, std::static_pointer_cast<Line>(cand.geom));
    }
    for (auto& multi : cands.multiGeoms) {
      for (auto& cand : multi.members.lines) {
        cand.meta.id =
            _lineStore.add(cand.raw, std::static_pointer_cast<Line>(cand.geom));
      }
    }
  }

  {
    std::unique_lock<std::mutex> lock(_simpleLineGeomCacheWriteMtx);
    for (auto& cand : cands.simpleLines) {
      cand.meta.id = typedId(
          untypedId(_simpleLineStore.add(
              cand.raw, std::static_pointer_cast<SimpleLine>(cand.geom))),
          cand.type);
    }
    for (auto& multi : cands.multiGeoms) {
      for (auto& cand : multi.members.simpleLines) {
        cand.meta.id = typedId(
            untypedId(_simpleLineStore.add(
                cand.raw, std::static_pointer_cast<SimpleLine>(cand.geom))),
            cand.type);
      }
    }
  }

  {
    for (auto& cand : cands.foldedSimpleLines) {
      cand.meta.id = typedId(foldString(cand.gid), cand.type);
    }
    // note: folded geoms can never be multi
  }

  {
    for (auto& cand : cands.foldedBoxAreas) {
      cand.meta.id = typedId(foldString(cand.gid), cand.type);
    }
    // note: folded geoms can never be multi
  }

  {
    std::unique_lock<std::mutex> lock(_simpleAreaGeomCacheWriteMtx);
    for (auto& cand : cands.simpleAreas) {
      cand.meta.id = _simpleAreaStore.add(
          cand.raw, std::static_pointer_cast<SimpleArea>(cand.geom));
    }
    for (auto& multi : cands.multiGeoms) {
      for (auto& cand : multi.members.simpleAreas) {
        cand.meta.id = _simpleAreaStore.add(
            cand.raw, std::static_pointer_cast<SimpleArea>(cand.geom));
      }
    }
  }

  {
    std::unique_lock<std::mutex> lock(_areaGeomCacheWriteMtx);
    for (auto& cand : cands.areas) {
      cand.meta.id =
          _areaStore.add(cand.raw, std::static_pointer_cast<Area>(cand.geom));
    }
    for (auto& multi : cands.multiGeoms) {
      for (auto& cand : multi.members.areas) {
        cand.meta.id =
            _areaStore.add(cand.raw, std::static_pointer_cast<Area>(cand.geom));
      }
    }
  }

  // the multi geometries, with the sweep events of all their members, can only
  // be written once the IDs of their members are known
  std::vector<std::string> multiRaws;
  multiRaws.reserve(cands.multiGeoms.size());
  std::vector<std::shared_ptr<MultiGeom>> multiGeoms;
  multiGeoms.reserve(cands.multiGeoms.size());

  for (const auto& multi : cands.multiGeoms) {
    MultiGeom multiGeom;
    multiGeom.id = multi.gid;
    multiGeom.notSelfIntersecting = multi.notSelfIntersecting;
    multiGeom.events.reserve(2 * multi.members.size());

    for (const auto* members :
         {&multi.members.points, &multi.members.simpleLines,
          &multi.members.lines, &multi.members.simpleAreas,
          &multi.members.areas}) {
      for (const auto& cand : *members) {
        const auto& events = getSweepEvents(cand.meta, 0, cand.rightPoint);
        multiGeom.events.push_back(events.first);
        multiGeom.events.push_back(events.second);
      }
    }

    // sort the events like a SweepEventList
    std::sort(
        multiGeom.events.begin(), multiGeom.events.end(),
        [](const BoxVal& a, const BoxVal& b) { return boxCmp(&a, &b) < 0; });

    std::stringstream str;
    _multiStore.writeTo(multiGeom, str);
    multiRaws.push_back(str.str());
    multiGeoms.push_back(std::make_shared<MultiGeom>(std::move(multiGeom)));
  }

  {
    std::unique_lock<std::mutex> lock(_multiGeomCacheWriteMtx);
    for (size_t i = 0; i < cands.multiGeoms.size(); i++) {
      cands.multiGeoms[i].id =
          _multiStore.add(multiRaws[i], std::move(multiGeoms[i]));
    }
    _numMultis += cands.multiGeoms.size();
  }

  std::vector<PreparedGeomMeta> multiMetas;
  multiMetas.reserve(cands.multiGeoms.size());

  for (const auto& multi : cands.multiGeoms) {
    PreparedGeomMeta multiMeta{multi.id, {}, {}, 0};

    for (const auto* members :
         {&multi.members.points, &multi.members.simpleLines,
          &multi.members.lines, &multi.members.simpleAreas,
          &multi.members.areas}) {
      for (const auto& cand : *members) {
        multiMeta.bbox = util::geo::extendBox(cand.meta.bbox, multiMeta.bbox);
        multiMeta.box45 =
            util::geo::extendBox(cand.meta.box45, multiMeta.box45);
        multiMeta.numAnchors += cand.meta.numAnchors;
      }
    }

    multiMetas.push_back(multiMeta);
  }

  for (const auto* list :
       {&cands.foldedPoints, &cands.points, &cands.foldedSimpleLines,
        &cands.foldedBoxAreas, &cands.simpleLines, &cands.lines,
        &cands.simpleAreas, &cands.areas}) {
    for (const auto& cand : *list) {
      metaCb(t, cand.gid, cand.meta);
      size_t n = ++_numReported;
      if (n % 1000000 == 0) log("@ " + std::to_string(n));
    }
  }

  // multiMetas[i] belongs to cands.multiGeoms[i]
  for (size_t i = 0; i < multiMetas.size(); i++) {
    metaCb(t, cands.multiGeoms[i].gid, multiMetas[i]);
    size_t n = ++_numReported;
    if (n % 1000000 == 0) log("@ " + std::to_string(n));
  }
}

// _____________________________________________________________________________
void GeometryStore::flush() {
  log(std::to_string(_numMultis) + " multi geometries");

  _pointStore.flush();
  _areaStore.flush();
  _simpleAreaStore.flush();
  _lineStore.flush();
  _simpleLineStore.flush();
  _multiStore.flush();
}

// _____________________________________________________________________________
void GeometryStore::log(const std::string& msg) {
  if (_cfg.logCb) _cfg.logCb(msg);
}

// _____________________________________________________________________________
size_t GeometryStore::foldString(const std::string& s) {
  size_t ret = 0;
  for (size_t i = 0; i < std::min(FOLD_MAX_LEN, s.size()); i++) {
    size_t tmp = static_cast<unsigned char>(s[i]);
    ret |= tmp << (i * 8);
  }

  // the byte below the type bits stores the length
  ret |= (s.size() << FOLD_LEN_SHIFT);

  return ret;
}

template class sj::TypedGeometryStore<sj::Area>;
template class sj::TypedGeometryStore<sj::Line>;
template class sj::TypedGeometryStore<sj::SimpleLine>;
template class sj::TypedGeometryStore<sj::Point>;
template class sj::TypedGeometryStore<sj::SimpleArea>;
template class sj::TypedGeometryStore<sj::MultiGeom>;
