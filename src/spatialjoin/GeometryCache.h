// Copyright 2026, University of Freiburg
// Authors: Patrick Brosi <brosi@cs.uni-freiburg.de>.

#ifndef SPATIALJOINS_GEOMETRYCACHE_H_
#define SPATIALJOINS_GEOMETRYCACHE_H_

#include <atomic>
#include <list>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "GeometryStore.h"
#include "SweepEventList.h"
#include "util/geo/Geo.h"

namespace sj {

template <typename W>
struct ValEntry {
  ValEntry(size_t estimatedSize, std::shared_ptr<W> val)
      : estimatedSize(estimatedSize), val(std::move(val)), touched(false) {}
  size_t estimatedSize;
  std::shared_ptr<W> val;

  mutable std::atomic<bool> touched;
};

template <typename W>
struct TypedGeometryCache {
  TypedGeometryCache(size_t maxSize, size_t maxNumElements, size_t numBuckets)
      : vals(numBuckets),
        idMap(numBuckets),
        valSizes(numBuckets),
        mutexes(numBuckets),
        maxSize(maxSize),
        maxNumElements((maxNumElements + numBuckets - 1) / numBuckets) {}

  std::vector<std::list<std::pair<size_t, ValEntry<W>>>> vals;
  std::vector<std::unordered_map<
      size_t, typename std::list<std::pair<size_t, ValEntry<W>>>::iterator>>
      idMap;
  std::vector<size_t> valSizes;
  std::atomic<size_t> totalSize{0};
  mutable std::vector<SharedMutex> mutexes;

  // maxSize is over all buckets, maxNumElements per bucket
  size_t maxSize, maxNumElements;
};

class GeometryCache {
 public:
  GeometryCache(SpatialJoinCfg cfg) : _cfg(cfg) {
    if (cfg.numCacheBuckets == 0)
      throw std::runtime_error("Need at least one cache bucket");
  }

  GeometryCache(const GeometryCache&) = delete;
  GeometryCache& operator=(const GeometryCache&) = delete;

  void log(const std::string& msg);

  // adds a geometry store, returns its store id
  uint8_t addStore(const GeometryStore* store);

  const GeometryStore& getStore(size_t storeId = 0) const {
    return *_stores.at(storeId);
  }

  const SpatialJoinCfg& cfg() const { return _cfg; }

  // the geometries with id in store storeId, thread-safe
  std::shared_ptr<sj::Line> getLine(size_t id, size_t storeId = 0) const {
    return get(_stores.at(storeId)->lineStore(), _caches.at(storeId)->lineCache,
               id);
  }
  std::shared_ptr<sj::SimpleLine> getSimpleLine(size_t id,
                                                size_t storeId = 0) const {
    return get(_stores.at(storeId)->simpleLineStore(),
               _caches.at(storeId)->simpleLineCache, id);
  }

  std::shared_ptr<sj::Area> getArea(size_t id, size_t storeId = 0) const {
    return get(_stores.at(storeId)->areaStore(), _caches.at(storeId)->areaCache,
               id);
  }

  std::shared_ptr<sj::SimpleArea> getSimpleArea(size_t id,
                                                size_t storeId = 0) const {
    return get(_stores.at(storeId)->simpleAreaStore(),
               _caches.at(storeId)->simpleAreaCache, id);
  }

  std::shared_ptr<sj::Point> getPoint(size_t id, size_t storeId = 0) const {
    return get(_stores.at(storeId)->pointStore(),
               _caches.at(storeId)->pointCache, id);
  }

  // the gid and sub id of the area / line with id, read without reading the
  // geometry, and cached in the id cache
  GeomId getAreaId(size_t id, size_t storeId = 0) const {
    return *getId(_stores.at(storeId)->areaStore(),
                  _caches.at(storeId)->areaIdCache, id);
  }

  GeomId getLineId(size_t id, size_t storeId = 0) const {
    return *getId(_stores.at(storeId)->lineStore(),
                  _caches.at(storeId)->lineIdCache, id);
  }

  std::pair<size_t, size_t> size() const;

  void prefetch(size_t id, size_t storeId = 0) const;

 private:
  // the caches for the geometries of a single GeometryStore
  struct StoreCaches {
    StoreCaches(const SpatialJoinCfg& cfg)
        : pointCache(cfg.geomCacheMaxSize, cfg.geomCacheMaxNumElements,
                     cfg.numCacheBuckets),
          areaCache(cfg.geomCacheMaxSize, cfg.geomCacheMaxNumElements,
                    cfg.numCacheBuckets),
          simpleAreaCache(cfg.geomCacheMaxSize, cfg.geomCacheMaxNumElements,
                          cfg.numCacheBuckets),
          lineCache(cfg.geomCacheMaxSize, cfg.geomCacheMaxNumElements,
                    cfg.numCacheBuckets),
          simpleLineCache(cfg.geomCacheMaxSize, cfg.geomCacheMaxNumElements,
                          cfg.numCacheBuckets),
          areaIdCache(cfg.geomCacheMaxSize, cfg.geomCacheMaxNumElements,
                      cfg.numCacheBuckets),
          lineIdCache(cfg.geomCacheMaxSize, cfg.geomCacheMaxNumElements,
                      cfg.numCacheBuckets) {}

    TypedGeometryCache<Point> pointCache;
    TypedGeometryCache<Area> areaCache;
    TypedGeometryCache<SimpleArea> simpleAreaCache;
    TypedGeometryCache<Line> lineCache;
    TypedGeometryCache<SimpleLine> simpleLineCache;

    // caches for the ids only, see getAreaId() / getLineId()
    TypedGeometryCache<GeomId> areaIdCache;
    TypedGeometryCache<GeomId> lineIdCache;
  };

  // returns the geometry stored at off in store, cached in the cache bucket of
  // off
  template <typename W>
  std::shared_ptr<W> get(const TypedGeometryStore<W>& store,
                         TypedGeometryCache<W>& cache, size_t off) const;

  // returns the gid and sub id of the geometry stored at off in store, cached
  template <typename W>
  std::shared_ptr<GeomId> getId(const TypedGeometryStore<W>& store,
                                TypedGeometryCache<GeomId>& cache,
                                size_t off) const;

  template <typename W>
  void prefetch(const TypedGeometryStore<W>& store,
                const TypedGeometryCache<W>& cache, size_t off) const;

  template <typename W>
  std::shared_ptr<W> cache(TypedGeometryCache<W>& cache, size_t off, W&& val,
                           size_t estSize, size_t cid) const;

  template <typename W>
  static std::pair<size_t, size_t> size(const TypedGeometryCache<W>& cache);

  const SpatialJoinCfg _cfg;

  std::vector<const GeometryStore*> _stores;
  std::vector<std::unique_ptr<StoreCaches>> _caches;
};

}  // namespace sj

#endif
