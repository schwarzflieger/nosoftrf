#pragma once
#include <stdint.h>

struct VehicleCacheEntry
{
    uint32_t icao;
    int32_t lat;
    int32_t lon;
    uint64_t last_seen;
    int32_t altitude;
    int32_t vert_speed;
    uint32_t wrong_speed_counter;
};

class VehicleCache
{
public:
  static VehicleCacheEntry* updateVehicleCache(const VehicleCacheEntry& cacheEntry);
  static void loop();
private:
  static VehicleCacheEntry* getCachedVehicle(const VehicleCacheEntry& cacheEntry, bool addIfNotFound = true);
  static uint32_t calcVehicleSpeed_mmps(const VehicleCacheEntry& cacheEntry1, const VehicleCacheEntry& cacheEntry2);
};

