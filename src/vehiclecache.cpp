#include <Arduino.h>
#include "vehiclecache.h"
#include "utils.h"
#include "globals.h"


static VehicleCacheEntry vehicle_cache[VEHICLE_CACHE_SIZE];
static uint32_t cache_index = 0;


VehicleCacheEntry* VehicleCache::updateVehicleCache(const VehicleCacheEntry& cacheEntry)
{
    VehicleCacheEntry* cachedVehicle = getCachedVehicle(cacheEntry);
    if (cachedVehicle != nullptr) {
        int32_t alt_diff = cacheEntry.altitude - cachedVehicle->altitude;
        uint32_t time_diff = cacheEntry.last_seen - cachedVehicle->last_seen;

        uint32_t speed_mmps = calcVehicleSpeed_mmps(cacheEntry, *cachedVehicle);
        if (speed_mmps > MAXIMUM_VEHICLE_SPEED_MMPS) {
            if (++cachedVehicle->wrong_speed_counter<=3) {
                // if wrong speed is reported more than 3 times, we will accept it, because otherwise we would stuck here
                return cachedVehicle;
            }
        }
        cachedVehicle->wrong_speed_counter = 0; // reset counter if speed is valid

        if ((alt_diff >= 1000 || alt_diff <= -1000) && time_diff>0) {
            // update vert speed if altitude difference is more than 1m to avoid noise
            cachedVehicle->vert_speed = (alt_diff*100000) / time_diff; // cm/s
        }
        else if (time_diff > 5000000) { // 5000000 is 5 seconds
            cachedVehicle->vert_speed = 0; // cm/s
        }
        cachedVehicle->altitude = cacheEntry.altitude;
        cachedVehicle->last_seen = cacheEntry.last_seen;
        cachedVehicle->lat = cacheEntry.lat;
        cachedVehicle->lon = cacheEntry.lon;
    }
    return cachedVehicle;
}

void VehicleCache::loop()
{
  static uint32_t last_cleanup = 0;
  uint64_t now = Utils::getCurrentTime_us();

  // run cleanup only every 10 seconds
  if (now - last_cleanup > 10000)
  {
    last_cleanup = now;
    for (uint32_t i = 0; i < cache_index; i++) {
      if ( (now - vehicle_cache[i].last_seen) >= VEHICLE_CACHE_TIMEOUT_US) {
        // remove entry from the cache
        if (i!=(cache_index-1)) {
          vehicle_cache[i] = vehicle_cache[cache_index-1];
        }
        cache_index--;
        break;
      }
    }
  }
}

/*
 * Returns speed in mm/s
 */
uint32_t VehicleCache::calcVehicleSpeed_mmps(const VehicleCacheEntry& cacheEntry1, const VehicleCacheEntry& cacheEntry2)
{
    int64_t dt = (int64_t)(cacheEntry1.last_seen - cacheEntry2.last_seen);
    if (dt <= 0) {
      // is in the cache but time stamps are equal, most probably because it was just added to the cache 
      return 0;
    }

    uint32_t dist = Utils::gpsDistance_mm(cacheEntry1.lat, cacheEntry1.lon, cacheEntry1.altitude,
                                          cacheEntry2.lat, cacheEntry2.lon, cacheEntry2.altitude);

    //uint32_t speed_mmps = (dist * 1000000ULL) / dt; // distance in mm divided by time in seconds (dt is in microseconds)

    return (uint32_t)((dist * 1000000ULL) / dt);
}

VehicleCacheEntry* VehicleCache::getCachedVehicle(const VehicleCacheEntry& cacheEntry, bool addIfNotFound)
{
    for (uint32_t i = 0; i < cache_index; i++) {
        if (vehicle_cache[i].icao == cacheEntry.icao) {
            return &vehicle_cache[i];
        }
    }
    if (cache_index < VEHICLE_CACHE_SIZE && addIfNotFound) {
        vehicle_cache[cache_index] = cacheEntry;
        return &vehicle_cache[cache_index++];
    }
    return nullptr; // cache is full
}


