#pragma once

#include <stdint.h>

struct BasicVehicle;

struct VehicleCacheEntry
{
    uint32_t icao_address;  // 0 = unused
    int32_t  lat;           // degrees E7
    int32_t  lon;           // degrees E7
    int32_t  alt;           // mm
    uint8_t  aircraft_type; // MAVLink ADSB_EMITTER_TYPE
    uint64_t timestamp_us;  // epoch microseconds
};

class VehicleCache
{
public:
    static uint16_t updateVehicleCache(BasicVehicle& inout);
    static void loop();

private:
    static VehicleCacheEntry* findVehicle(uint32_t icao_address);
};
