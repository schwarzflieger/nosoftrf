#include <Arduino.h>
#include <stdint.h>
#include <limits.h>

#include "MAVLink/common/mavlink.h"
#include "vehiclecache.h"
#include "basicvehicle.h"
#include "utils.h"
#include "globals.h"


namespace
{
    static VehicleCacheEntry vehicle_cache[VEHICLE_CACHE_SIZE] = {};
}


// ----------------------------------------------------------
// Find an aircraft.
//
// Returns:
//   - Existing entry if ICAO address matches.
//   - First unused entry if available.
//   - Otherwise, clears and returns the oldest entry.
// ----------------------------------------------------------
VehicleCacheEntry* VehicleCache::findVehicle(uint32_t icao_address)
{
    if (icao_address == 0)
        return nullptr;

    VehicleCacheEntry* oldest = nullptr;

    for (auto& entry : vehicle_cache)
    {
        if (entry.icao_address == icao_address)
            return &entry;

        if (entry.icao_address == 0)
            return &entry;

        if (!oldest || entry.timestamp_us < oldest->timestamp_us)
            oldest = &entry;
    }

    if (oldest)
        *oldest = {};

    return oldest;
}


// ----------------------------------------------------------
// Update vehicle cache and calculate movement.
//
// Calculates velocity, course and climb only when the
// corresponding input field contains its invalid sentinel.
// ----------------------------------------------------------
uint16_t VehicleCache::updateVehicleCache(BasicVehicle& inout)
{
    if (!inout.valid || inout.address == 0)
        return 0;

    VehicleCacheEntry* cached = findVehicle(inout.address);

    if (!cached)
        return 0;

    const bool has_previous = (cached->icao_address == inout.address);

    const bool has_valid_previous_position = (cached->lat != INT32_MAX) &&
                                             (cached->lon != INT32_MAX) &&
                                             (cached->alt != INT32_MAX);

    const uint64_t now_us = Utils::getCurrentTime_us();

    // Update or restore aircraft type.
    if (inout.aircraft_type != 0 && inout.aircraft_type < ADSB_EMITTER_TYPE_ENUM_END)
    {
        cached->aircraft_type = inout.aircraft_type;
    }
    else
    {
        inout.aircraft_type = cached->aircraft_type;
    }

    cached->icao_address = inout.address; // mark as used even if position is invalid

    if (!has_previous)
    {
        cached->lat = INT32_MAX;
        cached->lon = INT32_MAX;
        cached->alt = INT32_MAX;
        cached->timestamp_us = now_us;
    }

    if (inout.lat == INT32_MAX || inout.lon == INT32_MAX || inout.alt == INT32_MAX)
    {
        return 0;
    }

    // Calculate movement from the previous position.
    if (has_previous && has_valid_previous_position && now_us > cached->timestamp_us)
    {
        const uint64_t dt = now_us - cached->timestamp_us;

        const uint32_t distance_mm = Utils::gpsDistance_mm(cached->lat, cached->lon, 0, inout.lat, inout.lon, 0);

        // Horizontal velocity: mm / us -> cm / s.
        if (inout.vel == UINT16_MAX)
        {
            const uint64_t velocity = (uint64_t)distance_mm * 100000ULL / dt;

            if (velocity < UINT16_MAX)
                inout.vel = (uint16_t)velocity;
        }

        // Course over ground.
        if (inout.cog == UINT16_MAX && distance_mm > 0)
        {
            inout.cog = Utils::bearing_cdeg(cached->lat, cached->lon, inout.lat, inout.lon);
        }

        // Vertical velocity: mm / us -> cm / s.
        if (inout.climb == INT16_MAX)
        {
            const int64_t alt_diff = (int64_t)inout.alt - cached->alt;
            const int64_t climb = (alt_diff * 100000LL) / (int64_t)dt;
            inout.climb = (int16_t)constrain(climb, (int64_t)INT16_MIN, (int64_t)INT16_MAX);
        }
    }

    // Store current position.
    cached->icao_address = inout.address;
    cached->lat = inout.lat;
    cached->lon = inout.lon;
    cached->alt = inout.alt;
    cached->timestamp_us = now_us;

    // Build MAVLink ADS-B validity flags.
    uint16_t flags = ADSB_FLAGS_VALID_COORDS | ADSB_FLAGS_VALID_ALTITUDE;

    if (inout.cog != UINT16_MAX)
        flags |= ADSB_FLAGS_VALID_HEADING;

    if (inout.vel != UINT16_MAX)
        flags |= ADSB_FLAGS_VALID_VELOCITY;

    if (inout.climb != INT16_MAX)
        flags |= ADSB_FLAGS_VERTICAL_VELOCITY_VALID;

    return flags;
}


// ----------------------------------------------------------
// Remove expired entries.
//
// The cache is packed: all occupied entries are at the
// beginning, followed by unused entries.
//
// An expired entry is replaced by the last occupied entry.
// ----------------------------------------------------------
void VehicleCache::loop()
{
    static uint64_t last_cleanup_us = 0;

    const uint64_t now_us = Utils::getCurrentTime_us();

    if (now_us - last_cleanup_us < VEHICLE_CACHE_TIMEOUT_US)
    {
        return;
    }

    last_cleanup_us = now_us;

    // Find the last occupied entry.
    uint16_t last = 0;

    while (last < VEHICLE_CACHE_SIZE && vehicle_cache[last].icao_address != 0)
    {
        ++last;
    }

    if (last == 0)
        return;

    --last;

    // Remove expired entries.
    uint16_t i = 0;

    while (i <= last && vehicle_cache[i].icao_address != 0)
    {
        if (now_us - vehicle_cache[i].timestamp_us >= VEHICLE_CACHE_TIMEOUT_US)
        {
            if (i != last) {
                vehicle_cache[i] = vehicle_cache[last];
            }
            vehicle_cache[last] = {};

            if (last == 0) {
                break;
            }
            --last;
        }
        else
        {
            ++i;
        }
    }
}
