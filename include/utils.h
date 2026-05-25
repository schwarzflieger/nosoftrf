#pragma once

#include <stdint.h>

class Utils
{
public:
    static uint32_t getChipId();
    static void printSystemInfo();
    static uint32_t getRandomNumber(uint32_t min, uint32_t max);
    static uint32_t isqrt64(uint64_t x);
    static uint32_t gpsDistance_mm(int32_t lat1, int32_t lon1, int32_t alt1, int32_t lat2, int32_t lon2, int32_t alt2);
    static uint64_t getCurrentTime_us();
    static int lookupGeoidSeparation_e7(int32_t lat_e7, int32_t lon_e7);
};

