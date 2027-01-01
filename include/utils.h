#pragma once

#include <stdint.h>

class Utils
{
public:
    static constexpr unsigned long XXTEA_DELTA{0x9E3779B9};
public:
    static uint32_t getChipId();
    static void printSystemInfo();
    static uint32_t getRandomNumber(uint32_t min, uint32_t max);
    static uint32_t isqrt64(uint64_t x);
    static uint32_t gpsDistance_mm(int32_t lat1, int32_t lon1, int32_t alt1, int32_t lat2, int32_t lon2, int32_t alt2);
    static uint16_t bearing_cdeg(int32_t lat1, int32_t lon1, int32_t lat2, int32_t lon2);
    static uint64_t getCurrentTime_us();
    static uint64_t getCurrentTime_ms();
    static int lookupGeoidSeparation_e7(int32_t lat_e7, int32_t lon_e7);
    static bool manchesterDecode(const uint8_t* in, size_t in_len, uint8_t* out, size_t& out_len, bool invert = false);
    static bool manchesterEncode(const uint8_t* in, size_t in_len, uint8_t* out, size_t& out_len, bool invert = false);
    static void xxtea(uint32_t *v, int8_t n, const uint32_t key[4]);
    static uint32_t ads_crc24(const uint8_t* data, uint8_t len);
};

