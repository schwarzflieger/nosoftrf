#pragma once

#include <stdint.h>


class EpochTime
{
public:
    static void setTimeMicros(uint64_t epoch_us);
    static uint32_t now();
    static uint64_t nowMillis();
    static uint64_t nowMicros();
private:
    static uint64_t _epoch_ms_at_set;
    static uint32_t _epoch_us_fraction;
    static uint32_t _millis_at_set;
};
