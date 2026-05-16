#pragma once

#include <stdint.h>
#include "globals.h"

struct RadioPacket
{
    uint8_t data[RADIO_MAX_PACKET_SIZE];
    size_t len;
    int16_t rssi;
    int8_t snr;
};

class RadioQueue {
public:
    bool push(const RadioPacket& pkt);
    bool pop(RadioPacket& pkt);

private:
    RadioPacket buffer[RADIO_QUEUE_SIZE];
    volatile int head = 0;
    volatile int tail = 0;
};
