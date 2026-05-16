#pragma once
#include "fanetpacket.h"

#define FANET_TRACK_SIZE 32
#define FANET_DUP_TIMEOUT_MS 2000

struct FanetTrackEntry {
    uint8_t manufacturer;
    uint16_t id;
    uint32_t lastSeen;
};

class FanetFilter {
public:
    bool isDuplicate(const FanetPacket& pkt, uint32_t nowMs) {
        for(int i = 0; i < FANET_TRACK_SIZE; i++) {
            if(entries[i].manufacturer == pkt.vendor &&
               entries[i].id == pkt.address) {

                if(nowMs - entries[i].lastSeen < FANET_DUP_TIMEOUT_MS) {
                    return true;
                }

                entries[i].lastSeen = nowMs;
                return false;
            }
        }

        entries[next] = {
            pkt.vendor,
            pkt.address,
            nowMs
        };

        next = (next + 1) % FANET_TRACK_SIZE;

        return false;
    }

private:
    FanetTrackEntry entries[FANET_TRACK_SIZE] = {};
    int next = 0;
};
