#pragma once

#include "mavlinkvehicle.h"
#include "radiomode_enum.h"

struct BasicVehicle : MavlinkVehicle
{
    uint32_t address;

    uint8_t aircraft_type;

    int16_t climb;      // cm/s

    bool track_online;
    bool stealth;

    // ---------------- RADIO META ----------------
    int16_t rssi;
    int8_t snr;

    // ---------------- STATE ----------------
    bool valid;

    // ---------------- FANET SPECIFIC -----------
    uint8_t header_type;   // for fanet
    bool forward;
    bool signature;
    bool geoForward;
    bool ext_header;
    int16_t turn_rate;    // deg/s * 10 (fixed scale)

    // ---------------- FALARM SPECIFIC ----------
    uint8_t slot;
    uint8_t  address_type; // for falarm

    // ----------------- Radio Mode --------------
    RadioMode radioMode;
};

