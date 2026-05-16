#pragma once

#include <stdint.h>
#include "radiocodec.h"
#include "radioqueue.h"
#include "basicvehicle.h"


// ----------------------------------------------------------
class FalarmCodec : public RadioCodec
{
public:
    bool decode(const RadioPacket& rp, BasicVehicle& out) override;
    bool encode(const BasicVehicle& rp, RadioPacket& out) override;
    uint32_t getMinumimTxDelay() override;
    uint32_t getMaximumTxDelay() override;
private:
    static bool decode_v6(uint8_t* buf, BasicVehicle& out);
    static bool decode_v7(uint8_t* buf, BasicVehicle& out);
};

