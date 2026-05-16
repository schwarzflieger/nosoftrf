#pragma once

#include "radioqueue.h"
#include "basicvehicle.h"


class RadioCodec
{
public:
    virtual bool decode(const RadioPacket& rp, BasicVehicle& out) = 0;
    virtual bool encode(const BasicVehicle& in, RadioPacket& rp) = 0;
    virtual uint32_t getMinumimTxDelay() = 0;
    virtual uint32_t getMaximumTxDelay() = 0;
private:
};

