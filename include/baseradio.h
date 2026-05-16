#pragma once

#include "radioqueue.h"

class BaseRadio {
public:
    bool getPacket(RadioPacket& pkt);
    void loop();
protected:
    virtual bool readPacket(RadioPacket& pkt) = 0;
    virtual void startReceive() = 0;
protected:
    RadioQueue queue;
    volatile bool receivedFlag = false;
};
