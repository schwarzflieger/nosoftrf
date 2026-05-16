#include "baseradio.h"

bool BaseRadio::getPacket(RadioPacket& pkt)
{
    return queue.pop(pkt);
}

void BaseRadio::loop()
{
    if(!receivedFlag) return;
    receivedFlag = false;

    RadioPacket pkt;
    if(readPacket(pkt)) {
        queue.push(pkt);
    }
}
