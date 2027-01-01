#include "baseradio.h"
#include "globals.h"



BaseRadio::BaseRadio()
    : _noiseFloor(-110 * 256), _lastRssiSampleMs(0u), _mode(RADIO_MODES_NUMBER)
{
    //_noiseFloor = -110 * 256;   // Q8 format: 256 units per dB
    //_lastRssiSampleMs = 0u;
}

bool BaseRadio::getPacket(RadioPacket& pkt)
{
    return queue.pop(pkt);
}

void BaseRadio::loop()
{
    if(!receivedFlag) {
        updateNoiseFloor();
        return;
    }

    receivedFlag = false;

    RadioPacket pkt;
    if(readPacket(pkt)) {
        queue.push(pkt);
    }
}


/**
 * @brief Updates the noise floor from the instantaneous RSSI.
 *
 * The noise floor is stored in Q8 format (256 units per dB) and is updated
 * at most every 20 ms using asymmetric smoothing:
 * - Negative delta: delta / 8 for fast tracking.
 * - Positive delta: delta / 64 for slow tracking.
 *
 * Integer division introduces a dead band around zero where the noise floor
 * is not updated:
 * - Negative delta: changes smaller than 8 Q8 units (8 / 256 = 0.03125 dB)
 *   are truncated to zero.
 * - Positive delta: changes smaller than 64 Q8 units (64 / 256 = 0.25 dB)
 *   are truncated to zero.
 *
 * This makes the noise floor respond quickly to increasing noise while
 * preventing small positive fluctuations from causing unnecessary updates.
 */
void BaseRadio::updateNoiseFloor()
{
    uint32_t now = millis();

    if ((now - _lastRssiSampleMs) >= 20u) // TODO: make this configurable. Now it is hardcoded to 20 ms
    {
        _lastRssiSampleMs = now;

        int32_t rssi = getInstantRssi();

        int32_t delta = rssi - _noiseFloor;

        if (delta < 0) {
            _noiseFloor += delta / 8;
        } else {
            _noiseFloor += delta / 64;
        }
        g_radioStatistics.radioNoiseFloor = _noiseFloor;
        noiseFloorUpdated(_noiseFloor);
    }
}

bool BaseRadio::isCarrierDetected(int32_t dbAvobeNoiseFloor) const
{
//    return (getInstantRssi() - _noiseFloor) > MIN_LBT_SIGNAL_LEVEL*256;
    return (getInstantRssi() - _noiseFloor) > dbAvobeNoiseFloor*256;
}
