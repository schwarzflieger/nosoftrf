#include <cstdint>
#include <climits>

#include "falarmprotocolhandler.h"
#include "falarmcodec.h"
#include "utils.h"


const rf_proto_desc_t falarm_proto_desc = {
  .name            = {'F','A','L','A','R','M', 0},
  .type            = RF_PROTOCOL_LEGACY,
  .modulation_type = RF_MODULATION_TYPE_2FSK,
  .preamble_size   = 1,
  .syncword        = {0x99, 0xA5, 0xA9, 0x55, 0x66, 0x65, 0x96},
  .syncword_size   = 7,
  .payload_size    = 24,
  .payload_offset  = 0,
  .crc_size        = 2,
  .bitrate         = RF_BITRATE_100KBPS,
  .deviation       = RF_FREQUENCY_DEVIATION_50KHZ,
  .whitening       = RF_WHITENING_MANCHESTER,
  .bandwidth       = RF_RX_BANDWIDTH_SS_125KHZ,

  .air_time        = 6, /*ms*/
};


FalarmProtocolHandler::FalarmProtocolHandler() : RadioProtocolHandler()
{
}

void FalarmProtocolHandler::init()
{
    Serial.println("FALARM handler is initialized");
}

RadioMode FalarmProtocolHandler::getRadioMode() const
{
  return RadioMode::FALARM;
}

RadioCodec* FalarmProtocolHandler::getRadioCodec() const
{
  static FalarmCodec codec;
  return &codec;
}

const rf_proto_desc_t* FalarmProtocolHandler::getRadioProtocolDescriptor() const
{
    return &falarm_proto_desc;
}

void FalarmProtocolHandler::loop()
{
    const uint64_t now = Utils::getCurrentTime_ms();
    const uint32_t utcSecond = static_cast<uint32_t>(now / 1000);
    const uint16_t ms = static_cast<uint16_t>(now % 1000);

    // Determine the active FLARM slot.
    // Slot 1 continues across the UTC second boundary.
    uint32_t rfTime;
    uint8_t slot;

    if (ms < 300)
    {
        // First 300 ms belong to slot 1 of the previous second.
        if (utcSecond == 0)
            return;

        rfTime = utcSecond - 1;
        slot = 1;
    }
    else if (ms < 800)
    {
        rfTime = utcSecond;
        slot = 0;
    }
    else
    {
        rfTime = utcSecond;
        slot = 1;
    }

    const uint64_t slotKey = (static_cast<uint64_t>(rfTime) << 1) | slot;

    // Initialize the transmission timing once per slot.
    if (slotKey != currentSlotKey)
    {
        currentSlotKey = slotKey;
        txAttempted = false;

        const uint32_t txStartMin = (slot == 0) ? 400 : 800;
        const uint32_t txStartMax = (slot == 0) ? 800 : 1200;

        const uint64_t slotReference_ms = static_cast<uint64_t>(rfTime) * 1000;

        // Random TX start; upper bound is exclusive.
        txTime = slotReference_ms + Utils::getRandomNumber(txStartMin, txStartMax - falarm_proto_desc.air_time);

        // Latest allowed TX start.
        txDeadline = slotReference_ms + txStartMax - falarm_proto_desc.air_time;
    }

    // Determine the channel for this slot.
    const uint8_t channel = _freqPlan.getChannel(rfTime, slot, 0);

    const uint32_t frequencyHz = _freqPlan.getChanFrequency(channel);

    // Ensure the radio is configured for the current slot.
    // This is also retried if a previous radio operation failed.
    if (currentChannel != channel)
    {
//        stopReceive();

        if (setFrequency(frequencyHz) != 0)
        {
            currentChannel = INVALID_CHANNEL;
            return;
        }

#if 0 
TODO: it should be decided if we need startReceive interface function of the RadioProtocolHandler
      currently, send function itself calls startReceive, so atm I see no need to have startReceive in the interface
        if (!startReceive())
        {
            currentChannel = INVALID_CHANNEL;
            return;
        }
#endif
        currentChannel = channel;
    }

    // At most one TX attempt per slot.
    if (txAttempted)
        return;

    // The TX window has expired.
    if (now >= txDeadline)
    {
        txAttempted = true;
        return;
    }

    // Wait until the randomized TX time.
    if (now < txTime)
        return;

    // Attempt transmission once, then resume reception.
    txAttempted = true;

    transmit();
}

