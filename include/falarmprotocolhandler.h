#pragma once

#include <cstdint>
#include <climits>

#include "radioprotocolhandler.h"


/**
 * @brief FLARM frequency-hopping protocol handler and transmission scheduler.
 *
 * Implements time-synchronized frequency selection and randomized
 * transmission timing based on the FLARM slot timing used by the
 * OGNbase reference implementation.
 *
 * The scheduler divides time into two slots per second:
 *
 * - Slot 0: 300–800 ms after the UTC second boundary.
 * - Slot 1: 800–1300 ms after the UTC second boundary.
 *
 * Slot 1 extends into the following UTC second. The scheduler accounts
 * for this by associating the first 300 ms of each second with slot 1
 * of the preceding second.
 *
 * For a frequency plan with two channels, the current FreqPlan
 * implementation selects:
 *
 * - Slot 0: channel 0.
 * - Slot 1: channel 1.
 *
 * Consequently, the scheduler attempts up to two transmissions per
 * second, using channels selected by FreqPlan for each slot.
 * If the FreqPlan defines only two channels, the scheduler attempts
 * to transmit once per second on each individual channel.
 *
 * @par Transmission timing
 * A randomized transmission start time is selected once on entry
 * into each slot. The random upper bound is exclusive.
 *
 * - Slot 0: randomized start in [400, 800 - MAX_PACKET_TRANSMISSION_TIME) ms.
 * - Slot 1: randomized start in [800, 1200 - MAX_PACKET_TRANSMISSION_TIME) ms.
 *
 * The latest permitted transmission start is therefore
 * 800 ms - protocol_air_time for slot 0 and
 * 1200 ms - protocol_air_time for slot 1.
 * If the scheduler reaches the deadline without having attempted
 * transmission, the transmission is skipped.
 *
 * @par Radio operation
 * The radio is configured to the channel selected for the active slot
 * and placed in receive mode. At the scheduled transmission time,
 * reception is stopped, transmit() is called, and reception is resumed
 * on the same frequency.
 *
 * Frequency changes occur at slot transitions when the selected
 * channel differs from the currently configured channel.
 *
 * @par Limitations
 * - At most one transmission attempt is made per slot.
 * - A failed transmission is not retried within the same slot.
 * - The scheduler assumes synchronous completion of transmit().
 * - The implemented slot timing follows the OGNbase reference
 *   implementation; this does not establish that all FLARM devices
 *   transmit in both slots.
 *
 * @note The scheduler requires a valid, synchronized UTC millisecond
 *       clock and frequent calls to loop().
 */
class FalarmProtocolHandler : public RadioProtocolHandler
{
    static constexpr uint8_t INVALID_CHANNEL = UINT8_MAX;
public:
    explicit FalarmProtocolHandler ();
    void loop() override;
    virtual RadioMode getRadioMode() const override;
    virtual RadioCodec* getRadioCodec() const override;
    virtual void init() override;
    virtual const rf_proto_desc_t* getRadioProtocolDescriptor() const override;
private:
    uint64_t currentSlotKey = UINT64_MAX;

    uint64_t txTime = 0;
    uint64_t txDeadline = 0;

    uint8_t currentChannel = INVALID_CHANNEL;

    bool txAttempted = false;
};

