#include <cstdint>
#include <climits>

#include "adslprotocolhandler.h"
#include "adslcodec.h"
#include "utils.h"

const rf_proto_desc_t adsl_proto_desc = {
  .name            = {'A','D','S','-','L', 0},
  .type            = RF_PROTOCOL_ADSL_860,
  .modulation_type = RF_MODULATION_TYPE_2FSK,
  .preamble_size   = 1,
  .syncword        = {0x55, 0x99, 0x95, 0xA6, 0x9A, 0x65, 0xA9, 0x6A},
  .syncword_size   = 8,
  .payload_size    = 21,
  .payload_offset  = 0,
  .crc_size        = 3,
  .bitrate         = RF_BITRATE_100KBPS,
  .deviation       = RF_FREQUENCY_DEVIATION_50KHZ,
  .whitening       = RF_WHITENING_MANCHESTER,
  .bandwidth       = RF_RX_BANDWIDTH_SS_125KHZ,

  .air_time        = 6, /* ms */
};




AdslProtocolHandler::AdslProtocolHandler() : RadioProtocolHandler()
{
}

void AdslProtocolHandler::init()
{
    Serial.println("ADS-L handler is initialized");

    _config = {
        .averageIntervalMs = 1000,
        .backoffMinMs = 15,
        .backoffMaxMs = 250,
        .forcedTransmissionMs = 3000,
        .forcedPauseMs = 2000
    };

    _state = State::WAITING;

    const uint64_t nowMs = Utils::getCurrentTime_ms();

    // Randomize the initial transmission time.
    _retryTimeMs = nowMs + randomIntervalMs();
}

RadioMode AdslProtocolHandler::getRadioMode() const
{
  return RadioMode::ADSL;
}

RadioCodec* AdslProtocolHandler::getRadioCodec() const
{
  static AdslCodec codec;
  return &codec;
}

const rf_proto_desc_t* AdslProtocolHandler::getRadioProtocolDescriptor() const
{
    return &adsl_proto_desc;
}

void AdslProtocolHandler::loop()
{
    uint64_t nowMs = Utils::getCurrentTime_ms();

    switch (_state)
    {
    case State::WAITING:
        if (nowMs < _retryTimeMs)
            break;

        // Start a new transmission attempt.
        _attemptStartTimeMs = nowMs;
        _state = State::TRANSMITTING;

        // fallthrough;

    case State::BACKOFF:
        if (_state == State::BACKOFF)
        {
            if (nowMs < _retryTimeMs)
                break;

            _state = State::TRANSMITTING;
        }

        // fallthrough

    case State::TRANSMITTING:
    {
        const bool carrierDetected = isCarrierDetected(MIN_LBT_SIGNAL_LEVEL);

        // Refresh time in case carrier detection takes some time.
        nowMs = Utils::getCurrentTime_ms();

        const uint64_t attemptTimeMs = nowMs - _attemptStartTimeMs;

        const bool forced = carrierDetected && attemptTimeMs >= _config.forcedTransmissionMs;

        if (carrierDetected && !forced)
        {
            // Channel is busy: perform randomized backoff.
            const uint32_t backoffMs = Utils::getRandomNumber(_config.backoffMinMs, _config.backoffMaxMs);
            const uint64_t backoffUntilMs = nowMs + backoffMs;
            const uint64_t forcedDeadlineMs = _attemptStartTimeMs + _config.forcedTransmissionMs;

            // Never postpone the forced transmission beyond its deadline.
            _retryTimeMs = (backoffUntilMs < forcedDeadlineMs) ? backoffUntilMs : forcedDeadlineMs;
            _state = State::BACKOFF;
            break;
        }

        // Channel is free, or forced transmission is required.
        transmit();

        // Change frequency only after transmitting.
        doFrequencyHop();

        nowMs = Utils::getCurrentTime_ms();

        if (forced)
        {
            // Forced transmission: pause before starting another attempt.
            _forcedPauseUntilMs = nowMs + _config.forcedPauseMs;
            _state = State::FORCED_PAUSE;
            break;
        }

        // Schedule the next transmission relative to the actual
        // transmission time.
        scheduleNextSlot(nowMs);

        _state = State::WAITING;
        break;
    }
    case State::FORCED_PAUSE:
        if (nowMs < _forcedPauseUntilMs)
            break;

        // Start the next LBT attempt immediately after the pause.
        _retryTimeMs = nowMs;
        _state = State::WAITING;
        break;

    default:
        break;
    }
}

void AdslProtocolHandler::doFrequencyHop()
{
    if (++_slot > 1)
        _slot = 0;

    const uint32_t frequencyHz = _freqPlan.getChanFrequency(_slot);

    setFrequency(frequencyHz);
}

void AdslProtocolHandler::scheduleNextSlot(uint64_t nowMs)
{
      _retryTimeMs = nowMs + randomIntervalMs();
}

uint32_t AdslProtocolHandler::randomIntervalMs()
{
    const uint32_t minInterval =
        _config.averageIntervalMs / 2;

    const uint32_t maxInterval =
        _config.averageIntervalMs +
        (_config.averageIntervalMs - minInterval);

    return Utils::getRandomNumber(minInterval, maxInterval);
}
