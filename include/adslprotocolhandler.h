#pragma once

#include <cstdint>
#include <climits>

#include "radioprotocolhandler.h"


class AdslProtocolHandler : public RadioProtocolHandler
{
    struct Config
    {
        uint32_t averageIntervalMs;
        uint32_t backoffMinMs;
        uint32_t backoffMaxMs;
        uint32_t forcedTransmissionMs;
        uint32_t forcedPauseMs;
    };
    enum class State
    {
        WAITING,
        TRANSMITTING,
        BACKOFF,
        FORCED_PAUSE
    };
public:
    explicit AdslProtocolHandler();
    void loop() override;
    virtual RadioMode getRadioMode() const override;
    virtual RadioCodec* getRadioCodec() const override;
    virtual void init() override;
    virtual const rf_proto_desc_t* getRadioProtocolDescriptor() const override;
private:
    void doFrequencyHop();
    void scheduleNextSlot(uint64_t nowUs);
    uint32_t randomIntervalMs();
private:
    State _state = State::WAITING;
    Config _config;
    size_t _slot = 0;
    uint64_t _retryTimeMs = 0;
    uint64_t _attemptStartTimeMs = 0;
    uint64_t _forcedPauseUntilMs = 0;
};

