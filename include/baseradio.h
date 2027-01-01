#pragma once

#include "radioqueue.h"

struct RadioModulePins {
    uint8_t nss;
    uint8_t dio1;
    uint8_t reset;
    uint8_t busy;

    uint8_t sck;
    uint8_t miso;
    uint8_t mosi;
};

class BaseRadio {
public:
    BaseRadio();
    virtual ~BaseRadio() = default;
    bool getPacket(RadioPacket& pkt);
    void loop();
    virtual void startReceive() = 0;
    virtual bool send(uint8_t* data, size_t len) = 0;

    /**
     * @brief Sets frequency in Hz
     * @param freqHz Frequency in Hz.
     * @return int16_t Error code - 0 for success. Currently the following error codes are defined in the RadioLib library:
     * - RADIOLIB_ERR_NONE (0): No error.
     * - RADIOLIB_ERR_UNKNOWN (-1): Unknown error.
     * - RADIOLIB_ERR_CHIP_NOT_FOUND (-2): Chip not found.
     * - RADIOLIB_ERR_MEMORY_ALLOCATION_FAILED (-3): Memory allocation failed.
     * - RADIOLIB_ERR_PACKET_TOO_LONG (-4): Packet too long.
     * - RADIOLIB_ERR_TX_TIMEOUT (-5): Transmission timeout.
     * - RADIOLIB_ERR_RX_TIMEOUT (-6): Reception timeout.
     * - RADIOLIB_ERR_CRC_MISMATCH (-7): CRC mismatch.
     * - RADIOLIB_ERR_INVALID_BANDWIDTH (-8): Invalid bandwidth.
     * - RADIOLIB_ERR_INVALID_SPREADING_FACTOR (-9): Invalid spreading factor.
     * - RADIOLIB_ERR_INVALID_CODING_RATE (-10): Invalid coding rate.
     * - RADIOLIB_ERR_INVALID_BIT_RANGE (-11): Invalid bit range.
     * - RADIOLIB_ERR_INVALID_FREQUENCY (-12): Invalid frequency.
     * - RADIOLIB_ERR_INVALID_OUTPUT_POWER (-13): Invalid output power.
     */
    virtual int16_t setFrequency(uint32_t freqHz) = 0;
    virtual bool begin(RadioMode mode) = 0;
    virtual void setTxPower(int dbm) = 0;
    virtual bool setReceiverGain(int gain) = 0;

    /**
     * @brief Retrieves the instantaneous RSSI (Received Signal Strength Indicator).
     * @return int32_t Instant RSSI in Q8 format (256 units per dB).
     */
    virtual int32_t getInstantRssi() const = 0;

    /**
     * @brief Prints radion device information to the serial console.
     */
    virtual void printDeviceInfo() const = 0;

    /**
     * @brief Retrieves the noise floor as an average of accumulated instant RSSI values.
     * @return int32_t Noise floor in Q8 format (256 units per dB).
     */
    int32_t getNoiseFloor() const { return _noiseFloor; }
    bool isCarrierDetected(int32_t dbAvobeNoiseFloor) const;
    RadioMode getMode() const { return _mode; }
protected:
    virtual bool readPacket(RadioPacket& pkt) = 0;
protected:
    virtual void updateNoiseFloor();
    virtual void noiseFloorUpdated(int32_t newNoiseFloor) {};
    void setMode(RadioMode mode) { _mode = mode; }
protected:
    RadioQueue queue;
    RadioMode _mode;
    volatile bool receivedFlag = false;
    int32_t _noiseFloor;   // Q8 format: 256 units per dB
    uint32_t _lastRssiSampleMs;
};
