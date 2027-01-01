#pragma once

#include <Arduino.h>
#include <RadioLib.h>
#include "baseradio.h"
//#include "radiomode_enum.h"
#include "radiodriver.h"



class LR2021Radio : public RadioDriver<LR2021> {
public:
    LR2021Radio(const RadioModulePins& pins);
    void setTxPower(int dbm) override;
    bool setReceiverGain(int gain) override;
    void printDeviceInfo() const override;
protected:
    bool configureOok(const rf_proto_desc_t* descriptor,  uint32_t freqHz) override;
    void noiseFloorUpdated(int32_t newNoiseFloor) override;
};

LR2021Radio::LR2021Radio(const RadioModulePins& pins)
    : RadioDriver<LR2021>(pins)
{
    radio.irqDioNum = 9; // this needs to be set before begin() is called, otherwise the radio will not work properly
}

void LR2021Radio::setTxPower(int dbm)
{
    int16_t state = radio.setOutputPower(dbm);
}

void LR2021Radio::printDeviceInfo() const
{
    uint8_t major, minor;
    int16_t state = radio.getVersion(&major, &minor);
    if (state == RADIOLIB_ERR_NONE) {
        Serial.printf("Radio Device: %s\r\n", "LR2021");
        Serial.printf("Radio Hardware revision: %d.%d\r\n", major, minor);
    }
    else {
        Serial.printf("Failed to get radio version: %d\r\n", state);
        return;
    }

    // TODO: getVoltage returns 0.0
    //float voltage = radio.getVoltage();
    //Serial.printf("Radio supply voltage: %.3f\r\n", voltage);
}

bool LR2021Radio::configureOok (const rf_proto_desc_t* descriptor,  uint32_t freqHz)
{
    //Serial.printf("configure ook with freq: %d V\n\r", freqHz);
    int16_t state;

    // Initialize LR2021 in OOK mode at 1090 MHz
    state = radio.beginOOK((float)freqHz/1e6);
    if (state != RADIOLIB_ERR_NONE) {
        return false;
    }

    if (descriptor->type == RF_PROTOCOL_ADSB_1090) {
        // The calibration frequency is specified in 4 MHz steps. For 1090 MHz:
        // 1090 / 4 = 272 and 2 other frequencies aren't used
        uint16_t frequencies[3] = { 272, 0, 0 };
        state = radio.calibrateFrontEnd(frequencies);
        if (state != RADIOLIB_ERR_NONE) {
            Serial.printf("CalibrateFrontEnd failed: %d\n", state);
            return false;
        }
    }

    uint32_t bitRate = 0u;
    switch(descriptor->bitrate) {
    case RF_BITRATE_2000KBPS:
        bitRate = 2000000;
        break;
    case RF_BITRATE_1042KBPS:
        bitRate = 1042000;
        break;
    case RF_BITRATE_100KBPS:
        bitRate = 100000;
        break;
    case RF_BITRATE_38400:
        bitRate = 38400;
        break;
    default:
        break;
    }
    if (bitRate == 0) {
        return false;    // not yet supported bitrate
    }

    uint8_t rxBandwidth = 0u;
    switch(descriptor->bandwidth) {
    case RF_RX_BANDWIDTH_SS_3076KHZ:
        rxBandwidth = 0u;
        break;
    case RF_RX_BANDWIDTH_SS_1567KHZ:
        rxBandwidth = RADIOLIB_LR2021_GFSK_OOK_RX_BW_2222;
        break;
    case RF_RX_BANDWIDTH_SS_250KHZ:
        rxBandwidth = RADIOLIB_LR2021_GFSK_OOK_RX_BW_307_7;
        break;
    case RF_RX_BANDWIDTH_SS_200KHZ:
        rxBandwidth = RADIOLIB_LR2021_GFSK_OOK_RX_BW_238_1;
        break;
    case RF_RX_BANDWIDTH_SS_166KHZ:
        rxBandwidth = RADIOLIB_LR2021_GFSK_OOK_RX_BW_185_2;
        break;
    case RF_RX_BANDWIDTH_SS_125KHZ:
        rxBandwidth = RADIOLIB_LR2021_GFSK_OOK_RX_BW_153_8;
        break;
    case RF_RX_BANDWIDTH_SS_100KHZ:
        rxBandwidth = RADIOLIB_LR2021_GFSK_OOK_RX_BW_119_0;
        break;
    case RF_RX_BANDWIDTH_SS_62KHZ:
        rxBandwidth = RADIOLIB_LR2021_GFSK_OOK_RX_BW_76_9;
        break;
    case RF_RX_BANDWIDTH_SS_50KHZ:
        rxBandwidth = RADIOLIB_LR2021_GFSK_OOK_RX_BW_59_5;
        break;
    default:
        break; // so by default the widest rx bandwidth is used 3076khz
    }
    // OOK modulation parameters
    state = radio.setOokModulationParams(
        bitRate,      // Bit rate
        0x00,         // Pulse shaping: none
        rxBandwidth , // RX bandwidth: 3076.9 kHz
        0x00          // OOK depth
    );
    if (state != RADIOLIB_ERR_NONE) {
        return false;
    }

    // Packet parameters
    state = radio.setOokPacketParams(
        16,       // Preamble length
        0x00,     // Address comparison: disabled
        0x00,     // Fixed packet format
        descriptor->payload_size, // Payload length
        0x00,     // CRC: disabled
        0x00      // Manchester: disabled
    );
    if (state != RADIOLIB_ERR_NONE) {
        return false;
    }

    // ADS-B sync word: 0xA6, 8 bits, MSB first
    state = radio.setOokSyncword(&descriptor->syncword[0], descriptor->syncword_size, true);
    if (state != RADIOLIB_ERR_NONE) {
        return false;
    }
//    const uint8_t dummy = 0;
//    state = radio.setOokSyncword(&dummy, 0, true); // no syncword
//    if (state != RADIOLIB_ERR_NONE) return false;

    if (_mode == RadioMode::ADSB)
    {
        // Detector pattern
        state = radio.setOokDetector(
            0xA902,   // Detector pattern includes first 4 bits of the DF field
            15,       // Pattern length (16 bits, encoded as N-1)
            0,        // Number of repeaters
            false,    // Sync word is not raw
            false,    // SOF delimiter: falling edge
            0         // SOF delimiter length
        );
        if (state != RADIOLIB_ERR_NONE) {
            return false;
        }
    }

    return true;
}

void LR2021Radio::noiseFloorUpdated(int32_t newNoiseFloor)
{
    // TODO: at the moment I don't adjust the OOK detection threshold based on the
    //       noise floor becuase I haven't seen an improvement in reception compared to the defaults.
    return;

    static int32_t oldNoiseFloor = INT32_MAX;
    if (_mode == RadioMode::ADSB) {
        newNoiseFloor /= 256; // convert to dBm
        int32_t diff = newNoiseFloor - oldNoiseFloor;
        if (diff < 0) {diff = -diff;}
        if (diff > 2) {
            oldNoiseFloor = newNoiseFloor;
            radio.setOokDetectionThreshold(newNoiseFloor + 3); // 3 dB above noise floor
            //Serial.printf("LR2021 noise floor updated: %d\r\n", newNoiseFloor);
        }
    }
}

bool LR2021Radio::setReceiverGain(int gain)
{
    int16_t state = radio.setGain(gain);
    return state == RADIOLIB_ERR_NONE;
}