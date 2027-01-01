#pragma once

#include <Arduino.h>
#include <RadioLib.h>
#include "baseradio.h"
//#include "radiomode_enum.h"
#include "radiodriver.h"

namespace {
#if defined(HW_RADIOMASTER_XR1)
static const uint32_t rfswitch_dio_pins[] = {
    RADIOLIB_LR11X0_DIO5, RADIOLIB_LR11X0_DIO6,
    RADIOLIB_LR11X0_DIO7, RADIOLIB_LR11X0_DIO8,
    RADIOLIB_NC
};
static const Module::RfSwitchMode_t rfswitch_table[] = {
    // mode                  DIO5  DIO6  DIO7  DIO8
    { LR11x0::MODE_STBY,   { LOW,  LOW,  LOW,  LOW  } },
    // SKY13373 ( V1-DIO7 V2-DIO8 )
    { LR11x0::MODE_RX,     { LOW,  LOW,  HIGH, HIGH } },
    { LR11x0::MODE_TX,     { LOW,  LOW,  LOW,  HIGH } },
    { LR11x0::MODE_TX_HP,  { LOW,  LOW,  LOW,  HIGH } },
    // AT2401C ( RXEN-DIO5 TXEN-DIO6 )
    { LR11x0::MODE_TX_HF,  { LOW,  HIGH, HIGH, LOW  } },
    { LR11x0::MODE_GNSS,   { LOW,  LOW,  LOW,  LOW  } },
    { LR11x0::MODE_WIFI,   { HIGH, LOW,  HIGH, LOW  } },
    END_OF_MODE_TABLE,
};
#else
static const uint32_t rfswitch_dio_pins[] = {
    RADIOLIB_NC
};
static const Module::RfSwitchMode_t rfswitch_table[] = {
    END_OF_MODE_TABLE
};
#endif
}


class LR1121Radio : public RadioDriver<LR1121> {
public:
    LR1121Radio(const RadioModulePins& pins);
    void setTxPower(int dbm) override;
    void printDeviceInfo() const override;
protected:
    bool configureRfSwitch() override;
};

LR1121Radio::LR1121Radio(const RadioModulePins& pins)
  : RadioDriver<LR1121>(pins)
{
}

void LR1121Radio::setTxPower(int dbm)
{
    int16_t state = radio.setOutputPower(dbm, true, 48);
}

void LR1121Radio::printDeviceInfo() const
{
    LR11x0VersionInfo_t info;
    radio.getVersionInfo (&info);

    Serial.printf("Radio Hardware revision: %d\r\n", info.hardware);

    const char* deviceName = nullptr;
    switch(info.device) {
        case RADIOLIB_LR11X0_DEVICE_LR1110:
            deviceName = "LR1110";
            break;
        case RADIOLIB_LR11X0_DEVICE_LR1120:
            deviceName = "LR1120";
            break;
        case RADIOLIB_LR11X0_DEVICE_LR1121:
            deviceName = "LR1121";
            break;
        case RADIOLIB_LR11X0_DEVICE_BOOT:
            deviceName = "Bootloader mode";
            break;
        default:
            deviceName = "Unknown";
            break;
    }
    Serial.printf("Radio Device: %s\r\n", deviceName);

    Serial.printf("Radio Firmware: %d.%d\r\n", info.fwMajor, info.fwMinor);
}

bool LR1121Radio::configureRfSwitch()
{
    radio.setRfSwitchTable(rfswitch_dio_pins, rfswitch_table);
    return true;
}