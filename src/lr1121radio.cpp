#include "lr1121radio.h"

namespace {

static const uint32_t rfswitch_dio_pins_radiomaster[] = {
    RADIOLIB_LR11X0_DIO5, RADIOLIB_LR11X0_DIO6,
    RADIOLIB_LR11X0_DIO7, RADIOLIB_LR11X0_DIO8,
    RADIOLIB_NC
};

static const Module::RfSwitchMode_t rfswitch_table_radiomaster[] = {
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

}

LR1121Radio* LR1121Radio::instance = nullptr;

LR1121Radio::LR1121Radio(int nss, int dio1, int rst, int busy)
        : module(nss, dio1, rst, busy),
          radio(&module)
{
}

bool LR1121Radio::begin(RadioMode mode, float freqMHz)
{
    SPI.begin(SOC_GPIO_PIN_ELRS_SCK, SOC_GPIO_PIN_ELRS_MISO, SOC_GPIO_PIN_ELRS_MOSI);

    int state;

    if(mode == RadioMode::FANET) {
        state = radio.begin(freqMHz);
        if(state != RADIOLIB_ERR_NONE) return false;

        radio.setBandwidth(250.0);
        radio.setSpreadingFactor(7);
        radio.setCodingRate(5);
        radio.setCRC(true);

        radio.setPreambleLength(8);
        radio.explicitHeader();

        radio.setSyncWord(0xF1);
        Serial.println("FANET is activated...\r\n");
    }
    else if(mode == RadioMode::FALARM) {
        state = radio.beginGFSK(freqMHz);
        if(state != RADIOLIB_ERR_NONE) return false;
        radio.setCRC(false, 0);
        radio.setWhitening(false, 0);
        radio.setBitRate(100.0);
        radio.setFrequencyDeviation(50.0);
        radio.setRxBandwidth(234.3);
        radio.setPreambleLength(8);
        radio.setDataShaping(RADIOLIB_SHAPING_0_5);

        radio.disableAddressFiltering();
        uint8_t falarmSyncWord[] = {0x99, 0xA5, 0xA9, 0x55, 0x66, 0x65, 0x96};
        radio.setSyncWord((uint8_t *)falarmSyncWord, (size_t)sizeof(falarmSyncWord));
        size_t pkt_size = 24u + 2u; // payload size 24 + crc size 2
        pkt_size+= pkt_size;        // due to Manchester encoding, the actual packet size on the air is doubled
        radio.fixedPacketLengthMode(pkt_size);
        Serial.println("FALARM is activated...\r\n");
    }
    radio.setRxBoostedGainMode(true);

    radio.setRfSwitchTable(rfswitch_dio_pins_radiomaster, rfswitch_table_radiomaster);
    state = radio.setOutputPower(2, true, 48); // 2dBm by default (low power mode)

    instance = this;

    attachInterrupt(digitalPinToInterrupt(module.getIrq()), isr, RISING);

    radio.startReceive();
    return true;
}

bool LR1121Radio::send(uint8_t* data, size_t len)
{
    int state = radio.transmit(data, len);
    radio.startReceive();
    return state == RADIOLIB_ERR_NONE;
}

void LR1121Radio::setFrequency(float mhz)
{
    radio.setFrequency(mhz);
}

void LR1121Radio::setTxPower(int dbm)
{
    int16_t state = radio.setOutputPower(dbm, true, 48);
}

bool LR1121Radio::readPacket(RadioPacket& pkt)
{
    size_t len = radio.getPacketLength();
    if(len > RADIO_MAX_PACKET_SIZE) {
        len = RADIO_MAX_PACKET_SIZE;
    }

    if(radio.readData(pkt.data, len) != RADIOLIB_ERR_NONE)
        return false;

    pkt.len = len;
    pkt.rssi = radio.getRSSI();
    pkt.snr  = radio.getSNR();

    return true;
}

void LR1121Radio::startReceive()
{
    radio.startReceive();
}

void IRAM_ATTR LR1121Radio::isr()
{
    if(instance) {
        instance->receivedFlag = true;  // direct, no wrapper
    }
}

void LR1121Radio::printDeviceInfo()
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
