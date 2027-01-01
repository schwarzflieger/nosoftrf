#pragma once

#include <Preferences.h>
#include "basicvehicle.h"
#include "txpower_enum.h"


// Hardware-specific configuration
#if defined(HW_RADIOMASTER_XR1)
    #define RADIO_MODULE_LR1121
    #define HAS_RGB_LED
    #define HAS_RF_SWITCH
#elif defined(HW_CUSTOM_LR2021)
    #define RADIO_MODULE_LR2021
    #define HAS_PWM_LED
#else
    #error "Unknown hardware target"
#endif

#define SOC_GPIO_PIN_NOT_CONNECTED (-1)

/* ===================== PIN CONFIG ===================== */
#if defined(HW_RADIOMASTER_XR1)
    #define SOC_GPIO_PIN_UART_PASS_RX 18
    #define SOC_GPIO_PIN_UART_PASS_TX 19

    #define SOC_GPIO_PIN_UART_FC_RX 20
    #define SOC_GPIO_PIN_UART_FC_TX 21

    // SPI
    #define SOC_GPIO_PIN_RADIO_MOSI 4
    #define SOC_GPIO_PIN_RADIO_MISO 5
    #define SOC_GPIO_PIN_RADIO_SCK 6
    #define SOC_GPIO_PIN_RADIO_SS 7

    #define SOC_GPIO_PIN_RADIO_BUSY 3
    #define SOC_GPIO_PIN_RADIO_RST 2
    #define SOC_GPIO_PIN_RADIO_DIO9 1

    #define SOC_GPIO_PIN_LED 8
#elif (HW_CUSTOM_LR2021)
    #define SOC_GPIO_PIN_UART_PASS_RX SOC_GPIO_PIN_NOT_CONNECTED
    #define SOC_GPIO_PIN_UART_PASS_TX SOC_GPIO_PIN_NOT_CONNECTED

    #define SOC_GPIO_PIN_UART_FC_RX 21
    #define SOC_GPIO_PIN_UART_FC_TX 20

    // SPI
    #define SOC_GPIO_PIN_RADIO_MOSI 6
    #define SOC_GPIO_PIN_RADIO_MISO 5
    #define SOC_GPIO_PIN_RADIO_SCK 4
    #define SOC_GPIO_PIN_RADIO_SS 7

    #define SOC_GPIO_PIN_RADIO_BUSY 3
    #define SOC_GPIO_PIN_RADIO_RST 2
    #define SOC_GPIO_PIN_RADIO_DIO9 1

    #define SOC_GPIO_PIN_LED 8
#endif


#define RADIO_MAX_PACKET_SIZE 64 // this should be enough for fanet(15) and falarm((24paylod+2crc)*2)
#define RADIO_QUEUE_SIZE 16

#define MAVLINK_SYS_ID   1
#define MAVLINK_COMP_ID  1

// enable/disable FANET packet forwarding
// Though softrf has it enabled, we disable it,
// because only local devices should be hearing us
#define FANET_ENABLE_PACKET_FORWARDING 0

// For unregistered Devices/Manufacturers: Set the Manufacturer to 0xFC or 0xFD and
// choose a random ID between 0x0001 and 0xFFFE.
#define NO_SOFTRF_FANET_VENDOR_ID 0xFCu

#define TRACK_THIS_VEHICLE_ONLINE 0 // set this to 1 to enable online tracking
#define FALARM_DO_STEALTH_THIS_VEHICLE 0 // set this to 1 to enable stealth mode for this vehicle (no tracking, no altitude info, no aircraft type info)

//#define SERIAL_SPEED 57600
#define SERIAL_SPEED 115200

#define VEHICLE_CACHE_SIZE 64
#define VEHICLE_CACHE_TIMEOUT_US 10*60*1e6 // 10 minutes

#define MAXIMUM_VEHICLE_SPEED_MMPS 250000u // 250 m/s or 900 km/h

#define MIN_LBT_SIGNAL_LEVEL 5 // dB above noise floor for LBT (Listen Before Talk) carrier detection

#define ENABLE_SPEED_FILTER

struct RadioStatistics
{
    uint32_t packetsReceived;
    uint32_t packetsSent;
    uint32_t invalidLengthPackets;
    uint32_t invalidPacketTypes;
    uint32_t invalidCrcPackets;
    uint32_t flPacketsV6;
    uint32_t flPacketsV7;
    uint32_t speedFiltered;
    int32_t radioNoiseFloor;
};

extern RadioStatistics g_radioStatistics;

extern Preferences g_prefs;

extern BasicVehicle g_thisVehicle;

extern TxPower g_txPower;
