#ifndef __FREQPLAN_H__
#define __FREQPLAN_H__

#include <stdint.h>
#include "radioprotocol.h"

/********************************************************************************
 * Original code:
 * https://raw.githubusercontent.com/moshe-braner/Open-Glider-Network-Groundstation/refs/heads/main/libraries/OGN/freqplan.h
 *
 * I only formatted the original code and also all default function parameters were removed because
 * one needs to understand how to call class functions and what parameters mean.
 *
 * No code validation was performed, so blame me not if it doesn't work correctly
 *******************************************************************************/

enum
{
    RF_BAND_AUTO = 0,  // Deprecated - treated as EU
    RF_BAND_EU   = 1,  // 868.2 MHz band
    RF_BAND_US   = 2,  // 915 MHz band
    RF_BAND_AU   = 3,  // 921 MHz band
    RF_BAND_NZ   = 4,  // 869.2x MHz band
    RF_BAND_RU   = 5,  // 868.8 MHz band
    RF_BAND_CN   = 6,  // 470 MHz band
    RF_BAND_UK   = 7,  // 869.52 MHz band; deprecated - treated as EU
    RF_BAND_IN   = 8,  // 866.0 MHz band
    RF_BAND_IL   = 9,  // 916.2 MHz band
    RF_BAND_KR   = 10, // 920.9 MHz band
    RF_BAND_COUNT
};


class FreqPlan
{
public:
    uint8_t  Protocol;    // 0=Legacy, 1=OGNTP, 2=P3I, 3=ADS-B (1090ES),
                          // 4=UAT, 5=FANET, 6=GDL90, 7=Latest, 8=ADS-L
    uint8_t  Plan;        // 1=Europe, 2=USA/Canada, 3=Australia/Chile,
                          // 4=New Zealand, ...
    uint8_t  Channels;    // Number of channels
    uint32_t BaseFreq;    // [Hz] Base channel (#0) frequency
    uint32_t ChanSepar;   // [Hz] Channel spacing
    int8_t   MaxTxPower;  // Maximum EIRP in dBm
    uint8_t  Bandwidth;   // FANET only

    static const uint8_t MaxChannels = 65;

public:
    void setPlan(uint8_t NewPlan, uint8_t NewProto)
    {
        Protocol = NewProto;
        Plan = NewPlan;

        switch (Protocol)
        {
            case RF_PROTOCOL_P3I:
            {
                BaseFreq = 869525000;
                ChanSepar = 200000;
                Channels = 1;
                MaxTxPower = 27;
            }
            break;

            case RF_PROTOCOL_ADSB_1090:
            {
                BaseFreq = 1090000000;
                ChanSepar = 2000000;
                Channels = 1;
                MaxTxPower = -10;
            }
            break;

            case RF_PROTOCOL_ADSB_UAT:
            {
                BaseFreq = 978000000;
                ChanSepar = 2000000;
                Channels = 1;
                MaxTxPower = -10;
            }
            break;

            case RF_PROTOCOL_FANET:
            {
                ChanSepar = 400000;
                Channels = 1;

                switch (Plan)
                {
                    case RF_BAND_US:
                    case RF_BAND_AU:
                    case RF_BAND_NZ:
                    case RF_BAND_CN:
                        // ISM 915-928 MHz; NZ spectrum plan noted in source
                        BaseFreq = 920800000;
                        Bandwidth = RF_RX_BANDWIDTH_SS_250KHZ; // BW500
                        MaxTxPower = 15;
                        break;

                    case RF_BAND_IN:
                        BaseFreq = 866200000;
                        Bandwidth = RF_RX_BANDWIDTH_SS_125KHZ; // BW250
                        MaxTxPower = 14;
                        break;

                    case RF_BAND_IL:
                        BaseFreq = 918500000;
                        Bandwidth = RF_RX_BANDWIDTH_SS_62KHZ; // BW125
                        MaxTxPower = 15;
                        break;

                    case RF_BAND_KR:
                        BaseFreq = 923200000;
                        Bandwidth = RF_RX_BANDWIDTH_SS_62KHZ; // BW125
                        MaxTxPower = 15;
                        break;

                    case RF_BAND_EU:
                    case RF_BAND_RU:
                    default:
                        BaseFreq = 868200000;
                        Bandwidth = RF_RX_BANDWIDTH_SS_125KHZ; // BW250
                        MaxTxPower = 14;
                        break;
                }
            }
            break;

            case RF_PROTOCOL_LEGACY:
            case RF_PROTOCOL_OGNTP:
            case RF_PROTOCOL_ADSL_860:
            default:
            {
                switch (Plan)
                {
                    case RF_BAND_US:
                        BaseFreq = 902200000;
                        ChanSepar = 400000;
                        Channels = 65;
                        MaxTxPower = 30;
                        break;

                    case RF_BAND_AU:
                        BaseFreq = 917000000;
                        ChanSepar = 400000;
                        Channels = 24;
                        MaxTxPower = 30;
                        break;

                    case RF_BAND_NZ:
                        // BaseFreq = 869250000; ChanSepar = 200000;
                        // Channels = 1; MaxTxPower = 10;
                        BaseFreq = 869200000;
                        ChanSepar = 200000;
                        Channels = 1;
                        MaxTxPower = 10;
                        break;

                    case RF_BAND_RU:
                        BaseFreq = 868800000;
                        ChanSepar = 200000;
                        Channels = 1;
                        MaxTxPower = 20;
                        break;

                    case RF_BAND_CN:
                        BaseFreq = 470100000;
                        ChanSepar = 200000;
                        Channels = 1; // 18 in the original comment
                        MaxTxPower = 17;
                        break;

                    case RF_BAND_IN:
                        BaseFreq = 866000000;
                        ChanSepar = 200000;
                        Channels = 1;
                        MaxTxPower = 30;
                        break;

                    case RF_BAND_IL:
                        BaseFreq = 916200000;
                        ChanSepar = 200000;
                        Channels = 1;
                        MaxTxPower = 30;
                        break;

                    case RF_BAND_KR:
                        BaseFreq = 920900000;
                        ChanSepar = 200000;
                        Channels = 1;
                        MaxTxPower = 23;
                        break;

                    case RF_BAND_EU:
                    default: // AUTO, UK
                        BaseFreq = 868200000;
                        ChanSepar = 200000;
                        Channels = 2;
                        MaxTxPower = 14;
                        break;
                }
            }
            break;
        }
    }

    void setPlan(int32_t Latitude, int32_t Longitude, uint8_t NewProto)
    {
        setPlan(calcPlan(Latitude, Longitude), NewProto);
    }

    const char* getPlanName(void)
    {
        return getPlanName(Plan);
    }

    static const char* getPlanName(uint8_t Plan)
    {
        static const char* Name[11] =
        {
            "Default",
            "Europe/Africa",
            "USA/Canada",
            "Australia/South America",
            "New Zealand",
            "Russia",
            "China",
            "PilotAware (UK)",
            "India",
            "Israel",
            "South Korea"
        };

        if (Plan >= RF_BAND_COUNT)
            return 0;

        return Name[Plan];
    }

    uint8_t getChannel(uint32_t Time, uint8_t Slot, uint8_t OGN) const
    {
        // If single channel (New Zealand), return channel #0.
        if (Channels <= 1)
            return 0;

        // USA/Canada or Australia/South America.
        if (Plan >= 2)
        {
            // FLARM hopping channel.
            uint8_t Channel = FreqHopHash((Time << 1) + Slot) % Channels;

            // OGN Tracker.
            if (OGN)
            {
                if (Slot)
                {
                    // Use the same channel as FLARM in slot 0.
                    uint8_t Channel2 = FreqHopHash(Time << 1) % Channels;

                    // If equal, use FLARM's channel in slot 1.
                    if (Channel2 == Channel)
                    {
                        Channel++;

                        if (Channel >= Channels)
                            Channel -= 2;
                    }
                    else
                    {
                        Channel = Channel2;
                    }
                }
                else
                {
                    // Choose a higher channel, unless already highest.
                    Channel++;

                    if (Channel >= Channels)
                        Channel -= 2;
                }
            }

            return Channel;
        }

        // Europe/South Africa: return 0 or 1.
        return Slot ^ OGN;
    }

    uint32_t getChanFrequency(int Channel) const
    {
        return BaseFreq + ChanSepar * Channel;
    }

    uint32_t getFrequency(uint32_t Time, uint8_t Slot, uint8_t OGN) const
    {
        uint8_t Channel = getChannel(Time, Slot, OGN);
        return BaseFreq + ChanSepar * Channel;
    }

    static uint8_t calcPlan(int32_t Latitude, int32_t Longitude)
    {
        // Europe and Africa: 868 MHz band.
        if ((Longitude >= (-20 * 600000)) && (Longitude <= (60 * 600000)))
        {
            return RF_BAND_EU;
        }

        // Below 20 degrees latitude.
        if (Latitude < (20 * 600000))
        {
            // New Zealand.
            if ((Longitude > (164 * 600000)) && (Latitude < (-30 * 600000)) && (Latitude > (-48 * 600000)))
            {
                return RF_BAND_NZ;
            }

            // Australia and South America.
            return RF_BAND_AU;
        }

        // USA/Canada.
        return RF_BAND_US;
    }

private:
    static uint32_t FreqHopHash(uint32_t Time)
    {
        Time = (Time << 15) + (~Time);
        Time ^= Time >> 12;
        Time += Time << 2;
        Time ^= Time >> 4;
        Time *= 2057;

        return Time ^ (Time >> 16);
    }
};

#endif // __FREQPLAN_H__
