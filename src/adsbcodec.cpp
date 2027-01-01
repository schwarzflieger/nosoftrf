#include <stdint.h>
#include <stddef.h>
#include <protocols/ADSB/ADSB.h>
#include "adsbcodec.h"
#include "utils.h"

namespace {

struct ADSBAirborneVelocity
{
    uint8_t subtype;
    uint8_t nacv;

    // Subtypes 1 and 2: ground velocity
    bool hasEastWestVelocity;
    bool hasNorthSouthVelocity;
    float eastWestKnots;       // East positive, West negative
    float northSouthKnots;     // North positive, South negative

    bool hasGroundSpeed;
    float groundSpeedKnots;
    float groundTrackDegrees;  // 0 = North, clockwise

    // Subtypes 3 and 4: airspeed and magnetic heading
    bool hasHeading;
    float magneticHeadingDegrees;

    bool hasAirspeed;
    float airspeedKnots;
    bool trueAirspeed;         // false = IAS, true = TAS

    // Vertical rate
    bool hasVerticalRate;
    int16_t verticalRateFpm;   // Positive = climb, negative = descent
    bool verticalRateBarometric;

    // GNSS altitude minus barometric altitude
    bool hasAltitudeDifference;
    int16_t gnssBaroDifferenceFt;
};

bool parseAirborneVelocity( ADSBFrame& frame, ADSBAirborneVelocity& out)
{
    if (frame.messageType != ADSBMessageType::AIRBORNE_VEL) {
        return false;
    }

    out = ADSBAirborneVelocity{};

    // Reconstruct the 56-bit ME field.
    uint64_t me = 0;

    for (uint8_t i = 0; i < 7; ++i) {
        me = (me << 8) | frame.message[i];
    }

    // Type Code 19, subtype 1-4.
    out.subtype = (me >> 48) & 0x07;

    if (out.subtype < 1 || out.subtype > 4) {
        return false;
    }

    // Navigation Accuracy Category for Velocity.
    out.nacv = (me >> 43) & 0x07;

    const float speedScale =
        (out.subtype == 2 || out.subtype == 4) ? 4.0f : 1.0f;

    // --------------------------------------------------
    // Subtypes 1 and 2: Ground speed
    // --------------------------------------------------
    if (out.subtype == 1 || out.subtype == 2)
    {
        uint8_t ewSign = (me >> 42) & 0x01;
        uint16_t ewRaw = (me >> 32) & 0x03FF;

        uint8_t nsSign = (me >> 31) & 0x01;
        uint16_t nsRaw = (me >> 21) & 0x03FF;

        if (ewRaw != 0) {
            out.hasEastWestVelocity = true;

            float velocity = (ewRaw - 1) * speedScale;
            out.eastWestKnots = ewSign ? -velocity : velocity;
        }

        if (nsRaw != 0) {
            out.hasNorthSouthVelocity = true;

            float velocity = (nsRaw - 1) * speedScale;
            out.northSouthKnots = nsSign ? -velocity : velocity;
        }

        // Calculate ground speed and track only when both
        // velocity components are available.
        if (out.hasEastWestVelocity &&
            out.hasNorthSouthVelocity)
        {
            float ew = out.eastWestKnots;
            float ns = out.northSouthKnots;

            out.groundSpeedKnots = sqrtf(ew * ew + ns * ns);

            float track = atan2f(ew, ns) * 57.2957795f;

            if (track < 0.0f) {
                track += 360.0f;
            }

            out.groundTrackDegrees = track;
            out.hasGroundSpeed = true;
        }
    }
    else
    {
        // --------------------------------------------------
        // Subtypes 3 and 4: Airspeed and magnetic heading
        // --------------------------------------------------
        uint8_t headingAvailable = (me >> 42) & 0x01;
        uint16_t headingRaw = (me >> 32) & 0x03FF;

        uint8_t airspeedType = (me >> 31) & 0x01;
        uint16_t airspeedRaw = (me >> 21) & 0x03FF;

        if (headingAvailable) {
            out.hasHeading = true;
            out.magneticHeadingDegrees =
                headingRaw * (360.0f / 1024.0f);
        }

        if (airspeedRaw != 0) {
            out.hasAirspeed = true;
            out.airspeedKnots = (airspeedRaw - 1) * speedScale;
            out.trueAirspeed = airspeedType;
        }
    }

    // --------------------------------------------------
    // Vertical rate (all subtypes)
    // --------------------------------------------------
    uint8_t verticalRateSource = (me >> 20) & 0x01;
    uint8_t verticalRateSign = (me >> 19) & 0x01;
    uint16_t verticalRateRaw = (me >> 10) & 0x01FF;

    out.verticalRateBarometric = verticalRateSource;

    if (verticalRateRaw != 0) {
        int16_t rate = (verticalRateRaw - 1) * 64;

        out.verticalRateFpm =
            verticalRateSign ? -rate : rate;

        out.hasVerticalRate = true;
    }

    // --------------------------------------------------
    // GNSS - barometric altitude difference
    // --------------------------------------------------
    uint8_t altitudeDifferenceSign = (me >> 7) & 0x01;
    uint8_t altitudeDifferenceRaw = me & 0x7F;

    // Zero and all-ones are reserved for unavailable.
    if (altitudeDifferenceRaw != 0 &&
        altitudeDifferenceRaw != 0x7F)
    {
        int16_t difference =
            (altitudeDifferenceRaw - 1) * 25;

        // Sign 0: GNSS above barometric.
        // Sign 1: GNSS below barometric.
        out.gnssBaroDifferenceFt =
            altitudeDifferenceSign ? -difference : difference;

        out.hasAltitudeDifference = true;
    }

    return true;
}

} // namespace

namespace {

static inline uint8_t adsbAircraftTypeToMavlink(ADSBAircraftCategory category)
{
    switch (category)
    {
        case ADSBAircraftCategory::NONE:                  return 0;  // ADSB_EMITTER_TYPE_NO_INFO
        case ADSBAircraftCategory::SURFACE_EMERGENCY:     return 17; // ADSB_EMITTER_TYPE_EMERGENCY_SURFACE
        case ADSBAircraftCategory::SURFACE_SERVICE:       return 18; // ADSB_EMITTER_TYPE_SERVICE_SURFACE
        case ADSBAircraftCategory::GROUND_OBSTRUCTION:    return 19; // ADSB_EMITTER_TYPE_POINT_OBSTACLE
        case ADSBAircraftCategory::GLIDER:                return 9;  // ADSB_EMITTER_TYPE_GLIDER
        case ADSBAircraftCategory::LIGHTER_THAN_AIR:      return 10; // ADSB_EMITTER_TYPE_LIGHTER_AIR
        case ADSBAircraftCategory::PARACHUTIST:           return 11; // ADSB_EMITTER_TYPE_PARACHUTE
        case ADSBAircraftCategory::ULTRALIGHT_PARAGLIDER: return 12; // ADSB_EMITTER_TYPE_ULTRA_LIGHT
        case ADSBAircraftCategory::UAV:                   return 14; // ADSB_EMITTER_TYPE_UAV
        case ADSBAircraftCategory::SPACE_VEHICLE:         return 15; // ADSB_EMITTER_TYPE_SPACE
        case ADSBAircraftCategory::LIGHT:                 return 1;  // ADSB_EMITTER_TYPE_LIGHT
        case ADSBAircraftCategory::MEDIUM_1:              return 2;  // ADSB_EMITTER_TYPE_SMALL
        case ADSBAircraftCategory::MEDIUM_2:              return 3;  // ADSB_EMITTER_TYPE_LARGE
        case ADSBAircraftCategory::HIGH_VORTEX:           return 4;  // ADSB_EMITTER_TYPE_HIGH_VORTEX_LARGE
        case ADSBAircraftCategory::HEAVY:                 return 5;  // ADSB_EMITTER_TYPE_HEAVY
        case ADSBAircraftCategory::HIGH_PERFORMANCE:      return 6;  // ADSB_EMITTER_TYPE_HIGHLY_MANUV
        case ADSBAircraftCategory::ROTORCRAFT:            return 7;  // ADSB_EMITTER_TYPE_ROTOCRAFT
        case ADSBAircraftCategory::RESERVED:              return 0;  // ADSB_EMITTER_TYPE_NO_INFO
        default:                                          return 0;  // ADSB_EMITTER_TYPE_NO_INFO
    }
}

} // namespace

namespace
{
    static ADSBClient adsbClient(nullptr);
}

bool AdsbCodec::decode(const RadioPacket& rp, BasicVehicle& out)
{
    if (rp.len < 26) // TODO: magic number 26 be replaced with a constepr
    {
        ++g_radioStatistics.invalidLengthPackets;
        return false;
    }

    if (!g_thisVehicle.valid)
    {   // we need a valid reference position to decode ADS-B positions
        return false;
    }

    // 0. Insert the first 8 bits eaten by the preamble and sync phrase back into the packet
    //    The first 8 bits of the packet (DF + CA fields) we expect to be 0x8D,
    //    but the first 4 bits (0x8) are consumed by the preamble and the next 4 bits (0xD)
    //    are consumed by the sync phrase.
    //    0x8 manchester encoded inverted is 0x95 and 0xD manchester encoded inverted is 0xA6,
    //    so we prepend 0x95 0xA6 to the packet before dewhitening.
    uint8_t in[RADIO_MAX_PACKET_SIZE]; // another buffer becase rp is const
    for (int i = 0; i < 26; ++i) { // TODO: magic number 26 be replaced with a constepr
        in[i+2] = rp.data[i];
    }
    in[0] = 0x95;
    in[1] = 0xA6;

    // 1. Dewhitening
    uint8_t buf[RADIO_MAX_PACKET_SIZE]; // output buffer for dewhitened payload+crc
    size_t out_len;
#if 0
Serial.printf("raw: ");
for (size_t i = 0; i < rp.len; ++i) {
    Serial.printf("%02X ", rp.data[i]);
}
Serial.println();
#endif

    if (!Utils::manchesterDecode(in, rp.len+2, buf, out_len, true))
    {
        return false;
    }

    const uint8_t* packet = &buf[0];

    // 2. Validate frame length
    //    112 bits = 14 bytes (payload + CRC)
    if (out_len != 14) {
        ++g_radioStatistics.invalidLengthPackets;
        return false;
    }

    // 3. Validate CRC
    // To test if crc24 works correctly here's a test message - 8d471dc199106e8c783c188f098a
    if (Utils::ads_crc24(packet, out_len) != 0) {
        ++g_radioStatistics.invalidCrcPackets;
#if 0
Serial.printf("dewhitened: ");
for (size_t i = 0; i < out_len; ++i)
{
    Serial.printf("%02X ", packet[i]);
}
Serial.printf("\r\n");
#endif
        return false;
    }

    // TODO: I'm using RadioLib's ADSBClient to decode the ADSB packets. The library uses floats so 
    //       it might be better to implement the decoding ourselves to avoid using floats. Just ask AI to do the conversion
    ADSBFrame frame;

    int16_t state = adsbClient.decode(packet, &frame);
    if (state != RADIOLIB_ERR_NONE) {
        return false;
    }

    char icao[RADIOLIB_ADSB_HEX_ID_LEN];
    adsbClient.parseHexId(&frame, icao);
 //   Serial.printf("ICAO: %s\r\n", icao);

    const uint32_t icao_address = strtoul(icao, nullptr, 16);

    out.valid = false;

    if (icao_address == 0) {
        return false;
    }
    out.address = icao_address;
    out.aircraft_type = 0;

    adsbClient.setReferencePosition((float)g_thisVehicle.lat/10000000.0, (float)g_thisVehicle.lon/10000000.0);

    switch (frame.messageType)
    {
        case ADSBMessageType::AIRCRAFT_ID:
        {
            char callsign[RADIOLIB_ADSB_CALLSIGN_LEN];
            ADSBAircraftCategory category;

            state = adsbClient.parseCallsign(&frame, callsign, &category);

            if (state == RADIOLIB_ERR_NONE) {
                out.aircraft_type = adsbAircraftTypeToMavlink(category);
                out.valid = true;
                out.lat = INT32_MAX;
                out.lon = INT32_MAX;
                out.alt = INT32_MAX;
//                Serial.printf("Callsign:   '%s'\r\n", callsign);
//                Serial.printf("Category:   %u\r\n", static_cast<unsigned>(category));
            }
            break;
        }

        case ADSBMessageType::AIRBORNE_POS_ALT_BARO:
        case ADSBMessageType::AIRBORNE_POS_ALT_GNSS:
        {
            int altitude;
            float latitude, longitude;
            bool altGnss;

            state = adsbClient.parseAirbornePosition(&frame, &altitude, &latitude, &longitude, &altGnss);
            if (state != RADIOLIB_ERR_NONE) return false;

            const int32_t lat = (int32_t)(latitude * 10000000.0f);
            const int32_t lon = (int32_t)(longitude * 10000000.0f);

            if (altGnss)
            {
                // GNSS geometric altitude: WGS-84 ellipsoid -> MSL.
                out.alt = (altitude - Utils::lookupGeoidSeparation_e7(out.lat, out.lon)) * 1000;
            }
            else
            {
                // Barometric pressure altitude: feet -> mm.
                out.alt = (int32_t)altitude * 3048 / 10;
            }

            out.lat = lat;
            out.lon = lon;
            out.valid = true;
#if 0
                Serial.printf("Altitude:   %d %s\r\n",
                    altitude,
                    altGnss ? "m (GNSS)" : "ft (barometric)");

                Serial.printf("Latitude:   %.6f\r\n", latitude);
                Serial.printf("Longitude:  %.6f\r\n", longitude);
#endif
            break;
        }

        case ADSBMessageType::AIRBORNE_VEL:
        {
#if 0
            // ChatGPT generated code to parse ADS-B airborne velocity messages.
            // At the moment this isn't used and velocity, course and climb are calculated from position updates instead.
            ADSBAirborneVelocity velocity;

            if (parseAirborneVelocity(frame, velocity))
            {
                Serial.printf("Velocity subtype: %u\r\n", velocity.subtype);
                Serial.printf("NACv: %u\r\n", velocity.nacv);

                if (velocity.hasGroundSpeed) {
                    Serial.printf("Ground speed: %.1f knots\r\n",
                                velocity.groundSpeedKnots);
                    Serial.printf("Ground track: %.1f degrees\r\n",
                                velocity.groundTrackDegrees);
                }

                if (velocity.hasHeading) {
                    Serial.printf("Magnetic heading: %.1f degrees\r\n",
                                velocity.magneticHeadingDegrees);
                }

                if (velocity.hasAirspeed) {
                    Serial.printf("Airspeed: %.1f knots (%s)\r\n",
                        velocity.airspeedKnots,
                        velocity.trueAirspeed ? "TAS" : "IAS");
                }

                if (velocity.hasVerticalRate) {
                    Serial.printf("Vertical rate: %d ft/min (%s)\r\n",
                        velocity.verticalRateFpm,
                        velocity.verticalRateBarometric ? "Barometric" : "GNSS");
                }

                if (velocity.hasAltitudeDifference) {
                    Serial.printf("GNSS - Baro altitude: %d ft\r\n",
                                velocity.gnssBaroDifferenceFt);
                }
            }
#endif
            break;
        }

        case ADSBMessageType::SURFACE_POS:
        {
            //Serial.println("Surface position (not parsed by RadioLib)");
            break;
        }

        case ADSBMessageType::AIRCRAFT_STATUS:
        {
            //Serial.println("Aircraft status message");
            break;
        }

        case ADSBMessageType::TARGET_STATE:
        {
            //Serial.println("Target state message");
            break;
        }

        case ADSBMessageType::AIRCRAFT_OPS_STATUS:
        {
            //Serial.println("Aircraft operational status message");
            break;
        }

        default:
            //Serial.println("Reserved message type");
            break;
    }

#if 0
Serial.printf("adr: %x\r\n", out.address);
Serial.printf("alt: %d\r\n", out.alt);
Serial.printf("lat: %d\r\n", out.lat);
Serial.printf("lon: %d\r\n", out.lon);
Serial.printf("speed: %d\r\n", out.vel);
Serial.printf("head: %d\r\n", out.cog);
Serial.printf("airpltype: %d\r\n", out.aircraft_type);
Serial.printf("climb: %d\r\n", out.climb);
#endif
    out.radioMode = RadioMode::ADSB;

    out.climb = INT16_MAX;
    out.vel   = UINT16_MAX;
    out.cog   = UINT16_MAX;

    return out.valid;
}

bool AdsbCodec::encode(const BasicVehicle& in, RadioPacket& out)
{
    return false; // transmit is not allowed for ADS-B, so this function is not implemented
}

const char* AdsbCodec::getAddressPrefix() const
{
    return "AB";
}

