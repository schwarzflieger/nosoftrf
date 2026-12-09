#include <stdint.h>
#include <stddef.h>
#include "adslcodec.h"
#include "utils.h"

namespace {

// ============================================================
// ADS-L CRC-24
// Polynomial: 0xFFFA0480
// Initial value: 0
// CRC bytes are stored MSB first (big-endian).
// ============================================================
static uint32_t adsl_crc24(const uint8_t* data, uint8_t len)
{
    const uint32_t poly = 0xFFFA0480UL;
    uint32_t crc = 0;

    for (uint8_t i = 0; i < len; ++i)
    {
        crc |= data[i];

        for (uint8_t bit = 0; bit < 8; ++bit)
        {
            if (crc & 0x80000000UL)
                crc ^= poly;

            crc <<= 1;
        }
    }

    // Append three zero padding bytes.
    for (uint8_t i = 0; i < 3; ++i)
    {
        for (uint8_t bit = 0; bit < 8; ++bit)
        {
            if (crc & 0x80000000UL)
                crc ^= poly;

            crc <<= 1;
        }
    }

    return crc >> 8;
}

// ============================================================
// XXTEA decryption
//
// Five 32-bit words, six rounds, zero key.
// This follows the OGN implementation.
// ============================================================
static void adsl_xxtea_decrypt(uint8_t* data)
{
    uint32_t v[5];
    uint32_t key[4] = {0, 0, 0, 0};

    // is data aligned to 4-byte boundary?
    // so, convert five little-endian words.
    for (uint8_t i = 0; i < 5; ++i)
    {
         v[i] = (uint32_t)data[i * 4] |
                ((uint32_t)data[i * 4 + 1] << 8) |
                ((uint32_t)data[i * 4 + 2] << 16) |
                ((uint32_t)data[i * 4 + 3] << 24);
    }

    Utils::xxtea(&v[0], -5, &key[0]);

    // Convert back to little-endian bytes.
    for (uint8_t i = 0; i < 5; ++i)
    {
        data[i * 4]     = (uint8_t)v[i];
        data[i * 4 + 1] = (uint8_t)(v[i] >> 8);
        data[i * 4 + 2] = (uint8_t)(v[i] >> 16);
        data[i * 4 + 3] = (uint8_t)(v[i] >> 24);
    }
}

// ============================================================
// XXTEA encryption
//
// Five 32-bit words, six rounds, zero key.
// This follows the OGN implementation.
// ============================================================
static void adsl_xxtea_encrypt(uint8_t* data)
{
    uint32_t v[5];
    uint32_t key[4] = {0, 0, 0, 0};

    // is data aligned to 4-byte boundary?
    // so, convert five little-endian words.
    for (uint8_t i = 0; i < 5; ++i)
    {
         v[i] = (uint32_t)data[i * 4] |
                ((uint32_t)data[i * 4 + 1] << 8) |
                ((uint32_t)data[i * 4 + 2] << 16) |
                ((uint32_t)data[i * 4 + 3] << 24);
    }

    Utils::xxtea(&v[0], 5, &key[0]);

    // Convert back to little-endian bytes.
    for (uint8_t i = 0; i < 5; ++i)
    {
        data[i * 4]     = (uint8_t)v[i];
        data[i * 4 + 1] = (uint8_t)(v[i] >> 8);
        data[i * 4 + 2] = (uint8_t)(v[i] >> 16);
        data[i * 4 + 3] = (uint8_t)(v[i] >> 24);
    }
}

// ============================================================
// Extract arbitrary-width little-endian bit fields.
//
// Bit offset 0 = least significant bit of byte 0.
// ============================================================
static uint32_t adsl_get_bits(const uint8_t* data, uint16_t bit_offset, uint8_t bit_count)
{
    uint32_t result = 0;

    for (uint8_t i = 0; i < bit_count; ++i)
    {
        const uint16_t bit = bit_offset + i;

        if (data[bit / 8] & (1U << (bit % 8)))
            result |= (1UL << i);
    }

    return result;
}

// -----------------------------------------------------------------------------
// Bit-field writer.
//
// ADS-L bit numbering is LSB-first within the serialized little-endian data.
// -----------------------------------------------------------------------------
static void adsl_set_bits(uint8_t* data, uint16_t bit_offset, uint8_t bit_count, uint32_t value)
{
    for (uint8_t i = 0; i < bit_count; ++i)
    {
        const uint16_t bit = bit_offset + i;
        const uint8_t mask = 1U << (bit & 7);

        if ((value >> i) & 1U)
            data[bit >> 3] |= mask;
        else
            data[bit >> 3] &= ~mask;
    }
}

// ============================================================
// Sign extension for 24-bit signed coordinates.
// ============================================================
static int32_t adsl_sign_extend_24(uint32_t value)
{
    value &= 0xFFFFFFUL;

    if (value & 0x800000UL)
        return (int32_t)value - 0x1000000L;

    return (int32_t)value;
}

// ============================================================
// Exponential encoding.
//
// Unsigned:
//   exponent: 2 bits
//   base:     N bits
//
// value = 2^exponent * (2^N + base) - 2^N
// ============================================================
static uint32_t adsl_decode_unsigned_exp(uint32_t encoded, uint8_t base_bits)
{
    const uint32_t base_mask = (1UL << base_bits) - 1;

    const uint32_t exponent = encoded >> base_bits;
    const uint32_t base = encoded & base_mask;

    return ((1UL << exponent) *
            ((1UL << base_bits) + base))
           - (1UL << base_bits);
}

// ============================================================
// Signed exponential encoding.
//
// sign:     1 bit
// exponent: 2 bits
// base:     N bits
// ============================================================
static int32_t adsl_decode_signed_exp(uint32_t encoded, uint8_t base_bits)
{
    const uint32_t base_mask = (1UL << base_bits) - 1;
    const uint32_t sign = encoded >> (base_bits + 2);
    const uint32_t exponent = (encoded >> base_bits) & 3;
    const uint32_t base = encoded & base_mask;

    const int32_t magnitude =
        (int32_t)(((1UL << exponent) *
                   ((1UL << base_bits) + base))
                  - (1UL << base_bits));

    return sign ? -magnitude : magnitude;
}

// -----------------------------------------------------------------------------
// Unsigned exponential encoding.
//
// N       = number of base bits
// maxBase = largest permitted base value
//
// Result: exponent in the upper two bits, base in the lower N bits.
// -----------------------------------------------------------------------------
static uint16_t adsl_encode_unsigned_exp(uint32_t value, uint8_t n, uint16_t maxBase)
{
    const uint32_t baseRange = 1UL << n;

    for (int8_t e = 3; e >= 0; --e)
    {
        const uint32_t threshold =
            (baseRange << e) - baseRange;

        if (value >= threshold)
        {
            uint32_t base =
                (value - threshold) >> e;

            if (base > maxBase)
                base = maxBase;

            return (uint16_t)((e << n) | base);
        }
    }

    return 0;
}

// -----------------------------------------------------------------------------
// Signed exponential encoding.
//
// 9-bit vertical rate:
//   bit 8     sign
//   bits 6..7 exponent
//   bits 0..5 base
// -----------------------------------------------------------------------------
static uint16_t adsl_encode_signed_vrate(int32_t value)
{
    const bool negative = value < 0;

    uint32_t magnitude =
        negative ? (uint32_t)(-value) : (uint32_t)value;

    // Maximum representable magnitudes:
    // Positive: 952 units = 119 m/s
    // Negative: 944 units = 118 m/s
    if (negative)
    {
        if (magnitude > 944)
            magnitude = 944;
    }
    else
    {
        if (magnitude > 952)
            magnitude = 952;
    }

    const uint16_t maxBase = negative ? 62 : 63;

    const uint16_t encoded =
        adsl_encode_unsigned_exp(magnitude, 6, maxBase);

    return encoded | (negative ? 0x100 : 0);
}

// -----------------------------------------------------------------------------
// Coordinate conversion.
//
// MAVLink: degrees * 1e7
// ADS-L: signed 24-bit integer.
// -----------------------------------------------------------------------------
static int32_t adsl_latitude_to_raw(int32_t latitude_degE7)
{
    const int64_t value = (int64_t)latitude_degE7 * 93206;

    if (value >= 0)
        return (int32_t)((value + 5000000) / 10000000);

    return -(int32_t)((-value + 5000000) / 10000000);
}

static int32_t adsl_longitude_to_raw(int32_t longitude_degE7)
{
    const int64_t value = (int64_t)longitude_degE7 * 46603;

    if (value >= 0)
        return (int32_t)((value + 5000000) / 10000000);

    return -(int32_t)((-value + 5000000) / 10000000);
}

// -----------------------------------------------------------------------------
// Accuracy categories.
//
// The input accuracy values are treated as 95% bounds in millimetres.
// -----------------------------------------------------------------------------
static uint8_t adsl_horizontal_accuracy(const BasicVehicle& v)
{
    uint64_t hfom_mm = v.h_acc;

    // If h_acc is unavailable, derive HFOM from HDOP:
    // HFOM = 2 * HDOP * UERE, with UERE = 6 m.
    if (hfom_mm == 0 || hfom_mm == UINT32_MAX)
    {
        if (v.eph == UINT16_MAX)
            return 0;

        hfom_mm = (uint64_t)v.eph * 12000;
    }

    if (hfom_mm >= 926000) return 0; // >= 0.5 NM
    if (hfom_mm >= 555600) return 1; // >= 0.3 NM
    if (hfom_mm >= 185200) return 2; // >= 0.1 NM
    if (hfom_mm >=  92600) return 3; // >= 0.05 NM
    if (hfom_mm >=  30000) return 4; // >= 30 m
    if (hfom_mm >=  10000) return 5; // >= 10 m
    if (hfom_mm >=   3000) return 6; // >= 3 m

    return 7;
}

static uint8_t adsl_vertical_accuracy(const BasicVehicle& v)
{
    if (v.v_acc == 0 || v.v_acc == UINT32_MAX)
        return 0;

    if (v.v_acc >= 150000) return 0;
    if (v.v_acc >=  45000) return 1;
    if (v.v_acc >=  10000) return 2;

    return 3;
}

static uint8_t adsl_velocity_accuracy(const BasicVehicle& v)
{
    if (v.vel_acc == 0 || v.vel_acc == UINT32_MAX)
        return 0;

    if (v.vel_acc >= 10000) return 0;
    if (v.vel_acc >=  3000) return 1;
    if (v.vel_acc >=  1000) return 2;

    return 3;
}

int64_t reconstruct_adsl_timestamp(uint8_t timestamp, int64_t current_utc_ms)
{
    if (timestamp >= 60)
        return -1;

    const int64_t period = 15000;
    const int64_t timestamp_ms = timestamp * 250;
    const int64_t hour_start = (current_utc_ms / 3600000) * 3600000;

    int64_t candidate = hour_start + timestamp_ms;

    if (candidate - current_utc_ms > period / 2)
        candidate -= period;
    else if (current_utc_ms - candidate > period / 2)
        candidate += period;

    return candidate;
}

static inline uint8_t adslAircraftTypeToMavlink(uint8_t at)
{
    static const uint8_t map[32] =
    {
        0,  //  0: No information
        1,  //  1: Light fixed wing
        2,  //  2: Small to heavy fixed wing
        7,  //  3: Light rotorcraft
        9,  //  4: Glider / sailplane
        10, //  5: Lighter-than-air
        12, //  6: Ultralight / motorized hang-glider
        12, //  7: Paraglider
        11, //  8: Parachutist / skydiver / wingsuit
        7,  //  9: eVTOL / UAM
        7,  // 10: Gyrocopter
        14, // 11: UAS Open
        14, // 12: UAS Specific
        14, // 13: UAS Certified
        14, // 14: Model plane
        7,  // 15: Heavy rotorcraft
        12, // 16: Hang-glider
        12, // 17: Paramotor
        0,  // 18: Reserved
        0,  // 19: Reserved
        0,  // 20: Reserved
        0,  // 21: Reserved
        0,  // 22: Reserved
        0,  // 23: Reserved
        0,  // 24: Reserved
        0,  // 25: Reserved
        0,  // 26: Reserved
        0,  // 27: Reserved
        0,  // 28: Reserved
        0,  // 29: Reserved
        0,  // 30: Reserved
        0   // 31: Reserved
    };

    return map[(at <= 31) ? at : 0];
}

static inline uint8_t mavlinkToAdslAircraftType(uint8_t at)
{
    static const uint8_t map[20] =
    {
        0,  //  0: NO_INFO
        1,  //  1: LIGHT
        2,  //  2: SMALL
        2,  //  3: LARGE
        2,  //  4: HIGH_VORTEX_LARGE
        2,  //  5: HEAVY
        2,  //  6: HIGHLY_MANUV
        3,  //  7: ROTORCRAFT
        0,  //  8: UNASSIGNED
        4,  //  9: GLIDER
        5,  // 10: LIGHTER_AIR
        8,  // 11: PARACHUTE
        6,  // 12: ULTRA_LIGHT
        0,  // 13: UNASSIGNED2
        11, // 14: UAV
        0,  // 15: SPACE
        0,  // 16: UNASSIGNED3
        0,  // 17: EMERGENCY_SURFACE
        0,  // 18: SERVICE_SURFACE
        0   // 19: POINT_OBSTACLE
    };

    return map[(at <= 19) ? at : 0];
}

} // namespace

bool AdslCodec::decode(const RadioPacket& rp, BasicVehicle& out)
{
  // the first byte of the ADS-L packet is the packet length byte
  // and it is equal to 24. This value is included into the sync phrase
  // so that this function only receive the 24 bytes instead of 25
  // in fact there are 48 bytes received due to machester encoding

//Serial.printf("packet length: %d\r\n", rp.len);

    if (rp.len < ((21+3)*2)) // 21 packet length, 3 CRC length, 2 bits per data bit due to manchester
    {
        ++g_radioStatistics.invalidLengthPackets;
        return false;
    }

    // 1. Dewhitening
    uint8_t buf[RADIO_MAX_PACKET_SIZE]; // output buffer for dewhitened payload+crc
    size_t out_len;

    if (!Utils::manchesterDecode(rp.data, rp.len, buf, out_len))
        return false;

    const uint8_t* packet = &buf[0];

    // --------------------------------------------------------
    // Network header
    // --------------------------------------------------------

    const uint8_t header = packet[0];
    const uint8_t protocol_version = header & 0x0F;
    const bool signature_present = (header >> 4) & 1;
    const uint8_t key_index = (header >> 5) & 3;
    const uint8_t error_control = (header >> 7) & 1;

    // Issue 1 = version 0
    // Issue 2 = version 1
    if (protocol_version > 1) {
        ++g_radioStatistics.invalidPacketTypes;
        return false;
    }

    // Issue 1: bit 7 reserved, must be zero.
    // Issue 2: 0 = CRC, 1 = FEC.
    if (error_control != 0) {
        ++g_radioStatistics.invalidPacketTypes;
        return false;
    }

    // Key index 1 and 2 are reserved.
    if (key_index == 1 || key_index == 2) {
        ++g_radioStatistics.invalidPacketTypes;
        return false;
    }

    // Issue 1 supports only key index 0.
    if (protocol_version == 0 && key_index != 0) {
        ++g_radioStatistics.invalidPacketTypes;
        return false;
    }

    // --------------------------------------------------------
    // CRC verification
    //
    // CRC covers:
    //   Network header (1 byte)
    //   Scrambled ADS-L Data (20 bytes)
    //   CRC (3 bytes)
    //
    // The CRC bytes are transmitted MSB first.
    // --------------------------------------------------------
    if (adsl_crc24(packet, 24) != 0) {
        ++g_radioStatistics.invalidCrcPackets;
        return false;
    }

    // --------------------------------------------------------
    // ADS-L Data (20 bytes)
    // --------------------------------------------------------

    uint8_t data[20];

    for (uint8_t i = 0; i < 20; ++i)
        data[i] = packet[i + 1];

    // --------------------------------------------------------
    // Descrambling
    // --------------------------------------------------------

    if (key_index == 0)
    {
        // Five 32-bit words = 20 bytes.
        adsl_xxtea_decrypt(data);
    }
    else if (key_index == 3 && protocol_version == 1)
    {
        // Issue 2: scrambling disabled.
    }
    else
    {
        ++g_radioStatistics.invalidPacketTypes;
        return false;
    }

    // --------------------------------------------------------
    // ADS-L presentation header
    // --------------------------------------------------------

    const uint8_t payload_type = data[0];

    // 0x02 = iConspicuity (Issue 1)
    // 0x02 = Traffic (Issue 2)

    if ((payload_type & 0x7F) != 0x02) {
        ++g_radioStatistics.invalidPacketTypes;
        return false;
    }

    // Sender address: 30 bits.
    // Bit 30: reserved.
    // Bit 31: relay flag.

    const uint32_t address_field = (uint32_t)data[1]         | ((uint32_t)data[2] << 8) |
                                   ((uint32_t)data[3] << 16) | ((uint32_t)data[4] << 24);

    // AMT (address mapping table)
    // 0    Random / privacy address
    // 5    ICAO
    // 6    FLARM
    // 7    OGN
    // 8    FANET
    // 9–63 Manufacturer-specific
    const uint8_t address_type = address_field & 0x3F;
    const uint32_t aircraft_address = (address_field >> 6) & 0xFFFFFFUL;
    const bool relay = (address_field >> 31) & 1;

    out.address = aircraft_address;
    out.address_type = address_type;

    // --------------------------------------------------------
    // Traffic / iConspicuity payload
    //
    // 15 bytes = 120 bits.
    // All bit offsets below are relative to this payload.
    // --------------------------------------------------------

    const uint8_t* p = data + 5;

    // Timestamp: bits 0..5.
    const uint8_t timestamp = adsl_get_bits(p, 0, 6);
    const bool timestamp_valid = timestamp < 60;
    // timestamp field is ignored. Current system time
    // will be used for incoming packets. Alternatively
    // the reconstruct_adsl_timestamp function could be used

    // Flight state: bits 6..7.
    const uint8_t flight_state = adsl_get_bits(p, 6, 2);
//Serial.printf("flight state: %x\r\n", flight_state);

    // Aircraft category: bits 8..12.
    const uint8_t aircraft_category = adsl_get_bits(p, 8, 5);
    out.aircraft_type = adslAircraftTypeToMavlink(aircraft_category);

    // Emergency status: bits 13..15.
    const uint8_t emergency_status = adsl_get_bits(p, 13, 3);
//Serial.printf("emergency status: %x\r\n", emergency_status);

    // --------------------------------------------------------
    // Latitude and longitude
    // --------------------------------------------------------

    const uint32_t latitude_raw = adsl_get_bits(p, 16, 24);
    const uint32_t longitude_raw = adsl_get_bits(p, 40, 24);

    // Issue 1: 0xFFFFFF means invalid position.
    // Issue 2: 0x800000 means invalid position.
    const uint32_t invalid_position = (protocol_version == 0) ? 0xFFFFFFUL : 0x800000UL;
    const bool position_valid = (latitude_raw != invalid_position) && (longitude_raw != invalid_position);
    if (!position_valid)
    {
        out.lat = 0;
        out.lon = 0;
        return false;
    }
    const int32_t latitude = adsl_sign_extend_24(latitude_raw);
    const int32_t longitude = adsl_sign_extend_24(longitude_raw);

    // Coordinate conversion:
    //
    // latitude degrees  = latitude  / 93206
    // longitude degrees = longitude / 46603
    out.lat = static_cast<int32_t>((int64_t)latitude * 1e7 / 93206);
    out.lon = static_cast<int32_t>((int64_t)longitude * 1e7 / 46603);

    // --------------------------------------------------------
    // Ground speed
    // --------------------------------------------------------

    const uint8_t speed_raw = adsl_get_bits(p, 64, 8);
    const bool speed_valid = (protocol_version == 0) || (speed_raw != 0xFF);
    const uint32_t ground_speed_quarter_mps = adsl_decode_unsigned_exp(speed_raw, 6); // Unit: 0.25 m/s.

    if (speed_valid)
    {
        out.vel = static_cast<uint16_t>(ground_speed_quarter_mps * 25); // Convert to cm/s.
    }
    else
    {
        out.vel = UINT16_MAX; // Unknown speed.
    }

    // --------------------------------------------------------
    // Altitude above WGS-84 ellipsoid
    // --------------------------------------------------------

    const uint16_t altitude_raw = adsl_get_bits(p, 72, 14);
    const bool altitude_valid = (protocol_version == 0) || (altitude_raw != 0x3FFF);
    const uint32_t altitude_encoded = adsl_decode_unsigned_exp(altitude_raw, 12);
    const int32_t altitude_m_wgs84 = (int32_t)altitude_encoded - 320; // Unit: metres.

    if (altitude_valid) {
        out.alt = (altitude_m_wgs84 - Utils::lookupGeoidSeparation_e7(out.lat, out.lon)) * 1000; // convert from m to mm
    }
    else {
        out.alt = 0; // Unknown altitude.
    }

    // --------------------------------------------------------
    // Vertical rate
    // --------------------------------------------------------

    const uint16_t vertical_rate_raw = adsl_get_bits(p, 86, 9);
    const bool vertical_rate_valid = (protocol_version == 0) || (vertical_rate_raw != 0x1FF);
    const int32_t vertical_rate_eighth_mps = adsl_decode_signed_exp(vertical_rate_raw, 6); // Unit: 0.125 m/s.
    if (vertical_rate_valid) {
        out.climb = static_cast<int16_t>(vertical_rate_eighth_mps * 125); // Convert to cm/s.
    }
    else {
        out.climb = 0; // Unknown vertical rate.
    }

    // --------------------------------------------------------
    // Ground track
    // --------------------------------------------------------

    const uint16_t ground_track_raw = adsl_get_bits(p, 95, 9);
    const bool ground_track_valid = speed_valid && speed_raw != 0;

    // Degrees = ground_track_raw * 360 / 512
    out.cog = ground_track_valid ? static_cast<uint16_t>(ground_track_raw * 36000 / 512) : UINT16_MAX; // Convert to centidegrees.

    // --------------------------------------------------------
    // Integrity information
    // --------------------------------------------------------

    const uint8_t source_integrity = adsl_get_bits(p, 104, 2);
    const uint8_t design_assurance = adsl_get_bits(p, 106, 2);
    const uint8_t navigation_integrity = adsl_get_bits(p, 108, 4);
    const uint8_t horizontal_accuracy = adsl_get_bits(p, 112, 3);
    const uint8_t vertical_accuracy = adsl_get_bits(p, 115, 2);
    const uint8_t velocity_accuracy = adsl_get_bits(p, 117, 2);
    const uint8_t reserved_bit = adsl_get_bits(p, 119, 1);

#if 0
Serial.printf("src integr: %d\r\n", source_integrity);
Serial.printf("dsng assur: %d\r\n", design_assurance);
Serial.printf("nav integr: %d\r\n", navigation_integrity);
Serial.printf("hor accur : %d\r\n", horizontal_accuracy);
Serial.printf("ver accur : %d\r\n", vertical_accuracy);
Serial.printf("vel accur : %d\r\n", velocity_accuracy);
Serial.printf("resvr bit : %d\r\n", reserved_bit);

Serial.printf("adr: %x\r\n", out.address);
Serial.printf("adr_type: %x\r\n", out.address_type);
Serial.printf("alt: %d\r\n", out.alt);
Serial.printf("lat: %d\r\n", out.lat);
Serial.printf("lon: %d\r\n", out.lon);
Serial.printf("speed: %d\r\n", out.vel);
Serial.printf("head: %d\r\n", out.cog);
Serial.printf("head_raw: %d\r\n", ground_track_raw);
Serial.printf("head_valid: %d\r\n", ground_track_valid);
Serial.printf("airpltype: %d\r\n", out.aircraft_type);
//Serial.printf("track: %d\n", out.track_online);
Serial.printf("climb: %d\r\n", out.climb);
#endif
    out.valid = true;
    out.radioMode = RadioMode::ADSL;
    return true;
}

bool AdslCodec::encode(const BasicVehicle& in, RadioPacket& out)
{

    if (!in.valid || in.fix_type < 2)
        return false;

    if (in.lat < -900000000 || in.lat > 900000000 ||
        in.lon < -1800000000 || in.lon > 1800000000)
        return false;

    uint8_t packet[RADIO_MAX_PACKET_SIZE] = {0u};

    // -------------------------------------------------------------------------
    // Network header
    //
    // Protocol version = 1 (Issue 2)
    // Signature        = 0 (not present)
    // Key index        = 0 (public zero key)
    // Error control    = 0 (CRC-24)
    // -------------------------------------------------------------------------

    packet[0] = 0x01;

    uint8_t* data = &packet[1];

    // -------------------------------------------------------------------------
    // ADS-L presentation header (40 bits)
    // -------------------------------------------------------------------------

    data[0] = 0x02; // Traffic / iConspicuity payload

    const uint8_t amt = 0x7u; // OGN address

    const uint32_t sender_address =
        ((in.address & 0xFFFFFFUL) << 6) | amt;

    adsl_set_bits(data, 8, 30, sender_address);

    adsl_set_bits(data, 38, 1, 0); // Reserved
    adsl_set_bits(data, 39, 1, 0); // Relay flag

    // -------------------------------------------------------------------------
    // Traffic payload (starts at bit 40)
    // -------------------------------------------------------------------------

    const uint16_t base = 40;

    // Timestamp: quarter seconds modulo 60.
    // getCurrentTime_ms() must return UTC epoch milliseconds.
    const uint8_t timestamp = (uint8_t)((Utils::getCurrentTime_ms() % 15000ULL) / 250ULL);
    adsl_set_bits(data, base + 0, 6, timestamp);

    // No flight-state information is available in BasicVehicle.
    adsl_set_bits(data, base + 6, 2, 0); // Undefined

    // Aircraft category.
    adsl_set_bits(data, base + 8, 5, mavlinkToAdslAircraftType(in.aircraft_type));

    // No emergency input available.
    adsl_set_bits(data, base + 13, 3, 0); // Undefined

    // Latitude and longitude.
    const int32_t latitude = adsl_latitude_to_raw(in.lat);
    const int32_t longitude = adsl_longitude_to_raw(in.lon);
    adsl_set_bits(data, base + 16, 24, (uint32_t)latitude & 0xFFFFFF);
    adsl_set_bits(data, base + 40, 24, (uint32_t)longitude & 0xFFFFFF);

    // Ground speed: input cm/s, ADS-L resolution 0.25 m/s.
    uint8_t ground_speed = 0xFF; // Invalid

    if (in.vel != UINT16_MAX)
    {
        uint32_t speed_units = (in.vel + 12U) / 25U;

        if (speed_units > 944)
            speed_units = 944;

        ground_speed = (uint8_t)adsl_encode_unsigned_exp(speed_units, 6, 62);
    }
    adsl_set_bits(data, base + 64, 8, ground_speed);

    // Altitude above WGS-84 ellipsoid.
    // Input is mm; ADS-L resolution is 1 m with an offset of +320 m.
    uint16_t altitude = 0x3FFF; // Invalid

    if (in.fix_type >= 3)
    {
        int32_t altitude_msl = in.alt;
        int32_t alt_ellipsoid = altitude_msl + Utils::lookupGeoidSeparation_e7(in.lat, in.lon) * 1000;
        int32_t altitude_m = 0;

        if (alt_ellipsoid >= 0)
            altitude_m = (alt_ellipsoid + 500) / 1000;
        else
            altitude_m = -((-alt_ellipsoid + 500) / 1000);

        int32_t altitude_value = altitude_m + 320;

        if (altitude_value < 0)
            altitude_value = 0;

        // 0x3FFE is the largest valid encoded altitude.
        // It represents 61104 m.
        if (altitude_value > 61424)
            altitude_value = 61424;

        altitude = adsl_encode_unsigned_exp((uint32_t)altitude_value, 12, 4094);
    }
    adsl_set_bits(data, base + 72, 14, altitude);

    // Vertical rate: input cm/s, ADS-L resolution 0.125 m/s.
    // Positive means climbing.
    const int32_t climb_abs = (in.climb < 0) ? -(int32_t)in.climb : (int32_t)in.climb;
    const int32_t climb_units = (climb_abs * 2 + 12) / 25;
    const int32_t signed_climb = (in.climb < 0) ? -climb_units : climb_units;
    const uint16_t vertical_rate = adsl_encode_signed_vrate(signed_climb);
    adsl_set_bits(data, base + 86, 9, vertical_rate);

    // Ground track: input centidegrees, ADS-L resolution 360/512.
    uint16_t ground_track = 0;

    if ((in.vel != UINT16_MAX) && (in.vel != 0) &&
        (in.cog != UINT16_MAX) && (in.cog < 36000))
    {
        ground_track = ((uint32_t)in.cog * 512 + 18000) / 36000;
        ground_track &= 0x1FF;
    }
    adsl_set_bits(data, base + 95, 9, ground_track);

    // -------------------------------------------------------------------------
    // Quality indicators
    // -------------------------------------------------------------------------

    const uint8_t source_integrity     = 0;
    const uint8_t design_assurance     = 0;
    const uint8_t navigation_integrity = 0;

    const uint8_t horizontal_accuracy = adsl_horizontal_accuracy(in);
    const uint8_t vertical_accuracy   = adsl_vertical_accuracy(in);
    const uint8_t velocity_accuracy   = adsl_velocity_accuracy(in);

    const uint8_t reserved_bit = 0;

    adsl_set_bits(data, base + 104, 2, source_integrity);
    adsl_set_bits(data, base + 106, 2, design_assurance);
    adsl_set_bits(data, base + 108, 4, navigation_integrity);

    adsl_set_bits(data, base + 112, 3, horizontal_accuracy);
    adsl_set_bits(data, base + 115, 2, vertical_accuracy);
    adsl_set_bits(data, base + 117, 2, velocity_accuracy);

    adsl_set_bits(data, base + 119, 1, reserved_bit);

    // -------------------------------------------------------------------------
    // Scramble the 20-byte ADS-L data block.
    // -------------------------------------------------------------------------

    adsl_xxtea_encrypt(data);

    // -------------------------------------------------------------------------
    // CRC over network header + scrambled ADS-L data.
    // CRC is transmitted most-significant byte first.
    // -------------------------------------------------------------------------

    const uint32_t crc = adsl_crc24(packet, 21);

    packet[21] = (uint8_t)(crc >> 16);
    packet[22] = (uint8_t)(crc >> 8);
    packet[23] = (uint8_t)crc;

    return Utils::manchesterEncode(packet, 24, out.data, out.len);
}

const char* AdslCodec::getAddressPrefix() const
{
    return "LA";
}

