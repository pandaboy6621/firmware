#pragma once

#include <stddef.h>
#include <stdint.h>

// Pure NMEA 0183 sentence formatting for the WiCAN USB GPS bridge: no Arduino or mesh dependencies.
namespace wican_nmea
{

struct Fix {
    bool valid = false;
    int32_t latitudeE7 = 0;  // degrees * 1e7, as meshtastic_Position.latitude_i
    int32_t longitudeE7 = 0; // degrees * 1e7, as meshtastic_Position.longitude_i
    int32_t altitudeM = 0;   // metres above MSL
    int32_t geoidSepM = 0;   // metres, geoid above the WGS84 ellipsoid
    uint32_t hdopX100 = 0;   // HDOP * 100, as meshtastic_Position.HDOP
    uint32_t sats = 0;
    uint32_t fixQuality = 1; // GGA quality indicator, 1 when unknown
    bool hasSpeed = false;
    uint32_t speedKmh = 0;
    bool hasCourse = false;
    uint32_t courseE5 = 0; // degrees * 1e5, as meshtastic_Position.ground_track
};

struct UtcTime {
    bool valid = false;
    uint8_t hour = 0, minute = 0, second = 0, centis = 0;
    uint8_t day = 0, month = 0; // month 1-12
    uint16_t year = 0;
};

uint8_t checksum(const char *sentence);

/// "ddmm.mmmmm,N" (or "dddmm.mmmmm,E" when isLongitude); returns chars written, excluding the NUL
size_t formatCoord(char *buf, size_t bufsz, int32_t valueE7, bool isLongitude);

/// One complete "$GPRMC,...*hh\r\n"; a void (status V) sentence when !fix.valid. Returns 0 if bufsz is too small.
size_t formatRmc(char *buf, size_t bufsz, const Fix &fix, const UtcTime &t);

/// One complete "$GPGGA,...*hh\r\n"; quality 0 with empty position when !fix.valid. Returns 0 if bufsz is too small.
size_t formatGga(char *buf, size_t bufsz, const Fix &fix, const UtcTime &t);

} // namespace wican_nmea
