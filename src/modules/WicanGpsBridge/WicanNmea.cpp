#ifdef WICAN_GPS_USB_BRIDGE
#include "WicanNmea.h"

#include <stdio.h>
#include <string.h>

namespace wican_nmea
{

namespace
{
constexpr uint32_t E7 = 10000000UL;

/// Close a "$..." body already in buf (length len) with "*hh\r\n"; 0 if it does not fit.
size_t finish(char *buf, size_t bufsz, int len)
{
    if (len < 0 || (size_t)len >= bufsz)
        return 0;
    const int tail = snprintf(buf + len, bufsz - len, "*%02X\r\n", checksum(buf));
    if (tail < 0 || (size_t)(len + tail) >= bufsz)
        return 0;
    return (size_t)(len + tail);
}

void formatTime(char *out, size_t n, const UtcTime &t)
{
    if (t.valid)
        snprintf(out, n, "%02u%02u%02u.%02u", t.hour, t.minute, t.second, t.centis);
    else
        out[0] = '\0';
}

void formatDate(char *out, size_t n, const UtcTime &t)
{
    if (t.valid)
        snprintf(out, n, "%02u%02u%02u", t.day, t.month, (unsigned)(t.year % 100));
    else
        out[0] = '\0';
}
} // namespace

uint8_t checksum(const char *sentence)
{
    uint8_t chk = 0;
    const char *c = strchr(sentence, '$');
    if (!c)
        return 0;
    for (c++; *c && *c != '*'; c++)
        chk ^= (uint8_t)*c;
    return chk;
}

size_t formatCoord(char *buf, size_t bufsz, int32_t valueE7, bool isLongitude)
{
    const bool negative = valueE7 < 0;
    const uint32_t absE7 = negative ? (uint32_t)0 - (uint32_t)valueE7 : (uint32_t)valueE7;
    uint32_t degrees = absE7 / E7;
    // Fractional degrees (1e-7) -> minutes in 1e-5, rounded: 1e-7 deg * 60 = 1e-7 min, / 100 = 1e-5 min
    uint32_t minutesE5 = ((absE7 % E7) * 60U + 50U) / 100U;
    if (minutesE5 >= 6000000U) {
        minutesE5 -= 6000000U;
        degrees++;
    }
    const char hemi = isLongitude ? (negative ? 'W' : 'E') : (negative ? 'S' : 'N');
    const int len = isLongitude ? snprintf(buf, bufsz, "%03lu%02lu.%05lu,%c", (unsigned long)degrees,
                                           (unsigned long)(minutesE5 / 100000U), (unsigned long)(minutesE5 % 100000U), hemi)
                                : snprintf(buf, bufsz, "%02lu%02lu.%05lu,%c", (unsigned long)degrees,
                                           (unsigned long)(minutesE5 / 100000U), (unsigned long)(minutesE5 % 100000U), hemi);
    return (len < 0 || (size_t)len >= bufsz) ? 0 : (size_t)len;
}

size_t formatRmc(char *buf, size_t bufsz, const Fix &fix, const UtcTime &t)
{
    char timeStr[12], dateStr[8];
    formatTime(timeStr, sizeof(timeStr), t);
    formatDate(dateStr, sizeof(dateStr), t);

    int len;
    if (!fix.valid) {
        len = snprintf(buf, bufsz, "$GPRMC,%s,V,,,,,,,%s,,,N", timeStr, dateStr);
        return finish(buf, bufsz, len);
    }

    char lat[16], lon[17], speed[12] = "", course[12] = "";
    formatCoord(lat, sizeof(lat), fix.latitudeE7, false);
    formatCoord(lon, sizeof(lon), fix.longitudeE7, true);
    if (fix.hasSpeed) {
        const uint32_t knotsX10 = (fix.speedKmh * 10000U + 926U) / 1852U; // 1 kn = 1.852 km/h
        snprintf(speed, sizeof(speed), "%lu.%lu", (unsigned long)(knotsX10 / 10U), (unsigned long)(knotsX10 % 10U));
    }
    if (fix.hasCourse) {
        const uint32_t courseX100 = ((fix.courseE5 + 500U) / 1000U) % 36000U;
        snprintf(course, sizeof(course), "%lu.%02lu", (unsigned long)(courseX100 / 100U), (unsigned long)(courseX100 % 100U));
    }
    len = snprintf(buf, bufsz, "$GPRMC,%s,A,%s,%s,%s,%s,%s,,,A", timeStr, lat, lon, speed, course, dateStr);
    return finish(buf, bufsz, len);
}

size_t formatGga(char *buf, size_t bufsz, const Fix &fix, const UtcTime &t)
{
    char timeStr[12];
    formatTime(timeStr, sizeof(timeStr), t);

    int len;
    if (!fix.valid) {
        len = snprintf(buf, bufsz, "$GPGGA,%s,,,,,0,%02lu,99.99,,,,,,", timeStr, (unsigned long)(fix.sats > 99 ? 99 : fix.sats));
        return finish(buf, bufsz, len);
    }

    char lat[16], lon[17];
    formatCoord(lat, sizeof(lat), fix.latitudeE7, false);
    formatCoord(lon, sizeof(lon), fix.longitudeE7, true);
    const uint32_t quality = (fix.fixQuality >= 1 && fix.fixQuality <= 8) ? fix.fixQuality : 1;
    const uint32_t hdop = fix.hdopX100 > 9999 ? 9999 : fix.hdopX100;
    len = snprintf(buf, bufsz, "$GPGGA,%s,%s,%s,%lu,%02lu,%lu.%02lu,%ld.0,M,%ld.0,M,,", timeStr, lat, lon, (unsigned long)quality,
                   (unsigned long)(fix.sats > 99 ? 99 : fix.sats), (unsigned long)(hdop / 100U), (unsigned long)(hdop % 100U),
                   (long)fix.altitudeM, (long)fix.geoidSepM);
    return finish(buf, bufsz, len);
}

} // namespace wican_nmea
#endif
