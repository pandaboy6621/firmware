#ifdef WICAN_GPS_USB_BRIDGE
#include "WicanNmeaOutputModule.h"

#include "Default.h"
#include "NodeDB.h"
#include "Throttle.h"
#include "UptimeClock.h"
#include "configuration.h"
#include "gps/GPS.h"
#include "gps/RTC.h"
#include "main.h"

#include "HWCDC.h"
#include "esp_log.h"
#include "soc/usb_serial_jtag_struct.h"
#include <time.h>

#if !defined(ARCH_ESP32) || !defined(CONFIG_IDF_TARGET_ESP32S3) || !defined(ARDUINO_USB_MODE) || !ARDUINO_USB_MODE ||            \
    !defined(ARDUINO_USB_CDC_ON_BOOT) || !ARDUINO_USB_CDC_ON_BOOT
#error "WICAN_GPS_USB_BRIDGE needs an ESP32-S3 with the hardware USB-Serial/JTAG as Serial (ARDUINO_USB_MODE=1, CDC_ON_BOOT=1)"
#endif

WicanNmeaOutputModule *wicanNmeaOutputModule;

namespace
{
constexpr uint32_t OUTPUT_INTERVAL_MS = 1000;
constexpr uint32_t TX_LATCH_KICK_MS = 20;
} // namespace

WicanNmeaOutputModule::WicanNmeaOutputModule() : concurrency::OSThread("WicanNmea")
{
    // The native USB port is the NMEA link: SerialConsole runs on a null port in this build, so open it here.
    Serial.setTxBufferSize(512);
    Serial.begin(115200);
    Serial.setTxTimeoutMs(0); // drop rather than block when no host drains the port
    // The prebuilt core mirrors ESP-IDF logs to USB-Serial/JTAG, which would land between sentences.
    esp_log_level_set("*", ESP_LOG_NONE);

    if (gps)
        gpsObserver.observe(&gps->newStatus);
    else
        LOG_WARN("WiCAN NMEA: no GPS detected, will send void sentences only");
    LOG_INFO("WiCAN NMEA bridge on native USB, RMC+GGA every %u ms", (unsigned)OUTPUT_INTERVAL_MS);
}

int WicanNmeaOutputModule::onGpsStatus(const meshtastic::GPSStatus *status)
{
    if (!status->getHasLock() || !gps) {
        lastFix.valid = false;
        lastFix.sats = status->getNumSatellites();
        return 0;
    }

    // publishUpdate() builds the status from gps->p and notifies synchronously, so p is the same solution here
    const meshtastic_Position &p = gps->p;
    wican_nmea::Fix f;
    f.valid = true;
    f.latitudeE7 = status->getLatitude();
    f.longitudeE7 = status->getLongitude();
    f.altitudeM = status->getAltitude();
    f.geoidSepM = p.altitude_geoidal_separation;
    f.hdopX100 = p.HDOP;
    f.sats = status->getNumSatellites();
    f.fixQuality = p.fix_quality;
    f.hasSpeed = true;
    f.speedKmh = p.ground_speed;      // whole km/h: GPS.cpp stores TinyGPSPlus kmph() truncated
    f.hasCourse = p.ground_speed > 0; // course over ground is noise at a standstill
    f.courseE5 = p.ground_track;
    lastFix = f;
    lastFixMs = Time::skipZero(millis());
    return 0;
}

wican_nmea::Fix WicanNmeaOutputModule::currentFix() const
{
    wican_nmea::Fix f = lastFix;
    if (!lastFixMs || !Throttle::isWithinTimespanMs(lastFixMs, FIX_STALE_MS))
        f.valid = false;
    return f;
}

uint32_t WicanNmeaOutputModule::lastFixAgeMs() const
{
    return lastFixMs ? (uint32_t)(millis() - lastFixMs) : UINT32_MAX;
}

bool WicanNmeaOutputModule::gpsPresent() const
{
    return gps && gps->isConnected();
}

bool WicanNmeaOutputModule::usbHostActive() const
{
    return HWCDC::isPlugged();
}

void WicanNmeaOutputModule::kickLatchedTx()
{
    // Same HWCDC TX latch SerialConsole works around: ring full, FIFO free, IN_EMPTY enabled but never raised
    const bool latched = Serial.availableForWrite() == 0 && USB_SERIAL_JTAG.ep1_conf.serial_in_ep_data_free &&
                         USB_SERIAL_JTAG.int_ena.serial_in_empty_int_ena && !USB_SERIAL_JTAG.int_raw.serial_in_empty_int_raw;
    if (!latched) {
        latchedSinceMs = 0;
        return;
    }
    if (!latchedSinceMs) {
        latchedSinceMs = Time::skipZero(millis());
        return;
    }
    if (Throttle::isWithinTimespanMs(latchedSinceMs, TX_LATCH_KICK_MS))
        return;
    latchedSinceMs = 0;
    USB_SERIAL_JTAG.ep1.rdwr_byte = '\n'; // an empty line: NMEA readers skip it
    USB_SERIAL_JTAG.ep1_conf.wr_done = 1;
}

void WicanNmeaOutputModule::writeSentence(const char *sentence, size_t len)
{
    if (!len)
        return;
    kickLatchedTx();
    // Whole sentences only: a torn one would fail its checksum at the host anyway
    if ((size_t)Serial.availableForWrite() < len) {
        dropped++;
        return;
    }
    Serial.write(reinterpret_cast<const uint8_t *>(sentence), len);
    sent++;
}

int32_t WicanNmeaOutputModule::runOnce()
{
    if (!warnedInterval && !config.position.fixed_position &&
        Default::getConfiguredOrDefaultMs(config.position.gps_update_interval) > GPS_UPDATE_ALWAYS_ON_THRESHOLD_MS) {
        warnedInterval = true;
        LOG_WARN("WiCAN NMEA: GPS update interval > %us lets the GPS sleep; fixes will be sparse",
                 (unsigned)(GPS_UPDATE_ALWAYS_ON_THRESHOLD_MS / 1000));
    }

    // Nothing reads host->device bytes in this build; discard them so the RX queue never backs up
    while (Serial.available() > 0)
        Serial.read();

    wican_nmea::UtcTime t;
    if (getRTCQuality() >= RTCQualityDevice) {
        const uint64_t ms = getUtcMillis();
        const time_t secs = (time_t)(ms / 1000);
        struct tm tm;
        if (gmtime_r(&secs, &tm)) {
            t.valid = true;
            t.hour = tm.tm_hour;
            t.minute = tm.tm_min;
            t.second = tm.tm_sec;
            t.centis = (uint8_t)((ms % 1000) / 10);
            t.day = tm.tm_mday;
            t.month = tm.tm_mon + 1;
            t.year = tm.tm_year + 1900;
        }
    }

    const wican_nmea::Fix fix = currentFix();
    char buf[96];
    writeSentence(buf, wican_nmea::formatRmc(buf, sizeof(buf), fix, t));
    writeSentence(buf, wican_nmea::formatGga(buf, sizeof(buf), fix, t));
    return OUTPUT_INTERVAL_MS;
}

#endif
