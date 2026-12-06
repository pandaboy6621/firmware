#pragma once
#ifdef WICAN_GPS_USB_BRIDGE

#include "GPSStatus.h"
#include "Observer.h"
#include "WicanNmea.h"
#include "concurrency/OSThread.h"

/// Streams $GPRMC + $GPGGA at 1 Hz on the native USB port, so a WiCAN Pro USB host reads this node as a GPS receiver.
class WicanNmeaOutputModule : private concurrency::OSThread
{
  public:
    WicanNmeaOutputModule();

    /// The last fix from the GPS, valid only while it is fresh (younger than FIX_STALE_MS)
    wican_nmea::Fix currentFix() const;
    /// Milliseconds since the last valid fix, or UINT32_MAX if there has been none since boot
    uint32_t lastFixAgeMs() const;
    uint32_t satellites() const { return lastFix.sats; }
    bool gpsPresent() const;
    bool usbHostActive() const;
    uint32_t sentencesSent() const { return sent; }
    uint32_t sentencesDropped() const { return dropped; }

  protected:
    int32_t runOnce() override;

  private:
    static constexpr uint32_t FIX_STALE_MS = 3000;

    int onGpsStatus(const meshtastic::GPSStatus *status);
    void writeSentence(const char *sentence, size_t len);
    void kickLatchedTx();

    CallbackObserver<WicanNmeaOutputModule, const meshtastic::GPSStatus *> gpsObserver =
        CallbackObserver<WicanNmeaOutputModule, const meshtastic::GPSStatus *>(this, &WicanNmeaOutputModule::onGpsStatus);

    wican_nmea::Fix lastFix;
    uint32_t lastFixMs = 0; // 0 = never
    uint32_t latchedSinceMs = 0;
    uint32_t sent = 0;
    uint32_t dropped = 0;
    bool warnedInterval = false;
};

extern WicanNmeaOutputModule *wicanNmeaOutputModule;

#endif
