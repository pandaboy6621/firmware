#ifdef WICAN_GPS_USB_BRIDGE
#include "WicanStatusModule.h"

#include "Channels.h"
#include "MeshService.h"
#include "NodeDB.h"
#include "Throttle.h"
#include "UptimeClock.h"
#include "WicanNmeaOutputModule.h"
#include "configuration.h"
#include "main.h"

#include <ctype.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>

namespace
{
/// "status" or "ping", optionally with a leading '/', any case, surrounded by nothing but whitespace
bool isStatusCommand(const uint8_t *bytes, size_t len)
{
    size_t start = 0, end = len;
    while (start < end && isspace(bytes[start]))
        start++;
    while (end > start && isspace(bytes[end - 1]))
        end--;
    if (start < end && bytes[start] == '/')
        start++;
    const size_t n = end - start;
    const char *word = reinterpret_cast<const char *>(bytes + start);
    return (n == 6 && strncasecmp(word, "status", 6) == 0) || (n == 4 && strncasecmp(word, "ping", 4) == 0);
}

void formatAge(char *out, size_t outsz, uint32_t ageMs)
{
    const uint32_t s = ageMs / 1000;
    if (s < 120)
        snprintf(out, outsz, "%lus", (unsigned long)s);
    else if (s < 2 * 3600)
        snprintf(out, outsz, "%lum", (unsigned long)(s / 60));
    else
        snprintf(out, outsz, "%luh", (unsigned long)(s / 3600));
}
} // namespace

WicanStatusModule::WicanStatusModule() : SinglePortModule("wicanstatus", meshtastic_PortNum_TEXT_MESSAGE_APP)
{
    isPromiscuous = true; // commands arrive as channel broadcasts, not only DMs
}

bool WicanStatusModule::wantPacket(const meshtastic_MeshPacket *p)
{
    return p && p->decoded.portnum == ourPortNum;
}

bool WicanStatusModule::isCommandChannel(const meshtastic_MeshPacket &mp) const
{
    // A PKI DM carries no channel index of its own
    if (mp.pki_encrypted || mp.channel >= channels.getNumChannels())
        return false;
    if (channels.usesPublicKey(mp.channel))
        return false;
#ifdef WICAN_CMD_CHANNEL_NAME
    return strcmp(channels.getName(mp.channel), WICAN_CMD_CHANNEL_NAME) == 0;
#else
    return true;
#endif
}

void WicanStatusModule::buildReply(char *out, size_t outsz) const
{
    const WicanNmeaOutputModule *nmea = wicanNmeaOutputModule;
    if (!nmea) {
        snprintf(out, outsz, "WiCAN GPS: bridge not running");
        return;
    }

    char usb[48];
    snprintf(usb, sizeof(usb), "USB host %s, %lu sent", nmea->usbHostActive() ? "on" : "off",
             (unsigned long)nmea->sentencesSent());

    const wican_nmea::Fix fix = nmea->currentFix();
    if (fix.valid) {
        snprintf(out, outsz, "WiCAN GPS: fix %.5f,%.5f alt %ldm, %lu sats, HDOP %lu.%02lu, %lu km/h | %s", fix.latitudeE7 * 1e-7,
                 fix.longitudeE7 * 1e-7, (long)fix.altitudeM, (unsigned long)fix.sats, (unsigned long)(fix.hdopX100 / 100),
                 (unsigned long)(fix.hdopX100 % 100), (unsigned long)fix.speedKmh, usb);
        return;
    }

    char last[24] = "never";
    const uint32_t age = nmea->lastFixAgeMs();
    if (age != UINT32_MAX) {
        char a[12];
        formatAge(a, sizeof(a), age);
        snprintf(last, sizeof(last), "%s ago", a);
    }
    snprintf(out, outsz, "WiCAN GPS: no fix (GPS %s, %lu sats), last fix %s | %s", nmea->gpsPresent() ? "ok" : "not found",
             (unsigned long)nmea->satellites(), last, usb);
}

ProcessMessage WicanStatusModule::handleReceived(const meshtastic_MeshPacket &mp)
{
    if (!isStatusCommand(mp.decoded.payload.bytes, mp.decoded.payload.size) || !isCommandChannel(mp))
        return ProcessMessage::CONTINUE;

    if (lastReplyMs && Throttle::isWithinTimespanMs(lastReplyMs, REPLY_COOLDOWN_MS)) {
        LOG_DEBUG("WiCAN status: rate limited, ignoring 0x%08x", mp.from);
        return ProcessMessage::CONTINUE;
    }
    lastReplyMs = Time::skipZero(millis());

    meshtastic_MeshPacket *reply = allocDataPacket();
    if (!reply)
        return ProcessMessage::CONTINUE;

    char text[200];
    buildReply(text, sizeof(text));
    static_assert(sizeof(text) <= sizeof(reply->decoded.payload.bytes), "reply must fit one payload");
    const size_t len = strnlen(text, sizeof(text));
    memcpy(reply->decoded.payload.bytes, text, len);
    reply->decoded.payload.size = len;
    // A DM gets a DM back; a channel broadcast is answered on the same channel
    reply->to = (mp.to == nodeDB->getNodeNum()) ? mp.from : NODENUM_BROADCAST;
    reply->channel = mp.channel;
    reply->want_ack = false;
    LOG_INFO("WiCAN status: reply to 0x%08x on ch %d", mp.from, mp.channel);
    service->sendToMesh(reply, RX_SRC_LOCAL, true);
    return ProcessMessage::CONTINUE;
}

#endif
