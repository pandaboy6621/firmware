#pragma once
#ifdef WICAN_GPS_USB_BRIDGE

#include "SinglePortModule.h"

/// Answers "status" / "ping" text commands on a private channel with the GPS fix and USB link state.
/// WICAN_CMD_CHANNEL_NAME (build flag) pins it to one channel by name; any channel with a public key is always refused.
class WicanStatusModule : public SinglePortModule
{
  public:
    WicanStatusModule();

  protected:
    bool wantPacket(const meshtastic_MeshPacket *p) override;
    ProcessMessage handleReceived(const meshtastic_MeshPacket &mp) override;

  private:
    static constexpr uint32_t REPLY_COOLDOWN_MS = 10 * 1000;

    bool isCommandChannel(const meshtastic_MeshPacket &mp) const;
    void buildReply(char *out, size_t outsz) const;

    uint32_t lastReplyMs = 0;
};

#endif
