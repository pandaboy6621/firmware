#pragma once
#ifdef WICAN_GPS_USB_BRIDGE

#include <Stream.h>
#include <limits.h>

/// A Stream that accepts and discards everything: SerialConsole's port when the native USB carries NMEA instead.
/// Logs remain readable over BLE/WiFi with Security > Debug log API enabled.
class NullConsolePort : public Stream
{
  public:
    void begin(unsigned long) {}
    void setTxTimeoutMs(uint32_t) {}
    explicit operator bool() const { return true; }

    int available() override { return 0; }
    int read() override { return -1; }
    int peek() override { return -1; }
    int availableForWrite() override { return INT_MAX; }
    void flush() override {}
    size_t write(uint8_t) override { return 1; }
    size_t write(const uint8_t *, size_t size) override { return size; }
};

inline NullConsolePort wicanNullConsolePort;

#endif
