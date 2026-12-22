#pragma once

#include "SerialIO.h"
#include "HalfDuplex.h"
#include "FIFO.h"
#include "device.h"

#define STS_MAX_BUF_LEN 64
#define STS_NUM_SERVOS  1

class SerialFeetechSTS final : public SerialIO
{
public:
    SerialFeetechSTS(Stream &out, Stream &in, int8_t halfDuplexPin, uint8_t uartNum);
    ~SerialFeetechSTS() override = default;

    uint32_t sendRCFrame(bool frameAvailable, bool frameMissed, uint32_t *channelData) override;
    int getMaxSerialReadSize() override;
    void sendQueuedData(uint32_t maxBytesToSend) override;

private:
#if defined(PLATFORM_ESP32) && !defined(TARGET_NATIVE)
    HalfDuplex halfDuplex;
#endif
    void setTXMode() const;
    void setRXMode() const;

    void processBytes(uint8_t *bytes, uint16_t size) override;
    uint8_t calcChecksum(const uint8_t *buf, uint8_t len);
    void sendTelemetryRequestID1();
    void sendCRSFforce(int16_t forceValue);

    enum BusState : uint8_t
    {
        STS_IDLE,
        STS_SENDING_SYNC_WRITE,
        STS_WAITING_TELEM_REPLY
    };

    FIFO<STS_MAX_BUF_LEN> stsInputBuffer;
    BusState busState = STS_IDLE;

    uint32_t txCompleteDeadlineUs = 0;
    uint32_t telemReplyDeadlineMs = 0;
    uint8_t pollDivider = 0;

    int16_t lastSentForce = 0;
    uint32_t lastForceSentMs = 0;

    bool torqueEnabledSent = false;
};
