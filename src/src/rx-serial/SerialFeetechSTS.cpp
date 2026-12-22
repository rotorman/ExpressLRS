#include "SerialFeetechSTS.h"
#include "CRSFRouter.h"
#if !defined(TARGET_NATIVE)
#include "config.h"
#endif
#include "crsf_protocol.h"
#include "common.h"
#include "helpers.h"

// Feetech STS / Waveshare ST Protocol Constants (1,000,000 bps)
#define STS_HEADER              0xFF
#define STS_BROADCAST_ID        0xFE
#define STS_INST_WRITE          0x03
#define STS_INST_READ           0x02
#define STS_INST_SYNC_WRITE     0x83

#define STS_REG_TORQUE_ENABLE   0x28 // Register 40: Torque Enable (1 byte: 1 = ON)
#define STS_REG_GOAL_POS        0x2A // Register 42: Goal Position (2 bytes, 0..4095)
#define STS_REG_PRESENT_LOAD    0x3C // Register 60: Present Load (2 bytes, bits 0..9 mag, bit 10 sign)
#define STS_REG_PRESENT_CURRENT 0x45 // Register 69: Present Current (2 bytes, bit 15 sign, 6.5mA/unit)
#define STS_TELEM_READ_LEN      11   // Read 0x3C..0x46 (11 bytes) in a single transaction
#define STS_TELEM_REPLY_LEN     17   // [FF, FF, ID(1), LEN(13), ERR, 11 data bytes, CHK]

#define STS_MAX_SERVOS          16

// For full 360-deg travel, use 0..4095 (center 2048).
// The following values are for a typical 90-deg travel (with +547 offset around 1500us).
#define STS_POS_MIN             1536
#define STS_POS_MAX             2560

SerialFeetechSTS::SerialFeetechSTS(Stream &out, Stream &in, const int8_t halfDuplexPin, const uint8_t uartNum)
    : SerialIO(&out, &in)
#if defined(PLATFORM_ESP32) && !defined(TARGET_NATIVE)
    , halfDuplex(halfDuplexPin, uartNum)
#endif
{
#if !defined(PLATFORM_ESP32)
    (void)halfDuplexPin;
    (void)uartNum;
#endif
    setRXMode();
}

int SerialFeetechSTS::getMaxSerialReadSize()
{
    return STS_MAX_BUF_LEN - stsInputBuffer.size();
}

void SerialFeetechSTS::setTXMode() const
{
#if defined(PLATFORM_ESP32)
    halfDuplex.setTX();
#endif
}

void SerialFeetechSTS::setRXMode() const
{
#if defined(PLATFORM_ESP32)
    halfDuplex.setRX();
#endif
}

uint8_t SerialFeetechSTS::calcChecksum(const uint8_t *buf, uint8_t len)
{
    uint8_t sum = 0;
    for (uint8_t i = 0; i < len; i++)
    {
        sum += buf[i];
    }
    return ~sum;
}

uint32_t SerialFeetechSTS::sendRCFrame(bool frameAvailable, bool frameMissed, uint32_t *channelData)
{
    (void)frameMissed;
    if (!frameAvailable || !channelData)
    {
        return DURATION_IMMEDIATELY;
    }

    // Prevent bus collision if Servo ID 1 is still finishing a telemetry reply
    if (busState != STS_IDLE)
    {
        return DURATION_IMMEDIATELY;
    }

    // One-time broadcast Torque Enable (Reg 0x28 = 1) once servo MCU has booted (>150ms)
    if (!torqueEnabledSent && millis() > 150)
    {
        torqueEnabledSent = true;
        uint8_t tqPkt[8] = {
            STS_HEADER,
            STS_HEADER,
            STS_BROADCAST_ID,
            0x04,                  // Length
            STS_INST_WRITE,        // 0x03
            STS_REG_TORQUE_ENABLE, // 0x28
            0x01,                  // Enable = 1
            0x00
        };
        tqPkt[7] = calcChecksum(&tqPkt[2], 5);

        setTXMode();
        _outputPort->write(tqPkt, sizeof(tqPkt));
        txCompleteDeadlineUs = micros() + 110;
        busState = STS_SENDING_SYNC_WRITE;
        return DURATION_IMMEDIATELY;
    }

    const uint8_t servoCount = constrain(config.GetStsServoCount(), 1, STS_MAX_SERVOS);

    if (servoCount == 1)
    {
        // Fast single-servo WRITE_DATA (0x03) to ID 1 -> Goal Position (Reg 0x2A, 2 bytes)
        // Packet: [FF, FF, ID(01), LEN(05), INST(03), REG(2A), PosL, PosH, CHK] = 9 bytes
        uint16_t pos = fmap(constrain(channelData[0], CRSF_CHANNEL_VALUE_1000, CRSF_CHANNEL_VALUE_2000),
                            CRSF_CHANNEL_VALUE_1000, CRSF_CHANNEL_VALUE_2000, STS_POS_MIN, STS_POS_MAX);

        uint8_t pkt[9] = {
            STS_HEADER,
            STS_HEADER,
            0x01,                          // Servo ID 1
            0x05,                          // Length: Instruction + Reg + 2 Data + Checksum
            STS_INST_WRITE,                // 0x03
            STS_REG_GOAL_POS,              // 0x2A
            (uint8_t)(pos & 0xFF),         // Low byte
            (uint8_t)((pos >> 8) & 0xFF),  // High byte
            0x00
        };
        pkt[8] = calcChecksum(&pkt[2], 6);

        setTXMode();
        _outputPort->write(pkt, sizeof(pkt));

        // 9 bytes at 1,000,000 bps takes 90 us; add 30 us margin
        txCompleteDeadlineUs = micros() + 120;
        busState = STS_SENDING_SYNC_WRITE;
    }
    else
    {
        // Multi-servo SYNC_WRITE (0x83) for IDs 1..servoCount -> Goal Position (Reg 0x2A, 2 bytes each)
        // Total size: 7 header/param bytes + (servoCount * 3) servo bytes + 1 checksum
        constexpr uint8_t dataLenPerServo = 2;
        const uint8_t paramLen = 2 + servoCount * (1 + dataLenPerServo);
        uint8_t pkt[8 + STS_MAX_SERVOS * 3];

        pkt[0] = STS_HEADER;
        pkt[1] = STS_HEADER;
        pkt[2] = STS_BROADCAST_ID;
        pkt[3] = paramLen + 2; // Instruction + Params + Checksum
        pkt[4] = STS_INST_SYNC_WRITE;
        pkt[5] = STS_REG_GOAL_POS;
        pkt[6] = dataLenPerServo;

        uint8_t idx = 7;
        for (uint8_t i = 0; i < servoCount; i++)
        {
            uint16_t pos = fmap(constrain(channelData[i], CRSF_CHANNEL_VALUE_1000, CRSF_CHANNEL_VALUE_2000),
                                CRSF_CHANNEL_VALUE_1000, CRSF_CHANNEL_VALUE_2000, STS_POS_MIN, STS_POS_MAX);
            pkt[idx++] = i + 1;              // Servo ID 1..servoCount
            pkt[idx++] = pos & 0xFF;         // Low byte
            pkt[idx++] = (pos >> 8) & 0xFF;  // High byte
        }
        pkt[idx] = calcChecksum(&pkt[2], idx - 2);

        const uint8_t totalBytes = idx + 1;
        setTXMode();
        _outputPort->write(pkt, totalBytes);

        // 10 us per byte at 1,000,000 bps + 80 us margin
        txCompleteDeadlineUs = micros() + (totalBytes * 10U) + 80U;
        busState = STS_SENDING_SYNC_WRITE;
    }

    return DURATION_IMMEDIATELY;
}

void SerialFeetechSTS::sendQueuedData(uint32_t maxBytesToSend)
{
    (void)maxBytesToSend;

    if (busState == STS_SENDING_SYNC_WRITE)
    {
#if defined(PLATFORM_ESP32) && !defined(TARGET_NATIVE)
        if ((int32_t)(micros() - txCompleteDeadlineUs) >= 0 && halfDuplex.isTxIdle())
#else
        if ((int32_t)(micros() - txCompleteDeadlineUs) >= 0)
#endif            
        {
            setRXMode();

            // ExpressLRS_currTlmDenom: 1 = TLM Off, 2 = 1:2, 4 = 1:4, ..., 128 = 1:128
            uint8_t targetDivider = ExpressLRS_currTlmDenom;
            if (targetDivider <= 1)
            {
                pollDivider = 0;
                busState = STS_IDLE;
            }
            else
            {
                // At 1000 Hz (1000 us period), if >5 servos are driven via SYNC_WRITE, round-trip
                // write+read+reply exceeds ~850 us; clamp divider to >= 3 (~333 Hz) to prevent overlap.
                // For 1..5 servos, full 500 Hz (1:2) polling fits cleanly inside 1000 us.
                if (ExpressLRS_currAirRate_Modparams != nullptr &&
                    ExpressLRS_currAirRate_Modparams->interval <= 1000 &&
                    config.GetStsServoCount() > 5 &&
                    targetDivider < 3)
                {
                    targetDivider = 3;
                }

                if (++pollDivider >= targetDivider)
                {
                    pollDivider = 0;
                    sendTelemetryRequestID1();
                }
                else
                {
                    busState = STS_IDLE;
                }
            }
        }
    }
    else if (busState == STS_WAITING_TELEM_REPLY)
    {
        if ((int32_t)(millis() - telemReplyDeadlineMs) >= 0)
        {
            // Timed out waiting for Servo ID 1
            stsInputBuffer.flush();
            busState = STS_IDLE;
        }
    }
}

void SerialFeetechSTS::sendTelemetryRequestID1()
{
    // Read 11 bytes starting at 0x3C (Present Load 0x3C..0x3D through Present Current 0x45..0x46)
    uint8_t req[8] = {
        STS_HEADER,
        STS_HEADER,
        0x01,                 // Servo ID 1
        0x04,                 // Length
        STS_INST_READ,        // 0x02
        STS_REG_PRESENT_LOAD, // 0x3C
        STS_TELEM_READ_LEN,   // 11 bytes
        0x00
    };
    req[7] = calcChecksum(&req[2], 5);

    stsInputBuffer.flush();
    setTXMode();
    _outputPort->write(req, sizeof(req));
#if defined(PLATFORM_ESP32) && !defined(TARGET_NATIVE)
    while (!halfDuplex.isTxIdle()) {}  // Pure hardware register check (~80 us), no Arduino flush() side effects
#endif
    setRXMode();          // Release line immediately before serial bus servo responds!

    telemReplyDeadlineMs = millis() + 2;
    busState = STS_WAITING_TELEM_REPLY;
}

void SerialFeetechSTS::processBytes(uint8_t *bytes, uint16_t size)
{
    stsInputBuffer.pushBytes(bytes, size);

    // Search for valid 17-byte status packet from Servo ID 1 ([FF, FF, ID=1, LEN=13, ...])
    while (stsInputBuffer.size() >= STS_TELEM_REPLY_LEN)
    {
        if (stsInputBuffer.pop() != STS_HEADER)
        {
            continue;
        }
        if (stsInputBuffer.peek() != STS_HEADER)
        {
            continue;
        }
        stsInputBuffer.pop(); // Consume second 0xFF header byte

        uint8_t frame[STS_TELEM_REPLY_LEN];
        frame[0] = STS_HEADER;
        frame[1] = STS_HEADER;
        stsInputBuffer.popBytes(&frame[2], STS_TELEM_REPLY_LEN - 2);

        // Validate ID == 1, Length == 13 (11 data + err + chk), and Checksum
        if (frame[2] == 0x01 &&
            frame[3] == (STS_TELEM_READ_LEN + 2) &&
            calcChecksum(&frame[2], STS_TELEM_REPLY_LEN - 3) == frame[STS_TELEM_REPLY_LEN - 1])
        {
            // Present Load (0x3C..0x3D) is at data offset 0..1 -> frame[5..6]
            uint16_t rawLoad = frame[5] | (frame[6] << 8);
            bool isNegative = (rawLoad & (1U << 10)) != 0; // Bit 10 = direction sign

            // Present Current (0x45..0x46) is at data offset 9..10 -> frame[14..15]
            // Bit 15 is sign bit on STS servos; mask it off to get magnitude in 6.5 mA units
            uint16_t rawCurrent = frame[14] | (frame[15] << 8);
            uint16_t currentMag = rawCurrent & ~(1U << 15);
            int16_t signedTorque = static_cast<int16_t>(currentMag);
            if (isNegative)
            {
                signedTorque = -signedTorque;
            }
            busState = STS_IDLE;

            const uint32_t now = millis();
            // Send immediately if value changed (up to 50 Hz / every 20 ms),
            // or at least every 200 ms (5 Hz) when idle to keep EdgeTX telemetry "*" solid
            if ((signedTorque != lastSentForce && (now - lastForceSentMs) >= 20) ||
                (now - lastForceSentMs) >= 200)
            {
                lastSentForce = signedTorque;
                lastForceSentMs = now;
                sendCRSFforce(signedTorque);
            }            
        }
    }
}

void SerialFeetechSTS::sendCRSFforce(int16_t forceValue)
{
    CRSF_MK_FRAME_T(crsf_sensor_force_t) crsfForce = {0};
    crsfForce.p.force = htobe16(forceValue);
    crsfRouter.SetHeaderAndCrc((crsf_header_t *)&crsfForce, CRSF_FRAMETYPE_FORCE, CRSF_FRAME_SIZE(sizeof(crsf_sensor_force_t)));
    crsfRouter.deliverMessageTo(CRSF_ADDRESS_RADIO_TRANSMITTER, &crsfForce.h);
}
