#include <algorithm>
#include <array>
#include <cstdint>
#include <vector>

#include <unity.h>

#include "CRSFRouter.h"
#include "common.h"
#include "crsf_protocol.h"
#include "rx-serial/SerialFeetechSTS.h"

CRSFRouter crsfRouter;
uint8_t ExpressLRS_currTlmDenom = 2;
expresslrs_mod_settings_s *ExpressLRS_currAirRate_Modparams = nullptr;

struct MockRxConfig
{
    uint8_t stsServoCount = 1;
    uint8_t GetStsServoCount() const { return stsServoCount; }
    void SetStsServoCount(uint8_t count) { stsServoCount = constrain(count, 1, 16); }
} config;

// Receiver serial implementations live in the application source tree, which
// PlatformIO does not link into individual native test programs by default.
using std::min;
#include "../../src/rx-serial/SerialIO.cpp"
#include "../../src/rx-serial/SerialFeetechSTS.cpp"

static_assert(PROTOCOL_FEETECH_STS == 11, "Unexpected Feetech STS protocol value");
static_assert(PROTOCOL_FEETECH_STS < 16, "Feetech STS protocol does not fit persisted 4-bit storage");
#if defined(PLATFORM_ESP32) || defined(TARGET_NATIVE)
static_assert(PROTOCOL_SERIAL1_FEETECH_STS == 13, "Unexpected secondary Feetech STS protocol value");
static_assert(PROTOCOL_SERIAL1_FEETECH_STS < 16, "Secondary Feetech STS protocol does not fit persisted 4-bit storage");
#endif
static_assert(CRSF_FRAMETYPE_FORCE == 0x24, "Unexpected CRSF Force frametype");

namespace
{
class MockStream : public Stream
{
public:
    int available() override { return static_cast<int>(input.size() - readPosition); }
    int read() override { return readPosition < input.size() ? input[readPosition++] : -1; }
    int peek() override { return readPosition < input.size() ? input[readPosition] : -1; }
    void flush() override {}

    size_t write(uint8_t value) override
    {
        output.push_back(value);
        return 1;
    }

    size_t write(const uint8_t *data, size_t length) override
    {
        output.insert(output.end(), data, data + length);
        return length;
    }

    std::vector<uint8_t> input;
    std::vector<uint8_t> output;

private:
    size_t readPosition = 0;
};

class MockConnector : public CRSFConnector
{
public:
    MockConnector()
    {
        addDevice(CRSF_ADDRESS_RADIO_TRANSMITTER);
    }

    void forwardMessage(const crsf_header_t *message) override
    {
        const uint8_t *bytes = reinterpret_cast<const uint8_t *>(message);
        frames.emplace_back(bytes, bytes + message->frame_size + CRSF_FRAME_NOT_COUNTED_BYTES);
    }

    std::vector<std::vector<uint8_t>> frames;
};

using StsTelemetryReply = std::array<uint8_t, 17>;

uint8_t stsChecksum(const uint8_t *data, size_t len)
{
    uint8_t sum = 0;
    for (size_t i = 0; i < len; ++i)
    {
        sum += data[i];
    }
    return static_cast<uint8_t>(~sum);
}

// Builds a valid 17-byte reply from Servo ID 1 for 11 bytes starting at 0x3C:
// [FF, FF, ID(01), LEN(0D), ERR(00), LoadL, LoadH, 7 middle bytes, CurL, CurH, CHK]
StsTelemetryReply makeTelemetryReply(uint16_t rawLoad, uint16_t rawCurrent, uint8_t id = 0x01)
{
    StsTelemetryReply frame = {{
        0xFF, 0xFF,
        id,
        0x0D, // 11 data bytes + error + checksum
        0x00, // Error = 0
        static_cast<uint8_t>(rawLoad & 0xFF),
        static_cast<uint8_t>((rawLoad >> 8) & 0xFF),
        0x10, 0x20, 0x30, 0x40, 0x50, 0x60, 0x70, // Intermediate registers 0x3E..0x44
        static_cast<uint8_t>(rawCurrent & 0xFF),
        static_cast<uint8_t>((rawCurrent >> 8) & 0xFF),
        0x00
    }};
    frame[16] = stsChecksum(&frame[2], 14);
    return frame;
}

struct Fixture
{
    Fixture()
        : serial(output, input, -1, 1)
    {
        crsfRouter.addConnector(&connector);
    }

    ~Fixture()
    {
        crsfRouter.removeConnector(&connector);
    }

    MockStream output;
    MockStream input;
    MockConnector connector;
    SerialFeetechSTS serial;
};
} // namespace

void test_single_servo_write_data_encodes_center_min_max()
{
    ExpressLRS_currTlmDenom = 1; // Disable telemetry polling while testing position encoding
    config.SetStsServoCount(1);
    Fixture fixture;
    uint32_t channels[16] = {0};

    // Consume the one-time startup torque enable packet (>150ms)
    nativeClockMs() += 200;
    channels[0] = CRSF_CHANNEL_VALUE_MID;
    fixture.serial.sendRCFrame(true, false, channels);
    usleep(1000);
    fixture.serial.sendQueuedData(64);
    fixture.output.output.clear();

    // 1. Center stick (992) -> 2048 (0x0800) via 9-byte WRITE_DATA (0x03)
    channels[0] = CRSF_CHANNEL_VALUE_MID;
    fixture.serial.sendRCFrame(true, false, channels);
    TEST_ASSERT_EQUAL_UINT32(9, fixture.output.output.size());
    TEST_ASSERT_EQUAL_HEX8(0xFF, fixture.output.output[0]);
    TEST_ASSERT_EQUAL_HEX8(0xFF, fixture.output.output[1]);
    TEST_ASSERT_EQUAL_HEX8(0x01, fixture.output.output[2]); // ID 1
    TEST_ASSERT_EQUAL_HEX8(0x05, fixture.output.output[3]); // Length
    TEST_ASSERT_EQUAL_HEX8(0x03, fixture.output.output[4]); // INST_WRITE
    TEST_ASSERT_EQUAL_HEX8(0x2A, fixture.output.output[5]); // REG_GOAL_POS
    uint16_t decodedCenter = fixture.output.output[6] | (fixture.output.output[7] << 8);
    TEST_ASSERT_UINT16_WITHIN(1, 2048, decodedCenter);
    TEST_ASSERT_EQUAL_HEX8(stsChecksum(&fixture.output.output[2], 6), fixture.output.output[8]);

    usleep(1000);
    fixture.serial.sendQueuedData(64);
    fixture.output.output.clear();

    // 2. Min stick (172) -> STS_POS_MIN (1536 = 0x0600)
    channels[0] = CRSF_CHANNEL_VALUE_1000;
    fixture.serial.sendRCFrame(true, false, channels);
    TEST_ASSERT_EQUAL_UINT32(9, fixture.output.output.size());
    uint16_t decodedMin = fixture.output.output[6] | (fixture.output.output[7] << 8);
    TEST_ASSERT_EQUAL_UINT16(STS_POS_MIN, decodedMin);
    TEST_ASSERT_EQUAL_HEX8(stsChecksum(&fixture.output.output[2], 6), fixture.output.output[8]);

    usleep(1000);
    fixture.serial.sendQueuedData(64);
    fixture.output.output.clear();

    // 3. Max stick (1811) -> STS_POS_MAX (2560 = 0x0A00)
    channels[0] = CRSF_CHANNEL_VALUE_2000;
    fixture.serial.sendRCFrame(true, false, channels);
    TEST_ASSERT_EQUAL_UINT32(9, fixture.output.output.size());
    uint16_t decodedMax = fixture.output.output[6] | (fixture.output.output[7] << 8);
    TEST_ASSERT_EQUAL_UINT16(STS_POS_MAX, decodedMax);
    TEST_ASSERT_EQUAL_HEX8(stsChecksum(&fixture.output.output[2], 6), fixture.output.output[8]);
}

void test_sixteen_servos_sync_write_encodes_all_channels()
{
    config.SetStsServoCount(16);
    Fixture fixture;
    uint32_t channels[16];
    for (uint8_t i = 0; i < 16; ++i)
    {
        channels[i] = (i == 0) ? CRSF_CHANNEL_VALUE_1000
                    : (i == 15) ? CRSF_CHANNEL_VALUE_2000
                                : CRSF_CHANNEL_VALUE_MID;
    }

    // Consume startup torque packet
    nativeClockMs() += 200;
    fixture.serial.sendRCFrame(true, false, channels);
    usleep(1000); // 1000 us > max txCompleteDeadlineUs (~640 us)
    fixture.serial.sendQueuedData(64);
    fixture.output.output.clear();

    // Send 16-servo SYNC_WRITE packet -> 7 header + 16*3 data + 1 checksum = 56 bytes
    fixture.serial.sendRCFrame(true, false, channels);
    TEST_ASSERT_EQUAL_UINT32(56, fixture.output.output.size());
    TEST_ASSERT_EQUAL_HEX8(0xFF, fixture.output.output[0]);
    TEST_ASSERT_EQUAL_HEX8(0xFF, fixture.output.output[1]);
    TEST_ASSERT_EQUAL_HEX8(0xFE, fixture.output.output[2]); // Broadcast ID
    TEST_ASSERT_EQUAL_HEX8(52,   fixture.output.output[3]); // Length = 2 + 16*3 + 2
    TEST_ASSERT_EQUAL_HEX8(0x83, fixture.output.output[4]); // INST_SYNC_WRITE
    TEST_ASSERT_EQUAL_HEX8(0x2A, fixture.output.output[5]); // REG_GOAL_POS
    TEST_ASSERT_EQUAL_HEX8(0x02, fixture.output.output[6]); // 2 bytes per servo

    // Servo ID 1 (min -> STS_POS_MIN = 1536)
    TEST_ASSERT_EQUAL_HEX8(1, fixture.output.output[7]);
    TEST_ASSERT_EQUAL_UINT16(STS_POS_MIN, fixture.output.output[8] | (fixture.output.output[9] << 8));

    // Servo ID 16 (max -> STS_POS_MAX = 2560)
    const size_t lastOffset = 7 + 15 * 3;
    TEST_ASSERT_EQUAL_HEX8(16, fixture.output.output[lastOffset]);
    TEST_ASSERT_EQUAL_UINT16(STS_POS_MAX, fixture.output.output[lastOffset + 1] | (fixture.output.output[lastOffset + 2] << 8));

    // Checksum at byte 55
    TEST_ASSERT_EQUAL_HEX8(stsChecksum(&fixture.output.output[2], 53), fixture.output.output[55]);
}

void test_positive_and_negative_torque_telemetry_decoding()
{
    Fixture fixture;
    nativeClockMs() = 25; // Allow immediate send on value change (>= 20 ms)

    // Positive direction: Load bit 10 = 0 (mag 250), Current = 120 units (780 mA)
    const StsTelemetryReply posReply = makeTelemetryReply(250, 120);
    fixture.input.input.assign(posReply.begin(), posReply.end());
    fixture.serial.processSerialInput();

    TEST_ASSERT_EQUAL_UINT32(1, fixture.connector.frames.size());
    TEST_ASSERT_EQUAL_HEX8(CRSF_FRAMETYPE_FORCE, fixture.connector.frames[0][2]);
    int16_t decodedPosForce = static_cast<int16_t>((fixture.connector.frames[0][3] << 8) | fixture.connector.frames[0][4]);
    TEST_ASSERT_EQUAL_INT16(120, decodedPosForce);

    // Advance >= 20 ms so the next changed value is forwarded immediately
    nativeClockMs() += 20;

    // Negative direction: Load bit 10 = 1 (0x0400 | 300), Current with bit 15 sign set (0x8000 | 185)
    const StsTelemetryReply negReply = makeTelemetryReply(0x0400 | 300, 0x8000 | 185);
    fixture.input.input.insert(fixture.input.input.end(), negReply.begin(), negReply.end());
    fixture.serial.processSerialInput();

    TEST_ASSERT_EQUAL_UINT32(2, fixture.connector.frames.size());
    TEST_ASSERT_EQUAL_HEX8(CRSF_FRAMETYPE_FORCE, fixture.connector.frames[1][2]);
    int16_t decodedNegForce = static_cast<int16_t>((fixture.connector.frames[1][3] << 8) | fixture.connector.frames[1][4]);
    TEST_ASSERT_EQUAL_INT16(-185, decodedNegForce);
}

void test_corrupt_checksum_and_noise_are_rejected()
{
    Fixture fixture;
    nativeClockMs() = 25;

    const uint8_t noise[] = {0x00, 0xFF, 0x12, 0xAA};
    StsTelemetryReply badReply = makeTelemetryReply(100, 50);
    badReply[16] ^= 0x55; // Corrupt checksum

    fixture.input.input.assign(noise, noise + sizeof(noise));
    fixture.input.input.insert(fixture.input.input.end(), badReply.begin(), badReply.end());
    fixture.serial.processSerialInput();

    TEST_ASSERT_TRUE(fixture.connector.frames.empty());

    // Valid frame after noise resynchronizes cleanly
    const StsTelemetryReply goodReply = makeTelemetryReply(100, 77);
    fixture.input.input.insert(fixture.input.input.end(), goodReply.begin(), goodReply.end());
    fixture.serial.processSerialInput();

    TEST_ASSERT_EQUAL_UINT32(1, fixture.connector.frames.size());
    int16_t decodedForce = static_cast<int16_t>((fixture.connector.frames[0][3] << 8) | fixture.connector.frames[0][4]);
    TEST_ASSERT_EQUAL_INT16(77, decodedForce);
}

void test_telemetry_rate_limiting_and_heartbeat()
{
    Fixture fixture;
    nativeClockMs() = 20;

    // 1. Initial changed value at 20 ms -> forwarded immediately
    const StsTelemetryReply replyA = makeTelemetryReply(100, 42);
    fixture.input.input.assign(replyA.begin(), replyA.end());
    fixture.serial.processSerialInput();
    TEST_ASSERT_EQUAL_UINT32(1, fixture.connector.frames.size());

    // 2. Changed value only 10 ms later (< 20 ms throttle) -> suppressed
    nativeClockMs() += 10;
    const StsTelemetryReply replyB = makeTelemetryReply(100, 99);
    fixture.input.input.insert(fixture.input.input.end(), replyB.begin(), replyB.end());
    fixture.serial.processSerialInput();
    TEST_ASSERT_EQUAL_UINT32(1, fixture.connector.frames.size());

    // 3. Changed value after another 10 ms (20 ms since last send) -> forwarded
    nativeClockMs() += 10;
    fixture.input.input.insert(fixture.input.input.end(), replyB.begin(), replyB.end());
    fixture.serial.processSerialInput();
    TEST_ASSERT_EQUAL_UINT32(2, fixture.connector.frames.size());
    int16_t decodedForce = static_cast<int16_t>((fixture.connector.frames[1][3] << 8) | fixture.connector.frames[1][4]);
    TEST_ASSERT_EQUAL_INT16(99, decodedForce);

    // 4. Unchanged value at +50 ms (< 200 ms heartbeat) -> suppressed
    nativeClockMs() += 50;
    fixture.input.input.insert(fixture.input.input.end(), replyB.begin(), replyB.end());
    fixture.serial.processSerialInput();
    TEST_ASSERT_EQUAL_UINT32(2, fixture.connector.frames.size());

    // 5. Unchanged value at +150 ms (200 ms since last send) -> heartbeat forwarded
    nativeClockMs() += 150;
    fixture.input.input.insert(fixture.input.input.end(), replyB.begin(), replyB.end());
    fixture.serial.processSerialInput();
    TEST_ASSERT_EQUAL_UINT32(3, fixture.connector.frames.size());
}

void test_polling_cadence_adapts_to_telemetry_ratio_and_servo_count()
{
    ExpressLRS_currTlmDenom = 1; // Keep pollDivider at 0 during startup torque packet
    config.SetStsServoCount(1);
    Fixture fixture;
    uint32_t channels[16] = {CRSF_CHANNEL_VALUE_MID};

    // Consume startup torque packet
    nativeClockMs() += 200;
    fixture.serial.sendRCFrame(true, false, channels);
    usleep(1000);
    fixture.serial.sendQueuedData(64);
    fixture.output.output.clear();

    // 1:2 telemetry ratio with 1 servo -> Frame 1: 9B, Frame 2: 9B + 8B READ = 17B
    ExpressLRS_currTlmDenom = 2;
    fixture.serial.sendRCFrame(true, false, channels);
    usleep(1000);
    fixture.serial.sendQueuedData(64);
    TEST_ASSERT_EQUAL_UINT32(9, fixture.output.output.size());
    fixture.output.output.clear();

    fixture.serial.sendRCFrame(true, false, channels);
    usleep(1000);
    fixture.serial.sendQueuedData(64);
    TEST_ASSERT_EQUAL_UINT32(17, fixture.output.output.size());
    TEST_ASSERT_EQUAL_HEX8(0x02, fixture.output.output[13]); // STS_INST_READ
    fixture.output.output.clear();

    // Expire the 2 ms reply timeout so bus returns to STS_IDLE
    nativeClockMs() += 3;
    fixture.serial.sendQueuedData(64);

    // Switch dynamically to 16 servos -> Frame 1: 56B, Frame 2: 56B + 8B READ = 64B
    config.SetStsServoCount(16);
    fixture.serial.sendRCFrame(true, false, channels);
    usleep(1000);
    fixture.serial.sendQueuedData(64);
    TEST_ASSERT_EQUAL_UINT32(56, fixture.output.output.size());
    fixture.output.output.clear();

    fixture.serial.sendRCFrame(true, false, channels);
    usleep(1000);
    fixture.serial.sendQueuedData(64);
    TEST_ASSERT_EQUAL_UINT32(64, fixture.output.output.size());
    TEST_ASSERT_EQUAL_HEX8(0x02, fixture.output.output[60]); // STS_INST_READ
}

void setUp()
{
    config.SetStsServoCount(1);
    ExpressLRS_currTlmDenom = 2;
    ExpressLRS_currAirRate_Modparams = nullptr;
    nativeClockMs() = 0;
}

void tearDown()
{
}

int main(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    UNITY_BEGIN();
    RUN_TEST(test_single_servo_write_data_encodes_center_min_max);
    RUN_TEST(test_sixteen_servos_sync_write_encodes_all_channels);
    RUN_TEST(test_positive_and_negative_torque_telemetry_decoding);
    RUN_TEST(test_corrupt_checksum_and_noise_are_rejected);
    RUN_TEST(test_telemetry_rate_limiting_and_heartbeat);
    RUN_TEST(test_polling_cadence_adapts_to_telemetry_ratio_and_servo_count);
    return UNITY_END();
}
