#ifndef NAVIGATION_SERIAL_PROTOCOL_HPP
#define NAVIGATION_SERIAL_PROTOCOL_HPP

#include <cstdint>
#include <functional>
#include <vector>

namespace navigation_serial
{

constexpr uint8_t kHeader0 = 0xA5;
constexpr uint8_t kHeader1 = 0x5A;
constexpr uint8_t kProtocolVersion = 0x01;
constexpr size_t kMaxPayload = 128;
constexpr uint8_t kTypeCommand = 0x01;
constexpr uint8_t kTypeStatus = 0x02;
constexpr uint8_t kTypeTimeSyncRequest = 0x03;
constexpr uint8_t kTypeTimeSyncResponse = 0x04;
constexpr uint8_t kTypeAck = 0x7F;

constexpr uint8_t kModeIdle = 0;
constexpr uint8_t kModeVelocity = 1;

constexpr uint8_t kFlagSpin = 0x01;
constexpr uint8_t kFlagClosedLoop = 0x02;

constexpr uint8_t kStatusOnline = 0x01;
constexpr uint8_t kStatusCommandTimeout = 0x02;
constexpr uint8_t kStatusEstop = 0x04;
constexpr uint8_t kStatusImuValid = 0x08;
constexpr uint8_t kStatusGimbalValid = 0x10;
constexpr uint8_t kStatusVelocityValid = 0x20;

struct Command
{
  uint32_t stamp_ms = 0;
  float vx = 0.0f;
  float vy = 0.0f;
  float wz = 0.0f;
  uint8_t mode = kModeIdle;
  uint8_t flags = 0;
  uint32_t seq = 0;
};

struct Status
{
  uint32_t device_stamp_ms = 0;
  uint32_t seq = 0;
  float vx = 0.0f;
  float vy = 0.0f;
  float wz = 0.0f;
  float gimbal_yaw = 0.0f;
  float chassis_yaw = 0.0f;
  uint8_t status = 0;
  uint8_t error_code = 0;
};

uint16_t crc16CcittFalse(const uint8_t * data, size_t size);
uint16_t readU16LE(const uint8_t * p);
uint32_t readU32LE(const uint8_t * p);
float readFloatLE(const uint8_t * p);
void appendU16LE(std::vector<uint8_t> & out, uint16_t v);
void appendU32LE(std::vector<uint8_t> & out, uint32_t v);
void appendFloatLE(std::vector<uint8_t> & out, float v);

std::vector<uint8_t> buildFrame(
  uint8_t type, uint8_t frame_seq, const std::vector<uint8_t> & payload);

std::vector<uint8_t> encodeCommand(const Command & cmd);
bool decodeCommand(const std::vector<uint8_t> & payload, Command & cmd);

std::vector<uint8_t> encodeStatus(const Status & status);
bool decodeStatus(const std::vector<uint8_t> & payload, Status & status);

std::vector<uint8_t> encodeTimeSync(uint32_t device_ms, uint32_t host_ms);
bool decodeTimeSync(const std::vector<uint8_t> & payload, uint32_t & device_ms, uint32_t & host_ms);

struct Frame
{
  uint8_t type = 0;
  uint8_t frame_seq = 0;
  std::vector<uint8_t> payload;
};

class StreamParser
{
public:
  using FrameCallback = std::function<void(const Frame &)>;

  explicit StreamParser(FrameCallback callback);

  void feed(const uint8_t * data, size_t size);
  void reset();

  uint64_t validFrames() const { return valid_frames_; }
  uint64_t crcErrors() const { return crc_errors_; }
  uint64_t formatErrors() const { return format_errors_; }

private:
  void consume();
  FrameCallback callback_;
  std::vector<uint8_t> buffer_;
  uint64_t valid_frames_ = 0;
  uint64_t crc_errors_ = 0;
  uint64_t format_errors_ = 0;
};

}  // namespace navigation_serial

#endif  // NAVIGATION_SERIAL_PROTOCOL_HPP
