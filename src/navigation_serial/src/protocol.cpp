#include "navigation_serial/protocol.hpp"

#include <cstring>

namespace navigation_serial
{

uint16_t crc16CcittFalse(const uint8_t * data, size_t size)
{
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < size; ++i) {
    crc ^= static_cast<uint16_t>(data[i]) << 8;
    for (int bit = 0; bit < 8; ++bit) {
      if (crc & 0x8000) {
        crc = static_cast<uint16_t>((crc << 1) ^ 0x1021);
      } else {
        crc = static_cast<uint16_t>(crc << 1);
      }
    }
  }
  return crc;
}

uint16_t readU16LE(const uint8_t * p)
{
  return static_cast<uint16_t>(p[0]) |
         static_cast<uint16_t>(static_cast<uint16_t>(p[1]) << 8);
}

uint32_t readU32LE(const uint8_t * p)
{
  return static_cast<uint32_t>(p[0]) |
         (static_cast<uint32_t>(p[1]) << 8) |
         (static_cast<uint32_t>(p[2]) << 16) |
         (static_cast<uint32_t>(p[3]) << 24);
}

float readFloatLE(const uint8_t * p)
{
  uint32_t bits = readU32LE(p);
  float value = 0.0f;
  std::memcpy(&value, &bits, sizeof(value));
  return value;
}

void appendU16LE(std::vector<uint8_t> & out, uint16_t v)
{
  out.push_back(static_cast<uint8_t>(v & 0xFF));
  out.push_back(static_cast<uint8_t>((v >> 8) & 0xFF));
}

void appendU32LE(std::vector<uint8_t> & out, uint32_t v)
{
  out.push_back(static_cast<uint8_t>(v & 0xFF));
  out.push_back(static_cast<uint8_t>((v >> 8) & 0xFF));
  out.push_back(static_cast<uint8_t>((v >> 16) & 0xFF));
  out.push_back(static_cast<uint8_t>((v >> 24) & 0xFF));
}

void appendFloatLE(std::vector<uint8_t> & out, float v)
{
  uint32_t bits = 0;
  std::memcpy(&bits, &v, sizeof(bits));
  appendU32LE(out, bits);
}

std::vector<uint8_t> buildFrame(
  uint8_t type, uint8_t frame_seq, const std::vector<uint8_t> & payload)
{
  std::vector<uint8_t> frame;
  if (payload.size() > kMaxPayload) {
    return frame;
  }
  frame.reserve(6 + payload.size() + 2);
  frame.push_back(kHeader0);
  frame.push_back(kHeader1);
  frame.push_back(kProtocolVersion);
  frame.push_back(type);
  frame.push_back(frame_seq);
  frame.push_back(static_cast<uint8_t>(payload.size()));
  frame.insert(frame.end(), payload.begin(), payload.end());

  const uint16_t crc = crc16CcittFalse(frame.data() + 2, frame.size() - 2);
  appendU16LE(frame, crc);
  return frame;
}

std::vector<uint8_t> encodeCommand(const Command & cmd)
{
  std::vector<uint8_t> p;
  p.reserve(22);
  appendU32LE(p, cmd.stamp_ms);
  appendFloatLE(p, cmd.vx);
  appendFloatLE(p, cmd.vy);
  appendFloatLE(p, cmd.wz);
  p.push_back(cmd.mode);
  p.push_back(cmd.flags);
  appendU32LE(p, cmd.seq);
  return p;
}

bool decodeCommand(const std::vector<uint8_t> & payload, Command & cmd)
{
  if (payload.size() != 22) {
    return false;
  }
  cmd.stamp_ms = readU32LE(payload.data() + 0);
  cmd.vx = readFloatLE(payload.data() + 4);
  cmd.vy = readFloatLE(payload.data() + 8);
  cmd.wz = readFloatLE(payload.data() + 12);
  cmd.mode = payload[16];
  cmd.flags = payload[17];
  cmd.seq = readU32LE(payload.data() + 18);
  return true;
}

std::vector<uint8_t> encodeStatus(const Status & status)
{
  std::vector<uint8_t> p;
  p.reserve(30);
  appendU32LE(p, status.device_stamp_ms);
  appendU32LE(p, status.seq);
  appendFloatLE(p, status.vx);
  appendFloatLE(p, status.vy);
  appendFloatLE(p, status.wz);
  appendFloatLE(p, status.gimbal_yaw);
  appendFloatLE(p, status.chassis_yaw);
  p.push_back(status.status);
  p.push_back(status.error_code);
  return p;
}

bool decodeStatus(const std::vector<uint8_t> & payload, Status & status)
{
  if (payload.size() != 30) {
    return false;
  }
  status.device_stamp_ms = readU32LE(payload.data() + 0);
  status.seq = readU32LE(payload.data() + 4);
  status.vx = readFloatLE(payload.data() + 8);
  status.vy = readFloatLE(payload.data() + 12);
  status.wz = readFloatLE(payload.data() + 16);
  status.gimbal_yaw = readFloatLE(payload.data() + 20);
  status.chassis_yaw = readFloatLE(payload.data() + 24);
  status.status = payload[28];
  status.error_code = payload[29];
  return true;
}

std::vector<uint8_t> encodeTimeSync(uint32_t device_ms, uint32_t host_ms)
{
  std::vector<uint8_t> p;
  p.reserve(8);
  appendU32LE(p, device_ms);
  appendU32LE(p, host_ms);
  return p;
}

bool decodeTimeSync(
  const std::vector<uint8_t> & payload, uint32_t & device_ms, uint32_t & host_ms)
{
  if (payload.size() != 8) {
    return false;
  }
  device_ms = readU32LE(payload.data() + 0);
  host_ms = readU32LE(payload.data() + 4);
  return true;
}

StreamParser::StreamParser(FrameCallback callback)
: callback_(std::move(callback))
{
}

void StreamParser::reset()
{
  buffer_.clear();
}

void StreamParser::feed(const uint8_t * data, size_t size)
{
  if (data == nullptr || size == 0) {
    return;
  }
  buffer_.insert(buffer_.end(), data, data + size);
  consume();
}

void StreamParser::consume()
{
  while (true) {
    // Resynchronize to the 0xA5 0x5A header.
    size_t header_pos = 0;
    while (header_pos + 1 < buffer_.size()) {
      if (buffer_[header_pos] == kHeader0 && buffer_[header_pos + 1] == kHeader1) {
        break;
      }
      ++header_pos;
    }
    if (header_pos > 0) {
      if (header_pos + 1 >= buffer_.size() && buffer_.back() == kHeader0) {
        // Keep a trailing 0xA5: the next chunk can start with 0x5A.
        buffer_.erase(buffer_.begin(), buffer_.end() - 1);
      } else {
        buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<long>(header_pos));
      }
    }
    if (buffer_.size() < 6) {
      return;
    }
    if (buffer_[0] != kHeader0 || buffer_[1] != kHeader1) {
      buffer_.erase(buffer_.begin());
      continue;
    }
    if (buffer_[2] != kProtocolVersion) {
      ++format_errors_;
      buffer_.erase(buffer_.begin(), buffer_.begin() + 2);
      continue;
    }
    const uint8_t type = buffer_[3];
    const uint8_t frame_seq = buffer_[4];
    const size_t payload_len = buffer_[5];
    if (payload_len > kMaxPayload) {
      ++format_errors_;
      buffer_.erase(buffer_.begin(), buffer_.begin() + 2);
      continue;
    }
    const size_t frame_len = 6 + payload_len + 2;
    if (buffer_.size() < frame_len) {
      return;
    }
    const uint16_t rx_crc = readU16LE(buffer_.data() + 6 + payload_len);
    const uint16_t calc_crc = crc16CcittFalse(buffer_.data() + 2, 4 + payload_len);
    if (rx_crc != calc_crc) {
      ++crc_errors_;
      buffer_.erase(buffer_.begin(), buffer_.begin() + 2);
      continue;
    }

    Frame frame;
    frame.type = type;
    frame.frame_seq = frame_seq;
    frame.payload.assign(
      buffer_.begin() + 6, buffer_.begin() + 6 + static_cast<long>(payload_len));
    buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<long>(frame_len));
    ++valid_frames_;
    if (callback_) {
      callback_(frame);
    }
  }
}

}  // namespace navigation_serial
