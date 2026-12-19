#include <fcntl.h>
#include <poll.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "navigation_serial/msg/chassis_status.hpp"
#include "navigation_serial/protocol.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int64.hpp"
#include "std_msgs/msg/u_int8_multi_array.hpp"

namespace navigation_serial
{

namespace
{

struct UsbCdcDevice
{
  std::string dev_path;   // e.g. /dev/ttyACM0
  std::string tty_name;   // e.g. ttyACM0
  std::string usb_port;   // e.g. 3-7 (changes when plugged into another USB port)
  std::string vid;        // lowercase 4-hex, e.g. 0483
  std::string pid;        // lowercase 4-hex, e.g. 5740
  std::string serial;     // USB iSerialNumber, stable across USB ports
  std::string product;
};

std::string trimCopy(const std::string & input)
{
  size_t begin = 0;
  while (begin < input.size() &&
    std::isspace(static_cast<unsigned char>(input[begin])) != 0)
  {
    ++begin;
  }
  size_t end = input.size();
  while (end > begin &&
    std::isspace(static_cast<unsigned char>(input[end - 1])) != 0)
  {
    --end;
  }
  return input.substr(begin, end - begin);
}

std::string toLowerCopy(std::string input)
{
  std::transform(
    input.begin(), input.end(), input.begin(),
    [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return input;
}

std::string normalizeHexId(const std::string & raw)
{
  std::string s = trimCopy(raw);
  if (s.size() > 2 && s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) {
    s.erase(0, 2);
  }
  s = toLowerCopy(s);
  if (s.empty()) {
    return {};
  }
  while (s.size() < 4) {
    s.insert(s.begin(), '0');
  }
  return s;
}

std::string readSysfsText(const std::filesystem::path & path)
{
  std::ifstream stream(path);
  std::string line;
  if (!stream.is_open() || !std::getline(stream, line)) {
    return {};
  }
  return trimCopy(line);
}

// Enumerate /sys/class/tty/ttyACM* and match their USB parent device against
// VID/PID/serial. This works regardless of which physical USB port on the
// miniPC the board is plugged into and regardless of the assigned ttyACM index.
std::vector<UsbCdcDevice> discoverUsbCdcDevices(
  const std::string & want_vid,
  const std::string & want_pid,
  const std::string & want_serial)
{
  std::vector<UsbCdcDevice> devices;
  std::error_code dir_ec;
  std::filesystem::directory_iterator it("/sys/class/tty", dir_ec);
  if (dir_ec) {
    return devices;
  }
  const std::filesystem::directory_iterator end;

  while (it != end) {
    const std::filesystem::directory_entry entry = *it;
    it.increment(dir_ec);
    if (dir_ec) {
      break;
    }

    const std::string tty_name = entry.path().filename().string();
    if (tty_name.rfind("ttyACM", 0) != 0) {
      continue;
    }
    const std::string dev_path = "/dev/" + tty_name;
    std::error_code exists_ec;
    if (!std::filesystem::exists(dev_path, exists_ec)) {
      continue;
    }

    std::error_code link_ec;
    const std::filesystem::path iface_dir =
      std::filesystem::canonical(entry.path() / "device", link_ec);
    if (link_ec) {
      continue;
    }

    // /sys/class/tty/ttyACMx/device points at the USB interface; its parent
    // directory is the USB device with idVendor/idProduct/serial.
    std::filesystem::path usb_dir;
    for (std::filesystem::path p = iface_dir; !p.empty(); p = p.parent_path()) {
      std::error_code attr_ec;
      if (std::filesystem::exists(p / "idVendor", attr_ec)) {
        usb_dir = p;
        break;
      }
      if (p == p.root_path()) {
        break;
      }
    }
    if (usb_dir.empty()) {
      continue;
    }

    UsbCdcDevice device;
    device.dev_path = dev_path;
    device.tty_name = tty_name;
    device.usb_port = usb_dir.filename().string();
    device.vid = normalizeHexId(readSysfsText(usb_dir / "idVendor"));
    device.pid = normalizeHexId(readSysfsText(usb_dir / "idProduct"));
    device.serial = readSysfsText(usb_dir / "serial");
    device.product = readSysfsText(usb_dir / "product");

    if (!want_vid.empty() && device.vid != want_vid) {
      continue;
    }
    if (!want_pid.empty() && device.pid != want_pid) {
      continue;
    }
    if (!want_serial.empty() && device.serial != want_serial) {
      continue;
    }
    devices.push_back(std::move(device));
  }

  std::sort(
    devices.begin(), devices.end(),
    [](const UsbCdcDevice & a, const UsbCdcDevice & b) {
      return a.dev_path < b.dev_path;
    });
  return devices;
}

speed_t baudToSpeed(int baud)
{
  switch (baud) {
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    default: return B115200;
  }
}

}  // namespace

class NavigationSerialNode : public rclcpp::Node
{
public:
  NavigationSerialNode()
  : Node("navigation_serial_node"),
    parser_([this](const Frame & frame) { this->onFrame(frame); })
  {
    port_ = declare_parameter<std::string>("port", "auto");
    baud_ = declare_parameter<int>("baud", 115200);
    cmd_vel_topic_ = declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
    status_topic_ = declare_parameter<std::string>("status_topic", "navigation_serial/status");
    time_offset_topic_ = declare_parameter<std::string>("time_offset_topic", "navigation_serial/time_offset_ms");

    usb_vid_ = normalizeHexId(declare_parameter<std::string>("usb_vid", "0483"));
    usb_pid_ = normalizeHexId(declare_parameter<std::string>("usb_pid", "5740"));
    usb_serial_filter_ = trimCopy(declare_parameter<std::string>("usb_serial", ""));
    const int reconnect_param = declare_parameter<int>("reconnect_interval_ms", 500);
    const int link_timeout_param = declare_parameter<int>("link_timeout_ms", 2000);
    reconnect_interval_ms_ = std::max(50, reconnect_param);
    link_timeout_ms_ = std::max(100, link_timeout_param);
    auto_port_ = port_.empty() || toLowerCopy(port_) == "auto";

    const double publish_rate_hz = declare_parameter<double>("publish_rate_hz", 50.0);
    const double io_rate_hz = declare_parameter<double>("io_rate_hz", 100.0);
    vel_timeout_ms_ = declare_parameter<int>("vel_timeout_ms", 300);
    const int sync_period_ms = declare_parameter<int>("time_sync_period_ms", 1000);
    enable_time_sync_ = declare_parameter<bool>("enable_time_sync", true);
    receive_only_ = declare_parameter<bool>("receive_only", false);
    guard_feedback_ = declare_parameter<bool>("guard_feedback", false);
    max_odom_age_ms_ = declare_parameter<int>("max_odom_age_ms", 0);
    if (receive_only_) {
      enable_time_sync_ = false;
    }
    spin_flag_ = declare_parameter<bool>("spin_flag", false);
    closed_loop_flag_ = declare_parameter<bool>("closed_loop_flag", false);
    max_linear_speed_ = declare_parameter<double>("max_linear_speed", 3.0);
    max_angular_speed_ = declare_parameter<double>("max_angular_speed", 6.0);

    if (publish_rate_hz < 50.0 || publish_rate_hz > 100.0) {
      RCLCPP_WARN(
        get_logger(), "publish_rate_hz=%f outside recommended 50..100 Hz; using as requested",
        publish_rate_hz);
    }
    if (baud_ != 115200) {
      RCLCPP_WARN(
        get_logger(), "protocol specifies 115200 8N1; requested baud=%d", baud_);
    }

    status_pub_ = create_publisher<navigation_serial::msg::ChassisStatus>(status_topic_, 10);
    time_offset_pub_ = create_publisher<std_msgs::msg::Int64>(time_offset_topic_, 10);
    if (!receive_only_) {
      tx_frame_pub_ = create_publisher<std_msgs::msg::UInt8MultiArray>(
        "navigation_serial/tx_frame", rclcpp::SensorDataQoS());
      if (guard_feedback_ && max_odom_age_ms_ > 0) {
        // A busy LIO may still deliver messages frequently while integrating
        // scans acquired much earlier. Check acquisition and arrival times.
        odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
          "odometry", rclcpp::SensorDataQoS().keep_last(1),
          [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
            const auto & stamp = msg->header.stamp;
            const auto & p = msg->pose.pose.position;
            const auto & q = msg->pose.pose.orientation;
            const double norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
            odom_stamp_ns_ = static_cast<int64_t>(stamp.sec) * 1000000000LL + stamp.nanosec;
            odom_received_ = std::chrono::steady_clock::now();
            if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
              !(norm > 0.99 && norm < 1.01)) {
              odom_stamp_ns_ = 0;
            }
            if (!odometryFresh()) {
              if (cmd_received_) {
                logRejected(cmd_, "invalid or stale odometry");
              }
              cmd_received_ = false;
            }
          });
      }
      cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
        cmd_vel_topic_, 1,
        [this](const geometry_msgs::msg::Twist::SharedPtr msg) { this->onCmdVel(msg); });
      command_timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::duration<double>(1.0 / publish_rate_hz)),
        [this]() { this->sendCommand(); });
    } else {
      RCLCPP_INFO(get_logger(), "Receive-only mode: no commands or time sync.");
    }

    last_cmd_time_ = std::chrono::steady_clock::now() - std::chrono::seconds(10);
    last_open_attempt_ = std::chrono::steady_clock::now() - std::chrono::seconds(10);

    io_timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / io_rate_hz)),
      [this]() { this->pollSerial(); });
    if (enable_time_sync_) {
      sync_timer_ = create_wall_timer(
        std::chrono::milliseconds(sync_period_ms),
        [this]() { this->sendTimeSync(); });
    }
    stats_timer_ = create_wall_timer(
      std::chrono::seconds(5), [this]() { this->logStats(); });

    const std::string vid_label = usb_vid_.empty() ? "*" : usb_vid_;
    const std::string pid_label = usb_pid_.empty() ? "*" : usb_pid_;
    RCLCPP_INFO(
      get_logger(),
      "navigation_serial ready: port=%s mode=%s baud=%d cmd=%s status=%s "
      "rate=%.1f Hz vel_timeout=%d ms spin=%d closed_loop=%d "
      "usb=%s:%s serial='%s' reconnect=%d ms link_timeout=%d ms",
      port_.c_str(), auto_port_ ? "auto" : "fixed", baud_,
      receive_only_ ? "disabled" : cmd_vel_topic_.c_str(),
      status_topic_.c_str(), publish_rate_hz, vel_timeout_ms_,
      spin_flag_ ? 1 : 0, closed_loop_flag_ ? 1 : 0,
      vid_label.c_str(), pid_label.c_str(), usb_serial_filter_.c_str(),
      reconnect_interval_ms_, link_timeout_ms_);
  }

  ~NavigationSerialNode() override
  {
    closeSerial("");
  }

private:
  bool configureSerial(int fd, std::string & error)
  {
    termios tty {};
    if (::tcgetattr(fd, &tty) != 0) {
      error = std::strerror(errno);
      return false;
    }
    ::cfmakeraw(&tty);
    tty.c_cflag |= (CLOCAL | CREAD);
    tty.c_cflag &= ~static_cast<tcflag_t>(PARENB);
    tty.c_cflag &= ~static_cast<tcflag_t>(CSTOPB);
    tty.c_cflag &= ~static_cast<tcflag_t>(CRTSCTS);
    tty.c_cflag &= ~static_cast<tcflag_t>(CSIZE);
    tty.c_cflag &= ~static_cast<tcflag_t>(HUPCL);
    tty.c_cflag |= CS8;
    tty.c_iflag &= ~static_cast<tcflag_t>(IXON | IXOFF | IXANY);
    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 0;

    const speed_t speed = baudToSpeed(baud_);
    ::cfsetispeed(&tty, speed);
    ::cfsetospeed(&tty, speed);
    if (::tcsetattr(fd, TCSANOW, &tty) != 0) {
      error = std::strerror(errno);
      return false;
    }
    return true;
  }

  bool openSerial(const std::string & path, std::string & error)
  {
    const int access = receive_only_ ? O_RDONLY : O_RDWR;
    const int fd = ::open(path.c_str(), access | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) {
      error = std::strerror(errno);
      return false;
    }
    // Only one bridge may read the stream, including in mapping-only mode.
    if (::flock(fd, LOCK_EX | LOCK_NB) != 0) {
      error = std::strerror(errno);
      ::close(fd);
      return false;
    }
    if (!configureSerial(fd, error)) {
      ::close(fd);
      return false;
    }

    // Best effort: some STM32 CDC firmwares wait for the host to assert
    // DTR/RTS before they start sending. Ignore errors from non-CDC ttys.
    int modem_lines = TIOCM_DTR | TIOCM_RTS;
    ::ioctl(fd, TIOCMBIS, &modem_lines);
    ::tcflush(fd, receive_only_ ? TCIFLUSH : TCIOFLUSH);

    serial_fd_ = fd;
    active_port_ = path;
    parser_.reset();
    pending_sync_valid_ = false;
    link_alive_ = false;
    last_frame_time_ = std::chrono::steady_clock::now();
    RCLCPP_INFO(get_logger(), "serial opened: %s (baud=%d, raw 8N1, CDC ACM)", path.c_str(), baud_);
    return true;
  }

  void closeSerial(const std::string & reason)
  {
    if (serial_fd_ < 0) {
      return;
    }
    ::close(serial_fd_);
    serial_fd_ = -1;
    status_valid_ = false;
    seen_status_ = false;
    last_tx_mode_ = -1;
    last_status_ = Status{};
    cmd_received_ = false;
    active_port_.clear();
    parser_.reset();
    pending_sync_valid_ = false;
    link_alive_ = false;
    last_open_attempt_ = std::chrono::steady_clock::now();
    if (!reason.empty()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "serial link down: %s; retrying every %d ms",
        reason.c_str(), reconnect_interval_ms_);
    }
  }

  void onCmdVel(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    // All callbacks run in the default mutually exclusive callback group.
    // Never queue commands while disconnected or waiting for valid inputs.
    cmd_received_ = motionInputsReady();
    if (cmd_received_) {
      cmd_ = *msg;
      last_cmd_time_ = std::chrono::steady_clock::now();
    } else {
      logRejected(*msg, inputProblem());
    }
  }

  bool motionInputsReady() const
  {
    return serial_fd_ >= 0 && (!guard_feedback_ || (feedbackFresh() && odometryFresh()));
  }

  bool odometryFresh() const
  {
    if (max_odom_age_ms_ <= 0) {
      return true;
    }
    const int64_t age_ns = now().nanoseconds() - odom_stamp_ns_;
    return odom_stamp_ns_ > 0 && age_ns >= -50000000LL &&
      age_ns <= max_odom_age_ms_ * 1000000LL &&
      std::chrono::steady_clock::now() - odom_received_ <=
      std::chrono::milliseconds(max_odom_age_ms_);
  }

  bool feedbackFresh() const
  {
    return serial_fd_ >= 0 && status_valid_ &&
      std::chrono::steady_clock::now() - last_status_ms_ < std::chrono::milliseconds(200);
  }

  // Diagnostics only. Keep request rejection distinct from a completed write.
  const char * inputProblem() const
  {
    if (serial_fd_ < 0) {return "serial disconnected";}
    if (!seen_status_) {return "waiting for first status";}
    if (std::chrono::steady_clock::now() - last_status_ms_ >= std::chrono::milliseconds(200)) {
      return "status older than 200 ms";
    }
    if (last_status_.error_code) {return "MCU error";}
    if (last_status_.status & kStatusEstop) {return "MCU estop";}
    if (last_status_.status & kStatusCommandTimeout) {return "MCU command_timeout";}
    if (!status_valid_) {return "invalid online/IMU/gimbal flags, angles or sequence";}
    return "invalid or stale odometry";
  }

  void logRejected(const geometry_msgs::msg::Twist & cmd, const char * reason)
  {
    if (cmd.linear.x == 0 && cmd.linear.y == 0 && cmd.angular.z == 0) {
      return;
    }
    const auto age = odom_stamp_ns_ ? (now().nanoseconds() - odom_stamp_ns_) / 1e6 : NAN;
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 1000,
      "Rejected cmd_vel (%.3f %.3f %.3f): %s, status=%u error=%u rx_seq=%u odom_age_ms=%.1f",
      cmd.linear.x, cmd.linear.y, cmd.angular.z, reason, unsigned(last_status_.status),
      unsigned(last_status_.error_code), last_status_.seq, age);
  }

  uint32_t nowMs() const
  {
    const auto ns = now().nanoseconds();
    return static_cast<uint32_t>((ns / 1000000) & 0xFFFFFFFFULL);
  }

  bool writeFrame(const std::vector<uint8_t> & frame)
  {
    if (receive_only_ || serial_fd_ < 0 || frame.empty()) {
      return false;
    }
    size_t offset = 0;
    int busy_retries = 0;
    while (offset < frame.size()) {
      const ssize_t written =
        ::write(serial_fd_, frame.data() + offset, frame.size() - offset);
      if (written > 0) {
        offset += static_cast<size_t>(written);
        continue;
      }
      if (written == 0) {
        ++write_errors_;
        return false;
      }
      const int err = errno;
      if (err == EINTR) {
        continue;
      }
      if (err == EAGAIN || err == EWOULDBLOCK) {
        if (++busy_retries > 5) {
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 1000,
            "serial write busy; dropping frame");
          return false;
        }
        pollfd pfd {};
        pfd.fd = serial_fd_;
        pfd.events = POLLOUT;
        const int poll_ret = ::poll(&pfd, 1, 5);
        if (poll_ret > 0 && (pfd.revents & (POLLERR | POLLHUP | POLLNVAL))) {
          ++write_errors_;
          closeSerial("USB CDC disconnected while writing");
          return false;
        }
        continue;
      }
      ++write_errors_;
      closeSerial(std::string("write failed: ") + std::strerror(err));
      return false;
    }
    ++tx_frames_;
    return true;
  }

  void sendCommand()
  {
    if (serial_fd_ < 0) {
      return;
    }
    if (cmd_received_ && !motionInputsReady()) {
      logRejected(cmd_, inputProblem());
      cmd_received_ = false;
    } else if (cmd_received_ && std::chrono::steady_clock::now() - last_cmd_time_ >
      std::chrono::milliseconds(vel_timeout_ms_)) {
      logRejected(cmd_, "cmd_vel timeout");
      cmd_received_ = false;
    }

    // Command defaults to zero IDLE. Only a fresh valid request selects VELOCITY.
    Command out;
    out.stamp_ms = nowMs();
    out.flags = 0;
    if (spin_flag_) {
      out.flags |= kFlagSpin;
    }
    if (closed_loop_flag_) {
      out.flags |= kFlagClosedLoop;
    }

    if (cmd_received_) {
      const auto & cmd = cmd_;
      if (!std::isfinite(cmd.linear.x) || !std::isfinite(cmd.linear.y) ||
        !std::isfinite(cmd.angular.z))
      {
        RCLCPP_ERROR_THROTTLE(
          get_logger(), *get_clock(), 1000,
          "rejecting non-finite /cmd_vel command; sending IDLE");
        cmd_received_ = false;
      } else {
        const double max_v = std::clamp(max_linear_speed_, 0.0, 3.0);
        const double max_w = std::clamp(max_angular_speed_, 0.0, 6.0);
        const double speed = std::hypot(cmd.linear.x, cmd.linear.y);
        const bool over =
          (guard_feedback_ ? speed : std::max(std::abs(cmd.linear.x), std::abs(cmd.linear.y))) >
          max_v + 1e-6 || std::abs(cmd.angular.z) > max_w + 1e-6;
        if (over) {
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 1000,
            "clamping /cmd_vel to protocol limits: vx=%.2f vy=%.2f wz=%.2f",
            cmd.linear.x, cmd.linear.y, cmd.angular.z);
        }
        const double scale = guard_feedback_ && speed > max_v ? max_v / speed : 1.0;
        const auto vx = static_cast<float>(std::clamp(cmd.linear.x * scale, -max_v, max_v));
        const auto vy = static_cast<float>(std::clamp(cmd.linear.y * scale, -max_v, max_v));
        const auto wz = static_cast<float>(std::clamp(cmd.angular.z, -max_w, max_w));
        if (std::abs(vx) > 1e-5f || std::abs(vy) > 1e-5f || std::abs(wz) > 1e-5f) {
          out.mode = kModeVelocity;
          out.vx = vx;
          out.vy = vy;
          out.wz = wz;
        }
      }
    }
    out.seq = ++command_seq_;

    const auto payload = encodeCommand(out);
    const auto frame = buildFrame(kTypeCommand, nextFrameSeq(), payload);
    if (frame.empty()) {
      return;
    }
    if (!writeFrame(frame)) {
      return;
    }
    const auto written_at = std::chrono::steady_clock::now();
    if (out.mode != last_tx_mode_ ||
      (out.mode == kModeVelocity && written_at - last_tx_log_ >= std::chrono::seconds(1)))
    {
      RCLCPP_INFO(
        get_logger(),
        "TX #%u %s (%.3f %.3f %.3f) flags=0x%02x | last RX seen=%d status=%u error=%u "
        "velocity=(%.3f %.3f %.3f)",
        out.seq, out.mode == kModeVelocity ? "VELOCITY" : "IDLE",
        out.vx, out.vy, out.wz, unsigned(out.flags), int(seen_status_),
        unsigned(last_status_.status), unsigned(last_status_.error_code),
        last_status_.vx, last_status_.vy, last_status_.wz);
      last_tx_log_ = written_at;
      last_tx_mode_ = out.mode;
    }
    // Mirror only complete command writes, after mode selection, limiting and
    // CRC generation. This is a local TX observation, not an STM32 ACK.
    if (tx_frame_pub_->get_subscription_count() > 0) {
      std_msgs::msg::UInt8MultiArray tx;
      tx.data = frame;
      tx_frame_pub_->publish(tx);
    }
  }

  void sendTimeSync()
  {
    if (serial_fd_ < 0) {
      return;
    }
    const uint32_t host_ms = nowMs();
    const auto payload = encodeTimeSync(0, host_ms);
    const auto frame = buildFrame(kTypeTimeSyncRequest, nextFrameSeq(), payload);
    if (frame.empty()) {
      return;
    }
    if (writeFrame(frame)) {
      pending_sync_host_ms_ = host_ms;
      pending_sync_valid_ = true;
    }
  }

  void maybeOpenSerial()
  {
    const auto now = std::chrono::steady_clock::now();
    const auto since_attempt_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
      now - last_open_attempt_).count();
    if (since_attempt_ms < reconnect_interval_ms_) {
      return;
    }
    last_open_attempt_ = now;

    std::string target;
    std::string device_detail;
    if (auto_port_) {
      const auto devices =
        discoverUsbCdcDevices(usb_vid_, usb_pid_, usb_serial_filter_);
      if (devices.empty()) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "no USB CDC device matching VID:PID=%s:%s serial='%s' found; retrying",
          usb_vid_.empty() ? "*" : usb_vid_.c_str(),
          usb_pid_.empty() ? "*" : usb_pid_.c_str(),
          usb_serial_filter_.c_str());
        return;
      }
      const UsbCdcDevice * chosen = &devices.front();
      if (devices.size() > 1) {
        // Prefer the board we talked to last time if several match, so a
        // reconnect does not hop between devices.
        for (const auto & device : devices) {
          if (!last_device_serial_.empty() && device.serial == last_device_serial_) {
            chosen = &device;
            break;
          }
        }
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "multiple USB CDC devices match VID:PID=%s:%s (%zu found); using %s "
          "(set usb_serial to pin one device)",
          usb_vid_.c_str(), usb_pid_.c_str(), devices.size(), chosen->dev_path.c_str());
      }
      target = chosen->dev_path;
      device_detail =
        "VID:PID=" + chosen->vid + ":" + chosen->pid +
        " serial=" + (chosen->serial.empty() ? std::string("<none>") : chosen->serial) +
        " usb_port=" + chosen->usb_port;
      last_device_serial_ = chosen->serial;
    } else {
      target = port_;
    }

    std::string error;
    if (!openSerial(target, error)) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "cannot open serial port %s: %s; retrying",
        target.c_str(), error.c_str());
      return;
    }
    if (auto_port_) {
      RCLCPP_INFO(
        get_logger(), "auto-selected USB CDC device %s (%s)",
        target.c_str(), device_detail.c_str());
    }
  }

  void pollSerial()
  {
    if (serial_fd_ < 0) {
      maybeOpenSerial();
      return;
    }

    const bool was_link_alive = link_alive_;
    uint8_t buf[1024];
    for (int i = 0; i < 32; ++i) {
      const ssize_t n = ::read(serial_fd_, buf, sizeof(buf));
      if (n > 0) {
        rx_bytes_ += static_cast<uint64_t>(n);
        parser_.feed(buf, static_cast<size_t>(n));
        if (serial_fd_ < 0) {
          return;
        }
        continue;
      }
      if (n == 0) {
        break;
      }
      const int err = errno;
      if (err == EINTR) {
        continue;
      }
      if (err == EAGAIN || err == EWOULDBLOCK) {
        break;
      }
      closeSerial(std::string("read failed: ") + std::strerror(err));
      return;
    }

    // Send a time sync immediately after the link comes up (e.g. first connect
    // or after the lower board rebooted).
    if (!was_link_alive && link_alive_ && enable_time_sync_) {
      sendTimeSync();
      if (serial_fd_ < 0) {
        return;
      }
    }

    // A USB CDC unplug/reboot makes the tty hung up; read() may keep returning
    // EAGAIN/0, so check POLLHUP explicitly.
    pollfd pfd {};
    pfd.fd = serial_fd_;
    pfd.events = POLLIN;
    const int poll_ret = ::poll(&pfd, 1, 0);
    if (poll_ret > 0 && (pfd.revents & (POLLHUP | POLLNVAL))) {
      closeSerial("USB CDC device removed or hung up");
      return;
    }

    // Link watchdog: if the lower board resets without the kernel reporting a
    // hangup, or the firmware crashes silently, reopen the port.
    const auto silence_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::steady_clock::now() - last_frame_time_).count();
    if (silence_ms >= link_timeout_ms_) {
      closeSerial(
        "no valid frame for " + std::to_string(silence_ms) + " ms (link watchdog)");
      return;
    }
  }

  void onFrame(const Frame & frame)
  {
    ++rx_frames_;
    last_frame_time_ = std::chrono::steady_clock::now();
    if (!link_alive_) {
      link_alive_ = true;
      RCLCPP_INFO(
        get_logger(), "serial link up: valid frames received on %s",
        active_port_.empty() ? "<unknown>" : active_port_.c_str());
    }
    if (frame.type == kTypeStatus) {
      Status status;
      if (!decodeStatus(frame.payload, status)) {
        ++bad_payloads_;
        return;
      }
      navigation_serial::msg::ChassisStatus msg;
      msg.header.stamp = now();
      msg.header.frame_id = "navigation_serial";
      msg.device_stamp_ms = status.device_stamp_ms;
      msg.seq = status.seq;
      msg.vx = status.vx;
      msg.vy = status.vy;
      msg.wz = status.wz;
      msg.gimbal_yaw = status.gimbal_yaw;
      msg.chassis_yaw = status.chassis_yaw;
      msg.status = status.status;
      msg.error_code = status.error_code;
      status_pub_->publish(msg);
      constexpr auto required = kStatusOnline | kStatusGimbalValid | kStatusImuValid;
      // A frozen or rebooted board must not keep a velocity command enabled.
      // Unsigned subtraction tolerates packet losses and uint32 wraparound.
      const uint32_t delta = status.seq - last_status_seq_;
      const bool advancing = !seen_status_ || (delta != 0 && delta < 0x80000000u);
      last_status_seq_ = status.seq;
      last_status_ = status;
      seen_status_ = true;
      status_valid_ = (status.status & required) == required && status.error_code == 0 &&
        (status.status & (kStatusCommandTimeout | kStatusEstop)) == 0 && advancing &&
        std::isfinite(status.gimbal_yaw) && std::isfinite(status.chassis_yaw);
      last_status_ms_ = std::chrono::steady_clock::now();
      if (guard_feedback_ && !status_valid_) {
        if (cmd_received_) {
          logRejected(cmd_, inputProblem());
        }
        cmd_received_ = false;
      }
    } else if (frame.type == kTypeTimeSyncResponse) {
      uint32_t device_ms = 0;
      uint32_t host_ms = 0;
      if (!decodeTimeSync(frame.payload, device_ms, host_ms)) {
        ++bad_payloads_;
        return;
      }
      std_msgs::msg::Int64 offset;
      offset.data = static_cast<int64_t>(device_ms) - static_cast<int64_t>(host_ms);
      time_offset_pub_->publish(offset);
      last_sync_offset_ms_ = offset.data;
      last_sync_ms_ = std::chrono::steady_clock::now();
    } else if (frame.type == kTypeAck) {
      // Reserved ACK frame; intentionally ignored.
    }
  }

  uint8_t nextFrameSeq()
  {
    return frame_seq_++;
  }

  void logStats()
  {
    if (tx_frames_ == 0 && rx_frames_ == 0 && rx_bytes_ == 0) {
      return;
    }
    RCLCPP_DEBUG(
      get_logger(),
      "serial stats: link=%s port=%s tx=%llu rx_frames=%llu rx_bytes=%llu crc_err=%llu "
      "format_err=%llu bad_payload=%llu write_err=%llu sync_offset_ms=%lld",
      link_alive_ ? "up" : "down",
      active_port_.empty() ? "<none>" : active_port_.c_str(),
      static_cast<unsigned long long>(tx_frames_),
      static_cast<unsigned long long>(rx_frames_),
      static_cast<unsigned long long>(rx_bytes_),
      static_cast<unsigned long long>(parser_.crcErrors()),
      static_cast<unsigned long long>(parser_.formatErrors()),
      static_cast<unsigned long long>(bad_payloads_),
      static_cast<unsigned long long>(write_errors_),
      static_cast<long long>(last_sync_offset_ms_));
  }

  std::string port_;
  bool auto_port_ = true;
  std::string usb_vid_;
  std::string usb_pid_;
  std::string usb_serial_filter_;
  std::string last_device_serial_;
  int reconnect_interval_ms_ = 500;
  int link_timeout_ms_ = 2000;
  int baud_ = 115200;
  std::string cmd_vel_topic_;
  std::string status_topic_;
  std::string time_offset_topic_;
  int vel_timeout_ms_ = 300;
  bool enable_time_sync_ = true;
  bool receive_only_ = false;
  bool guard_feedback_ = false;
  int max_odom_age_ms_ = 0;
  int64_t odom_stamp_ns_ = 0;
  std::chrono::steady_clock::time_point odom_received_{};
  bool status_valid_ = false;
  bool seen_status_ = false;
  uint32_t last_status_seq_ = 0;
  Status last_status_{};
  int last_tx_mode_ = -1;
  std::chrono::steady_clock::time_point last_tx_log_{};
  bool spin_flag_ = false;
  bool closed_loop_flag_ = false;
  double max_linear_speed_ = 3.0;
  double max_angular_speed_ = 6.0;

  int serial_fd_ = -1;
  std::string active_port_;
  bool link_alive_ = false;
  std::chrono::steady_clock::time_point last_open_attempt_ =
    std::chrono::steady_clock::now() - std::chrono::seconds(10);
  std::chrono::steady_clock::time_point last_frame_time_ =
    std::chrono::steady_clock::now();

  geometry_msgs::msg::Twist cmd_;
  std::chrono::steady_clock::time_point last_cmd_time_;
  bool cmd_received_ = false;

  StreamParser parser_;
  uint8_t frame_seq_ = 0;
  uint32_t command_seq_ = 0;
  uint64_t tx_frames_ = 0;
  uint64_t rx_frames_ = 0;
  uint64_t rx_bytes_ = 0;
  uint64_t write_errors_ = 0;
  uint64_t bad_payloads_ = 0;
  bool pending_sync_valid_ = false;
  uint32_t pending_sync_host_ms_ = 0;
  int64_t last_sync_offset_ms_ = 0;
  std::chrono::steady_clock::time_point last_sync_ms_ =
    std::chrono::steady_clock::now();
  std::chrono::steady_clock::time_point last_status_ms_ =
    std::chrono::steady_clock::now();

  rclcpp::Publisher<navigation_serial::msg::ChassisStatus>::SharedPtr status_pub_;
  rclcpp::Publisher<std_msgs::msg::Int64>::SharedPtr time_offset_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8MultiArray>::SharedPtr tx_frame_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::TimerBase::SharedPtr command_timer_;
  rclcpp::TimerBase::SharedPtr io_timer_;
  rclcpp::TimerBase::SharedPtr sync_timer_;
  rclcpp::TimerBase::SharedPtr stats_timer_;
};

}  // namespace navigation_serial

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<navigation_serial::NavigationSerialNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
