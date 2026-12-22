#pragma once

#include <cerrno>
#include <chrono>
#include <cstdint>
#include <fcntl.h>
#include <poll.h>
#include <string>
#include <string_view>
#include <sys/file.h>
#include <termios.h>
#include <thread>
#include <unistd.h>

namespace dmmotor_hardware_interface
{
// CDC serial transport for classic CAN standard frames. One reader/writer
// (the ros2_control update loop), no background thread or SocketCAN dependency.
class Slcan
{
public:
  Slcan() = default;
  Slcan(const Slcan &) = delete;
  Slcan & operator=(const Slcan &) = delete;
  ~Slcan() { close_port(); }

  bool open_port(const std::string & path, int baud, int bitrate)
  {
    close_port();
    const char * speed = nullptr;
    switch (bitrate) {
      case 125000: speed = "S4\r"; break;
      case 250000: speed = "S5\r"; break;
      case 500000: speed = "S6\r"; break;
      case 1000000: speed = "S8\r"; break;
      default: return false;
    }
    speed_t rate;
    switch (baud) {
      case 9600: rate = B9600; break;
      case 57600: rate = B57600; break;
      case 115200: rate = B115200; break;
      case 230400: rate = B230400; break;
#ifdef B921600
      case 921600: rate = B921600; break;
#endif
      default: return false;
    }
    int fd = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) return false;
    termios tty{};
    if (flock(fd, LOCK_EX | LOCK_NB) || tcgetattr(fd, &tty)) {
      ::close(fd);
      return false;
    }
    cfmakeraw(&tty);
    tty.c_cflag &= ~(CSTOPB | CRTSCTS);
    tty.c_cflag |= CLOCAL | CREAD;
    tty.c_cc[VMIN] = 1;
    tty.c_cc[VTIME] = 0;
    if (cfsetispeed(&tty, rate) || cfsetospeed(&tty, rate) || tcsetattr(fd, TCSANOW, &tty)) {
      ::close(fd);
      return false;
    }
    fd_ = fd;
    failed_ = false;
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    tcflush(fd_, TCIOFLUSH);
    // Some CANable firmware versions do not ACK successful commands.
    for (const char * command : {"C\r", speed, "O\r"}) {
      if (!write_all(command)) {
        close_port();
        return false;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(40));
      if (!read_chunk()) {
        close_port();
        return false;
      }
    }
    return true;
  }

  void close_port()
  {
    if (fd_ >= 0) {
      write_all("C\r");
      ::close(fd_);
      fd_ = -1;
    }
    buffer_.clear();
  }

  bool failed() const { return failed_; }

  bool send(uint32_t id, const uint8_t * data, size_t length)
  {
    if (id > 0x7FF || length > 8) return false;
    constexpr char hex[] = "0123456789ABCDEF";
    char line[22] = {'t', hex[id >> 8], hex[(id >> 4) & 15], hex[id & 15], hex[length]};
    size_t pos = 5;
    for (size_t i = 0; i < length; ++i) {
      line[pos++] = hex[data[i] >> 4];
      line[pos++] = hex[data[i] & 15];
    }
    line[pos++] = '\r';
    return write_all({line, pos});
  }

  template<class Frame>
  bool receive(Frame & frame)
  {
    if (failed_ || fd_ < 0) return false;
    if (buffer_.find('\r') == std::string::npos && !read_chunk()) return false;
    for (;;) {
      size_t end = buffer_.find('\r');
      if (end == std::string::npos) {
        if (buffer_.size() > 512) failed_ = true;
        return false;
      }
      std::string_view line(buffer_.data(), end);
      if (!line.empty() && line.front() == '\n') line.remove_prefix(1);
      bool valid = parse(line, frame);
      buffer_.erase(0, end + 1);
      if (valid) return true;
    }
  }

private:
  int fd_{-1};
  bool failed_{false};
  std::string buffer_;

  bool write_all(std::string_view bytes)
  {
    auto limit = std::chrono::steady_clock::now() + std::chrono::milliseconds(5);
    while (fd_ >= 0 && !bytes.empty() && std::chrono::steady_clock::now() < limit) {
      ssize_t n = ::write(fd_, bytes.data(), bytes.size());
      if (n > 0) {
        bytes.remove_prefix(n);
      } else if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
        pollfd pfd{fd_, POLLOUT, 0};
        if (::poll(&pfd, 1, 1) < 0 && errno != EINTR) break;
      } else if (n == 0 || errno != EINTR) {
        break;
      }
    }
    if (!bytes.empty()) failed_ = true;
    return bytes.empty();
  }

  bool read_chunk()
  {
    char raw[2048];
    ssize_t n = ::read(fd_, raw, sizeof(raw));
    if (n > 0) {
      buffer_.append(raw, n);
      if (buffer_.find('\a') != std::string::npos) failed_ = true;
    } else if (n == 0 || (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)) {
      failed_ = true;
    }
    return !failed_;
  }

  static int nibble(char c)
  {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
  }

  template<class Frame>
  static bool parse(std::string_view line, Frame & frame)
  {
    if (line.size() < 5 || line[0] != 't' || line[1] > '7' || line[4] > '8') return false;
    for (char c : line.substr(1)) if (nibble(c) < 0) return false;
    const size_t len = nibble(line[4]);
    // Optional 4-digit timestamp.
    if (line.size() != 5 + len * 2 && line.size() != 9 + len * 2) return false;
    frame.can_id = (nibble(line[1]) << 8) | (nibble(line[2]) << 4) | nibble(line[3]);
    frame.can_dlc = len;
    for (size_t i = 0; i < len; ++i) {
      frame.data[i] = (nibble(line[5 + i * 2]) << 4) | nibble(line[6 + i * 2]);
    }
    return true;
  }
};
}  // namespace dmmotor_hardware_interface
