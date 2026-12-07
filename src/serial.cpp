#include "serial.hpp"
#include <asm/termbits.h>
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <sys/file.h>

namespace direct {
Serial::~Serial() { close(); }
void Serial::close() { if (fd_ >= 0) { ::close(fd_); fd_ = -1; } }
bool Serial::open(const std::string& path, unsigned baud, bool even_parity, std::string& error) {
    close();
    fd_ = ::open(path.c_str(), O_RDONLY | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd_ < 0) { error = std::strerror(errno); return false; }
    if (flock(fd_, LOCK_EX | LOCK_NB) != 0 || ioctl(fd_, TIOCEXCL) != 0) {
        error = "serial device already owned or exclusive open failed"; close(); return false;
    }
    termios2 config{};
    if (ioctl(fd_, TCGETS2, &config) < 0) { error = std::strerror(errno); close(); return false; }
    config.c_iflag = even_parity ? IGNPAR : 0;
    config.c_oflag = 0; config.c_lflag = 0;
    config.c_cflag &= ~(CBAUD | CSIZE | CSTOPB | PARENB | PARODD | CRTSCTS);
    config.c_cflag |= BOTHER | CS8 | CLOCAL | CREAD;
    if (even_parity) config.c_cflag |= PARENB;
    config.c_ispeed = baud; config.c_ospeed = baud;
    config.c_cc[VMIN] = 0; config.c_cc[VTIME] = 0;
    if (ioctl(fd_, TCSETS2, &config) < 0) { error = std::strerror(errno); close(); return false; }
    termios2 actual{};
    if (ioctl(fd_, TCGETS2, &actual) < 0) { error = std::strerror(errno); close(); return false; }
    if (actual.c_ispeed != baud || (actual.c_cflag & CSIZE) != CS8 || (actual.c_cflag & CSTOPB) ||
        bool(actual.c_cflag & PARENB) != even_parity || (actual.c_cflag & PARODD)) {
        error = "serial settings not accepted by driver"; close(); return false;
    }
    // A prior reader may have left complete packets in the tty input buffer.
    // Startup release/online evidence must come from this open session.
    if (ioctl(fd_, TCFLSH, TCIFLUSH) < 0) { error = std::strerror(errno); close(); return false; }
    return true;
}
long Serial::read(uint8_t* data, std::size_t capacity, int timeout_ms, std::string& error) {
    pollfd p{fd_, POLLIN, 0};
    int result = ::poll(&p, 1, timeout_ms);
    if (result < 0) { if (errno == EINTR) return 0; error = std::strerror(errno); return -1; }
    if (result == 0) return 0;
    if (p.revents & (POLLERR | POLLHUP | POLLNVAL)) { error = "serial disconnected"; return -1; }
    if (!(p.revents & POLLIN)) return 0;
    auto n = ::read(fd_, data, capacity);
    if (n < 0) { if (errno == EAGAIN || errno == EINTR) return 0; error = std::strerror(errno); return -1; }
    return n;
}
}
