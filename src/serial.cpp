#include "serial.hpp"
#ifdef __linux__
#include "io/imu_adapter.hpp"
#include <sys/stat.h>
#include <sys/sysmacros.h>
#endif

#include <asm/termbits.h>
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <sys/file.h>

namespace direct {
namespace {

// Linux 在此 CP2102N 上把 921600 量化为 923076。只在该回读组合下核对已打开的设备。
bool baud_accepted(int fd, unsigned baud, bool even_parity, const termios2& actual) {
    if (actual.c_ispeed == baud)
        return true;
#ifdef __linux__
    if (even_parity || baud != 921600 || actual.c_ispeed != 923076 || actual.c_ospeed != 923076)
        return false;
    struct stat st{};
    if (::fstat(fd, &st) != 0 || !S_ISCHR(st.st_mode))
        return false;
    const auto id = std::to_string(major(st.st_rdev)) + ":" + std::to_string(minor(st.st_rdev));
    return is_imu_cp2102n(std::filesystem::path("/sys/dev/char") / id / "device/../..");
#else
    (void)fd;
    (void)even_parity;
    return false;
#endif
}

// 组合错误说明：operation 为操作名，code 为现场错误码，error 接收结果。
void serial_error(std::string& error, const char* operation, int code) {
    error = std::string(operation) + ": " + std::strerror(code);
}

} // namespace

// ---------- 资源释放 ----------
Serial::~Serial() {
    close();
}

void Serial::close() {
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
}

// ---------- 串口打开与配置 ----------
bool Serial::open(const std::string& path, unsigned baud, bool even_parity, std::string& error) {
    // 1. 关闭旧串口，清空错误说明并检查参数。
    close();
    error.clear();

    if (path.empty() || baud == 0) {
        serial_error(error, "serial parameters", EINVAL);
        return false;
    }

    // 2. 打开设备并申请独占访问，限制多个读取者争用串口。
    fd_ = ::open(path.c_str(), O_RDONLY | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd_ < 0) {
        serial_error(error, "serial open", errno);
        return false;
    }

    if (flock(fd_, LOCK_EX | LOCK_NB) != 0 || ioctl(fd_, TIOCEXCL) != 0) {
        const int code = errno;
        close();
        serial_error(error, "serial exclusive open", code);
        return false;
    }

    // 3. 读取配置，设置波特率、8N1/8E1 和原始字节接收模式。
    termios2 config{};
    if (ioctl(fd_, TCGETS2, &config) < 0) {
        const int code = errno;
        close();
        serial_error(error, "serial TCGETS2", code);
        return false;
    }

    config.c_iflag = even_parity ? IGNPAR : 0;
    config.c_oflag = 0;
    config.c_lflag = 0;

    config.c_cflag &= ~(CBAUD | CSIZE | CSTOPB | PARENB | PARODD | CRTSCTS);
    config.c_cflag |= BOTHER | CS8 | CLOCAL | CREAD;
    if (even_parity) {
        config.c_cflag |= PARENB;
    }

    config.c_ispeed = baud;
    config.c_ospeed = baud;
    config.c_cc[VMIN] = 0;
    config.c_cc[VTIME] = 0;

    // 4. 写入后回读，确认驱动接受了关键配置。
    if (ioctl(fd_, TCSETS2, &config) < 0) {
        const int code = errno;
        close();
        serial_error(error, "serial TCSETS2", code);
        return false;
    }

    termios2 actual{};
    if (ioctl(fd_, TCGETS2, &actual) < 0) {
        const int code = errno;
        close();
        serial_error(error, "serial settings readback", code);
        return false;
    }

    if (!baud_accepted(fd_, baud, even_parity, actual) || (actual.c_cflag & CSIZE) != CS8 || (actual.c_cflag & CSTOPB) ||
        bool(actual.c_cflag & PARENB) != even_parity || (actual.c_cflag & PARODD)) {
        error = "serial settings not accepted by driver";
        close();
        return false;
    }

    // 5. 清空残留旧帧，避免将其用作本次会话的释放或在线依据。
    if (ioctl(fd_, TCFLSH, TCIFLUSH) < 0) {
        const int code = errno;
        close();
        serial_error(error, "serial input flush", code);
        return false;
    }

    return true;
}

// ---------- 原始字节接收 ----------
long Serial::read(uint8_t* data, std::size_t capacity, int timeout_ms, std::string& error) {
    // 1. 清空错误说明，检查串口和接收缓冲区。
    error.clear();

    if (fd_ < 0) {
        serial_error(error, "serial read before open", EBADF);
        return -1;
    }
    if (!data || capacity == 0) {
        serial_error(error, "serial read buffer", EINVAL);
        return -1;
    }

    // 2. 等待数据就绪，并检查超时、错误或断线。
    pollfd p{fd_, POLLIN, 0};
    int result = ::poll(&p, 1, timeout_ms);
    if (result < 0) {
        const int code = errno;
        if (code == EINTR) {
            return 0;
        }
        serial_error(error, "serial poll", code);
        return -1;
    }
    if (result == 0) {
        return 0;
    }

    // 错误/挂断优先于可读事件，避免继续消费断线前的残留数据。
    if (p.revents & (POLLERR | POLLHUP | POLLNVAL)) {
        error = "serial disconnected";
        return -1;
    }
    if (!(p.revents & POLLIN)) {
        return 0;
    }

    // 3. 读取一次，返回实际字节数或错误结果。
    auto n = ::read(fd_, data, capacity);
    if (n < 0) {
        const int code = errno;
        if (code == EAGAIN || code == EWOULDBLOCK || code == EINTR) {
            return 0;
        }
        serial_error(error, "serial read", code);
        return -1;
    }

    return n;
}

} // namespace direct
