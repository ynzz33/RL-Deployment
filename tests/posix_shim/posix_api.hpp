#pragma once
// 为传输源码离线运行提供系统调用替身，不能代替原生 ABI 与设备验证。
#include <cstddef>
#include <cstdint>
#include <ctime>
using ssize_t = std::ptrdiff_t;
using socklen_t = unsigned int;
constexpr int O_RDONLY = 0, O_RDWR = 2, O_CREAT = 0x40, O_NOCTTY = 0x100, O_NONBLOCK = 0x800,
              O_NOFOLLOW = 0x20000, O_CLOEXEC = 0x80000;
constexpr int LOCK_EX = 2, LOCK_NB = 4;
constexpr int PF_CAN = 29, AF_CAN = 29, SOCK_RAW = 3, SOCK_CLOEXEC = 0x80000, SOCK_NONBLOCK = 0x800;
constexpr int CAN_RAW = 1, SOL_CAN_RAW = 101, CAN_RAW_FILTER = 1, CAN_RAW_ERR_FILTER = 2, CAN_RAW_FD_FRAMES = 5;
constexpr int SOL_SOCKET = 1, SO_TIMESTAMPNS = 35, SCM_TIMESTAMPNS = 35, SO_RXQ_OVFL = 40;
constexpr int MSG_DONTWAIT = 0x40, MSG_TRUNC = 0x20, MSG_CTRUNC = 8, MSG_DONTROUTE = 4, MSG_CONFIRM = 0x800;
constexpr short POLLIN = 1, POLLERR = 8, POLLHUP = 16, POLLNVAL = 32;
constexpr int IFNAMSIZ = 16;
constexpr unsigned long SIOCGIFMTU = 0x8921, TIOCEXCL = 0x540c, TCGETS2 = 0x802c542a, TCSETS2 = 0x402c542b,
                        TCFLSH = 0x540b;
constexpr int TCIFLUSH = 0;
constexpr uint32_t IGNPAR = 4, CBAUD = 0x100f, CSIZE = 0x30, CS8 = 0x30, CSTOPB = 0x40, PARENB = 0x100,
                   PARODD = 0x200, CRTSCTS = 0x80000000;
constexpr uint32_t BOTHER = 0x1000, CLOCAL = 0x800, CREAD = 0x80;
constexpr int VMIN = 6, VTIME = 5;

struct termios2 {
    uint32_t c_iflag{}, c_oflag{}, c_cflag{}, c_lflag{};
    unsigned char c_line{}, c_cc[19]{};
    uint32_t c_ispeed{}, c_ospeed{};
};

using can_err_mask_t = uint32_t;
constexpr int CAN_RAW_RECV_OWN_MSGS = 4;
struct can_filter {
    uint32_t can_id, can_mask;
};
constexpr uint32_t CAN_ERR_MASK = 0x1fffffff, CAN_EFF_MASK = 0x1fffffff, CAN_SFF_MASK = 0x7ff;
constexpr uint32_t CAN_EFF_FLAG = 0x80000000, CAN_RTR_FLAG = 0x40000000, CAN_ERR_FLAG = 0x20000000;
constexpr unsigned CAN_MAX_DLEN = 8, CANFD_MAX_DLEN = 64;
constexpr unsigned char CANFD_BRS = 1, CANFD_ESI = 2;

struct can_frame {
    uint32_t can_id{};

    union {
        uint8_t can_dlc{};
        uint8_t len;
    };

    uint8_t pad{}, res0{}, len8{};
    alignas(8) uint8_t data[8]{};
};

struct canfd_frame {
    uint32_t can_id{};
    uint8_t len{}, flags{}, res0{}, res1{};
    alignas(8) uint8_t data[64]{};
};

constexpr std::size_t CAN_MTU = sizeof(can_frame), CANFD_MTU = sizeof(canfd_frame);
static_assert(CAN_MTU == 16 && CANFD_MTU == 72);

struct sockaddr {
    unsigned short sa_family;
    char sa_data[14];
};

struct sockaddr_can {
    unsigned short can_family{};
    int can_ifindex{};
    uint64_t unused{};
};

struct ifreq {
    char ifr_name[IFNAMSIZ]{};

    union {
        int ifr_mtu;
        int ifr_ifindex;
    };
};

struct pollfd {
    int fd;
    short events, revents;
};

struct iovec {
    void* iov_base;
    std::size_t iov_len;
};

struct msghdr {
    void* msg_name{};
    socklen_t msg_namelen{};
    iovec* msg_iov{};
    std::size_t msg_iovlen{};
    void* msg_control{};
    std::size_t msg_controllen{};
    int msg_flags{};
};

struct cmsghdr {
    std::size_t cmsg_len;
    int cmsg_level, cmsg_type;
};

constexpr std::size_t cmsg_align(std::size_t n) {
    return (n + sizeof(std::size_t) - 1) & ~(sizeof(std::size_t) - 1);
}

constexpr std::size_t CMSG_SPACE(std::size_t n) {
    return cmsg_align(sizeof(cmsghdr)) + cmsg_align(n);
}

constexpr std::size_t CMSG_LEN(std::size_t n) {
    return cmsg_align(sizeof(cmsghdr)) + n;
}

inline unsigned char* CMSG_DATA(cmsghdr* h) {
    return reinterpret_cast<unsigned char*>(h) + cmsg_align(sizeof(cmsghdr));
}

inline cmsghdr* CMSG_FIRSTHDR(msghdr* m) {
    return m->msg_controllen >= sizeof(cmsghdr) ? static_cast<cmsghdr*>(m->msg_control) : nullptr;
}

inline cmsghdr* CMSG_NXTHDR(msghdr* m, cmsghdr* h) {
    auto* next = reinterpret_cast<unsigned char*>(h) + cmsg_align(h->cmsg_len);
    auto* end = static_cast<unsigned char*>(m->msg_control) + m->msg_controllen;
    return next + sizeof(cmsghdr) <= end ? reinterpret_cast<cmsghdr*>(next) : nullptr;
}

extern "C" {
int open(const char*, int, ...);
int getpid();
int close(int);
ssize_t read(int, void*, std::size_t);
int flock(int, int);
int ioctl(int, unsigned long, ...);
int poll(pollfd*, unsigned long, int);
unsigned if_nametoindex(const char*);
int socket(int, int, int);
int bind(int, const sockaddr*, socklen_t);
int setsockopt(int, int, int, const void*, socklen_t);
ssize_t recvmsg(int, msghdr*, int);
ssize_t send(int, const void*, std::size_t, int);
}
