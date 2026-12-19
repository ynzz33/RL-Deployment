// 仅用于 Windows 的 SocketCAN 模拟测试，避免毫秒级模拟等待被放大到系统默认时钟粒度。
#ifdef _WIN32
#include <windows.h>
#include <timeapi.h>
namespace {
struct MockTimerResolution {
    bool active = timeBeginPeriod(1) == TIMERR_NOERROR;
    ~MockTimerResolution() {
        if (active)
            timeEndPeriod(1);
    }
} mock_timer;
}
#endif
