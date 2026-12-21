// 仅供主机回放。二进制管道连接 Python ONNX Runtime 和实际 C++ 会话。
#include "control/rl/exp02.hpp"
#include <cstdio>
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif

using namespace direct::control::exp02;

template<class T>
void receive(T& x) {
    if (std::fread(x.data(), sizeof(x), 1, stdin) != 1)
        throw std::runtime_error("Missing replay input");
}

struct PipeEngine {
    Result run(const Obs& obs, const Depth& depth, const State& state) {
        std::fwrite(obs.data(), sizeof(obs), 1, stdout);
        std::fwrite(depth.data(), sizeof(depth), 1, stdout);
        std::fwrite(state.data(), sizeof(state), 1, stdout);
        std::fflush(stdout);
        Result result;
        receive(result.action);
        receive(result.state);
        return result;
    }
};

int main() try {
#ifdef _WIN32
    _setmode(_fileno(stdin), _O_BINARY);
    _setmode(_fileno(stdout), _O_BINARY);
#endif
    PipeEngine engine;
    Session session;
    Frames frames;
    for (int i = 0; i < 192; ++i) {
        const int64_t now = (i + 1) * 10000000LL;
        if (i % 64 == 0)
            session.reset(now - 10000000);
        Obs obs;
        Depth depth;
        receive(obs);
        receive(depth);
        frames.publish(depth, now);
        session.step(engine, frames, obs, i, now, 10000000);
    }
    return 0;
} catch (const std::exception& e) {
    std::fprintf(stderr, "%s\n", e.what());
    return 1;
}
