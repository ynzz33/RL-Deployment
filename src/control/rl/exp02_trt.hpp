#pragma once
#include "exp02.hpp"
#include <memory>
#include <string>

namespace direct::control::exp02 {
class Engine {
public:
    // 只加载独立的 exp02 引擎，按名称校验五个设备张量。
    Engine(const std::string& path, const std::string& sha);
    ~Engine();
    Result run(const Obs&, const Depth&, const State&);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
}
