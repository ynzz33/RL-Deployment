#include "control/rl/exp02_trt.hpp"
#include <chrono>
#include <fstream>
#include <iostream>

using namespace direct::control::exp02;

template<class T>
void read_tensor(std::ifstream& file, T& data) {
    if (!file.read(reinterpret_cast<char*>(data.data()), sizeof(data)) || !finite(data))
        throw std::runtime_error("Invalid vector file");
}

template<class T>
void compare(const T& actual, const T& expected, float& peak) {
    for (size_t i = 0; i < actual.size(); ++i)
        peak = std::max(peak, std::abs(actual[i] - expected[i]));
}

int main(int argc, char** argv) try {
    if (argc != 4)
        throw std::runtime_error("exp02_check ENGINE SHA256 vectors.bin");
    Engine engine(argv[1], argv[2]);
    using Clock = std::chrono::steady_clock;
    bool passed = true;
    for (bool recursive : {false, true}) {
        std::ifstream file(argv[3], std::ios::binary);
        float actions = 0, states = 0;
        std::array<double, 256> times{};
        State carry{};
        for (int i = 0; i < 256; ++i) {
            Obs obs;
            Depth depth;
            State input;
            Result ref;
            read_tensor(file, obs);
            read_tensor(file, depth);
            read_tensor(file, input);
            read_tensor(file, ref.action);
            read_tensor(file, ref.state);
            if (input[history_valid] == 0.f)
                carry = {};
            if (!recursive && i == 0)
                for (int j = 0; j < 5; ++j)
                    engine.run(obs, depth, input);
            const auto start = Clock::now();
            const auto out = engine.run(obs, depth, recursive ? carry : input);
            times[i] = std::chrono::duration<double, std::milli>(Clock::now() - start).count();
            compare(out.action, ref.action, actions);
            compare(out.state, ref.state, states);
            carry = out.state;
        }
        if (file.peek() != EOF)
            throw std::runtime_error("Unexpected trailing data");
        std::sort(times.begin(), times.end());
        std::cout << (recursive ? "recursive" : "single") << " max_action=" << actions
                  << " max_state=" << states << " p95_ms=" << times[243]
                  << " worst_inference_ms=" << times.back() << '\n';
        passed &= actions <= 1e-4f && states <= 1e-4f;
    }
    return passed ? 0 : 1;
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
