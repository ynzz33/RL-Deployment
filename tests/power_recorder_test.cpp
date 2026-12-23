#include "diagnostics/power_recorder.hpp"
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <vector>

using direct::control::PowerRecorder;
using namespace std::chrono_literals;
namespace fs = std::filesystem;

void check(bool ok, const char* reason) {
    if (!ok)
        throw std::runtime_error(reason);
}

void put(const fs::path& path, const std::string& value) {
    fs::create_directories(path.parent_path());
    std::ofstream(path) << value << '\n';
}

std::vector<std::vector<std::string>> rows(const std::string& log) {
    std::ifstream input(log + ".power.csv");
    std::string line;
    std::vector<std::vector<std::string>> result;
    while (std::getline(input, line)) {
        std::istringstream row(line + ",");
        std::string field;
        result.emplace_back();
        while (std::getline(row, field, ','))
            result.back().push_back(field);
        check(result.back().size() == 23, "power CSV width");
    }
    check(result.size() >= 2, "missing samples");
    return result;
}

int main() {
    const auto root = fs::temp_directory_path() /
                      ("d16-power-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    try {
        check(fs::create_directory(root), "test directory");
        const auto hw = root / "sys/class/hwmon";
        const auto rail = hw / "hwmon9";
        put(rail / "in1_label", "VDD_SOC");
        put(rail / "in1_input", "990");
        put(rail / "curr1_input", "100");
        put(rail / "in3_label", "VDD_CPU_GPU_CV");
        put(rail / "in3_input", "4960");
        put(rail / "curr3_input", "250");
        put(rail / "in2_label", "VDD_IN");
        put(rail / "in2_input", "5000");
        put(rail / "curr2_input", "1200");
        put(rail / "samples", "512");
        put(rail / "update_interval", "1");
        put(hw / "hwmon3/oc1_event_cnt", "0");
        put(hw / "hwmon3/oc2_event_cnt", "7");
        put(root / "proc/sys/kernel/random/boot_id", "test-boot");
        put(root / "proc/self/status", "Name: test\nThreads:\t11");
        const auto stat = root / "proc/stat";
        put(stat, "cpu 10 0 0 90 0 0 0 0 10 0\ncpu0 1\ncpu1 2");
        const auto log = (root / "control.csv").string();
        {
            PowerRecorder power(log, root);
            std::this_thread::sleep_for(300ms);
            put(stat, "cpu 30 0 0 170 0 0 0 0 20 0\ncpu0 1\ncpu1 2");
            put(rail / "in2_input", "bad");
            put(hw / "hwmon3/oc1_event_cnt", "1");
            std::this_thread::sleep_for(1000ms);
        }
        auto data = rows(log);
        const auto& first = data[1];
        check(first[0] == "test-boot" && first[3] == "5000" && first[4] == "1200" && first[5] == "6000",
              "rail selection or units");
        check(first[6] == "0" && first[7] == "7" && first[8].empty() && first[9] == "1" && first[10] == "512",
              "counter mapping");
        check(first[12] == "2" && first[13] == "11" && first[14].empty(), "initial CPU fields");
        check(first[17] == "4960" && first[18] == "250" && first[19] == "1240" &&
                  first[20] == "990" && first[21] == "100" && first[22] == "99", "group rails");
        bool idle = false;
        for (size_t i = 1; i < data.size(); ++i) {
            check(std::stoll(data[i][2]) >= std::stoll(data[i][1]), "clock order");
            if (!data[i][14].empty() && std::stod(data[i][14]) == 80)
                idle = true;
        }
        check(idle, "CPU delta");
        check(data.back()[3].empty() && data.back()[5].empty() && data.back()[6] == "1", "bad voltage");
        {
            PowerRecorder duplicate(log, root);
        }
        check(rows(log) == data, "existing log overwritten");
        put(rail / "in2_input", "5000");
        put(hw / "hwmon4/in1_label", "VDD_IN");
        {
            PowerRecorder ambiguous(log + "2", root);
        }
        check(rows(log + "2")[1][3].empty(), "ambiguous channel");
        {
            PowerRecorder absent(log + "3", root / "missing");
        }
        check(rows(log + "3")[1][3].empty(), "missing channel");
        {
            std::atomic<bool> enabled{true};
            PowerRecorder gated(log + "4", root, &enabled);
            std::this_thread::sleep_for(180ms);
            enabled = false;
            std::this_thread::sleep_for(80ms);
            const auto paused = rows(log + "4").size();
            std::this_thread::sleep_for(150ms);
            check(paused > 1 && rows(log + "4").size() == paused, "power rows while paused");
            enabled = true;
            std::this_thread::sleep_for(150ms);
            check(rows(log + "4").size() > paused, "power recording did not resume");
        }
        fs::remove_all(root);
        std::cout << "power recorder OK\n";
    } catch (const std::exception& e) {
        std::cerr << e.what() << " in " << root << '\n';
        return 1;
    }
}
