// 计算文件 SHA-256，并校验模型文件身份。
#include "file_identity.hpp"
#include <cerrno>
#include <filesystem>
#include <stdexcept>
#include <algorithm>
#include <sys/wait.h>
#include <unistd.h>

namespace direct::control {
std::string sha256_file(const std::string& path) {
    const auto resolved = std::filesystem::canonical(path).string();
    int descriptors[2];
    if (pipe(descriptors) != 0)
        throw std::runtime_error("Cannot create checksum pipe");
    const auto child = fork();
    if (child == 0) {
        if (dup2(descriptors[1], STDOUT_FILENO) < 0)
            _exit(127);
        close(descriptors[0]);
        close(descriptors[1]);
        execlp("sha256sum", "sha256sum", "--", resolved.c_str(), nullptr);
        _exit(127);
    }
    close(descriptors[1]);
    if (child < 0) {
        close(descriptors[0]);
        throw std::runtime_error("Cannot launch checksum");
    }
    std::string output;
    char bytes[512];
    for (;;) {
        const auto count = read(descriptors[0], bytes, sizeof(bytes));
        if (count > 0)
            output.append(bytes, std::size_t(count));
        else if (count < 0 && errno == EINTR)
            continue;
        else
            break;
    }
    close(descriptors[0]);
    int status = 0;
    while (waitpid(child, &status, 0) < 0) {
        if (errno != EINTR)
            throw std::runtime_error("Checksum child wait failed");
    }
    if (!WIFEXITED(status) || WEXITSTATUS(status) != 0 || output.size() < 64)
        throw std::runtime_error("Checksum failed: " + resolved);
    return output.substr(0, 64);
}

void verify_sha256(const std::string& path, const std::string& expected) {
    if (expected.size() != 64 || expected.find_first_not_of("0123456789abcdef") != std::string::npos)
        throw std::invalid_argument("SHA-256 must be 64 lowercase hexadecimal characters");
    if (sha256_file(path) != expected)
        throw std::runtime_error("SHA-256 mismatch: " + path);
}
}
