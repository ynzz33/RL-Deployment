#pragma once
#include <string>

namespace direct::control {
std::string sha256_file(const std::string& path);
void verify_sha256(const std::string& path,const std::string& expected);
}
