#pragma once
#include <string>

namespace direct::control {
// 计算 path 指向文件的 SHA-256 十六进制摘要。
std::string sha256_file(const std::string& path);
// 比较文件摘要与 expected，不匹配或读取失败时抛出异常。
void verify_sha256(const std::string& path, const std::string& expected);
}
