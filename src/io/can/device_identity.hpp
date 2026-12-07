#pragma once
#include <map>
#include <regex>
#include <stdexcept>
#include <string>
#include <sstream>

namespace direct {
// v1.1 exposes identities only through its device listing. Fail closed if its
// format changes instead of treating enumeration order as a persistent identity.
inline std::map<std::string,int> parse_sdk_identities(const std::string& listing) {
    std::map<std::string,int> ids;
    std::istringstream lines(listing);
    const std::regex pattern(R"(Device index:([0-9]+).*S/N:([A-Za-z0-9]+))");
    std::string line;
    while (std::getline(lines,line)) {
        std::smatch match;
        if (!std::regex_search(line,match,pattern)) continue;
        const int index=std::stoi(match[1]);
        for (const auto& entry:ids) if(entry.second==index) throw std::runtime_error("Duplicate SDK device index");
        if(!ids.emplace(match[2],index).second) throw std::runtime_error("Duplicate SDK serial number");
    }
    return ids;
}
}
