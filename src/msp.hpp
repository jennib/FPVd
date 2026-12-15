#pragma once

#include <string>

namespace fpvd {
struct Probe {
    bool connected;
    std::string detail;
};
Probe probeBetaflight(unsigned short port = 5761);
}
