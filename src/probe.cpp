#include "msp.hpp"
#include <charconv>
#include <iostream>
#include <string_view>

int main(int argc, char** argv) {
    unsigned short port = 5761;
    if (argc > 1) {
        const std::string_view s(argv[1]);
        const auto result = std::from_chars(s.data(), s.data()+s.size(), port);
        if (argc != 2 || result.ec != std::errc{} || result.ptr != s.data()+s.size() || !port) {
            std::cerr << "Usage: fpvd-probe [local TCP port]\n";
            return 2;
        }
    }
    const auto result = fpvd::probeBetaflight(port);
    std::cout << "127.0.0.1:" << port << "  " << result.detail << '\n';
    return result.connected ? 0 : 1;
}
