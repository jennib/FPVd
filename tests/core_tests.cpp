#include "capture.hpp"
#include <iostream>
#include <sstream>
#include <stdexcept>

using namespace fpvd;

static void check(bool ok, const char* label) {
    if (!ok) throw std::runtime_error(label);
}

int main() {
    check(normalizeAxis(0, 16, 0, 65535) == -1000, "axis minimum");
    check(normalizeAxis(65535, 16, 0, 65535) == 1000, "axis maximum");
    check(normalizeAxis(0x800, 12, -2048, 2047) == -1000, "sign extension");
    check(normalizeAxis(0, 12, -2048, 2047) == 0, "center");
    check(normalizeAxis(20, 8, 0, 10) == 1000, "clamp");
    const std::vector<Sample> samples{{0, {}}, {512, {-1000, 10}},
                                      {512, {1000}}, {999, {0, 10}}};
    std::stringstream file;
    writeCapture(file, samples);
    check(readCapture(file) == samples, "round trip");
    check(fpvd::advance(samples, 0, 0) == 1, "initial");
    check(fpvd::advance(samples, 1, 511) == 1, "early");
    check(fpvd::advance(samples, 1, 512) == 3, "same timestamp");
    check(fpvd::advance(samples, 0, 1200) == samples.size(), "late frame");
    for (auto bad : {"oops", "0,,,,,,,,", "0,0,0,0,0,0,0,0,0,1",
                     "1000,1,0,0,0,0,0,0,1001", "998,0,0,0,0,0,0,0,0",
                     "300000001,0,0,0,0,0,0,0,0"}) {
        std::istringstream input(file.str() + bad);
        try { readCapture(input); }
        catch (const std::runtime_error&) { continue; }
        throw std::runtime_error("accepted bad capture");
    }
    std::vector<Micros> timing;
    for (int i=100; i>0; --i) timing.push_back(i);
    const auto stats = summarize(timing);
    check(stats.median == 50 && stats.p99 == 99 && stats.worst == 100, "nearest rank");
    std::cout << "Capture, replay, axis and timing tests passed\n";
}
