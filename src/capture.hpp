#pragma once

#include <array>
#include <cstdint>
#include <iosfwd>
#include <span>
#include <vector>

namespace fpvd {
using Micros = std::int64_t;
using Axes = std::array<int, 8>; // Signed thousandths of full travel.
struct Sample {
    Micros time;
    Axes axes;
    bool operator==(const Sample&) const = default;
};

constexpr std::size_t maxSamples = 600'000;
constexpr Micros maxDuration = 300'000'000;
int normalizeAxis(std::uint32_t raw, unsigned bits, int low, int high);
void writeCapture(std::ostream& out, std::span<const Sample> samples);
std::vector<Sample> readCapture(std::istream& in);

// Consume all due samples, including equal-time HID reports in original order.
std::size_t advance(std::span<const Sample> samples, std::size_t cursor, Micros elapsed);
struct Stats {
    Micros median = 0;
    Micros p99 = 0;
    Micros worst = 0;
};
Stats summarize(std::vector<Micros> values);
}
