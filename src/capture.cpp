#include "capture.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <istream>
#include <ostream>
#include <stdexcept>
#include <string>
#include <string_view>

namespace fpvd {
int normalizeAxis(std::uint32_t raw, unsigned bits, int low, int high) {
    if (bits == 0 || bits > 32 || low >= high) return 0;
    const auto range = std::int64_t{1} << bits;
    auto value = static_cast<std::int64_t>(raw) & (range - 1);
    if (low < 0 && value >= range / 2) value -= range;
    const auto fraction = static_cast<double>(value - low) / (double(high) - low);
    return static_cast<int>(std::lround(std::clamp(fraction, 0., 1.) * 2000 - 1000));
}

constexpr std::string_view header = "time_us,x,y,z,rx,ry,rz,slider,dial";

void writeCapture(std::ostream& out, std::span<const Sample> samples) {
    out << header << '\n';
    for (const auto& s : samples) {
        out << s.time;
        for (int v : s.axes) out << ',' << v;
        out << '\n';
    }
    if (!out) throw std::runtime_error("Unable to write capture");
}

static Micros takeNumber(std::string_view& line, bool last) {
    const auto end = line.find(',');
    const auto field = line.substr(0, end);
    Micros v{};
    const auto parsed = std::from_chars(field.data(), field.data()+field.size(), v);
    if (last != (end == line.npos) || parsed.ec != std::errc{} ||
        parsed.ptr != field.data()+field.size())
        throw std::runtime_error("Invalid capture row");
    if (!last) line.remove_prefix(end + 1);
    return v;
}

std::vector<Sample> readCapture(std::istream& in) {
    std::vector<Sample> data;
    std::string line;
    auto nextLine = [&] {
        if (!std::getline(in, line)) return false;
        if (line.ends_with('\r')) line.pop_back();
        return true;
    };
    if (!nextLine() || line != header) throw std::runtime_error("Invalid capture header");
    while (nextLine()) {
        std::string_view rest(line);
        const auto t = takeNumber(rest, false);
        if (data.size() >= maxSamples || t < 0 || t > maxDuration ||
            (data.empty() ? t != 0 : t < data.back().time))
            throw std::runtime_error("Invalid capture time or length");
        Sample s{t, {}};
        for (std::size_t i=0; i<s.axes.size(); ++i) {
            const auto value = takeNumber(rest, i+1 == s.axes.size());
            if (value < -1000 || value > 1000) throw std::runtime_error("Invalid axis");
            s.axes[i] = static_cast<int>(value);
        }
        data.push_back(s);
    }
    if (!in.eof() || data.empty()) throw std::runtime_error("Empty or incomplete capture");
    return data;
}

std::size_t advance(std::span<const Sample> samples, std::size_t cursor, Micros elapsed) {
    while (cursor < samples.size() && samples[cursor].time <= elapsed) ++cursor;
    return cursor;
}

Stats summarize(std::vector<Micros> values) {
    if (values.empty()) return {};
    std::sort(values.begin(), values.end());
    const auto n = values.size();
    return {values[(n-1)/2], values[(99*n+99)/100-1], values.back()};
}
}
