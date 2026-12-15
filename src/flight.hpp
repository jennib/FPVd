#pragma once
#include "capture.hpp"
#include <array>
#include <vector>

namespace fpvd {
// SI units. Right-handed axes: forward, right, down. Ground is z = 0.
struct Vec {
    double x{}, y{}, z{};
    Vec operator+(Vec b) const { return {x+b.x, y+b.y, z+b.z}; }
    Vec operator-(Vec b) const { return {x-b.x, y-b.y, z-b.z}; }
    Vec operator*(double k) const { return {x*k, y*k, z*k}; }
    double dot(Vec b) const { return x*b.x + y*b.y + z*b.z; }
    Vec cross(Vec b) const { return {y*b.z-z*b.y,z*b.x-x*b.z,x*b.y-y*b.x}; }
    double norm() const;
};

struct Attitude {
    double w = 1;
    Vec v{};
    Vec rotate(Vec a) const;
    Vec inverse(Vec a) const { return Attitude{w,v*(-1)}.rotate(a); }
    void advance(Vec bodyRates, double dt);
};

struct Box {
    Vec center, half;
    unsigned color; // RGB
};

struct Gate { double x, y, height; };
inline constexpr double aperture = 2.5;
inline constexpr std::array<Gate,5> gates{{
    {18,0,4.5}, {42,-3,4.5}, {68,3,5.5}, {94,6,4.5}, {122,0,4.5}
}};
const std::vector<Box>& field();

struct Sticks {
    double throttle{}, roll{}, pitch{}, yaw{}; // 0..1 throttle, -1..1 others
    bool assist{}; // training mode: vertical speed and tilt commands
};
using Mapping = std::array<int,4>; // one-based signed HID axis numbers
inline constexpr Mapping defaultMapping{3,1,2,6};
Sticks mapInput(const Axes& values, const Mapping& mapping);

struct Quad {
    static constexpr double dt = 0.001;
    static constexpr double radius = 0.145;
    static constexpr double mass = 0.72;
    static constexpr double gravity = 9.80665;
    static constexpr double peakThrust = 11.5; // per motor at full voltage
    static constexpr double hover = mass*gravity/(4*peakThrust);
    Vec position{0,0,-radius}, velocity{}, rates{};
    Attitude attitude;
    std::array<double,4> motors{}; // normalized shaft speeds
    double voltage = 25.2;
    double collective{};
    int passed{};
    bool crashed{}, grounded = true;
    void step(Sticks sticks);
};
}
