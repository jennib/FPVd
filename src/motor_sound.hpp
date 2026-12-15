#pragma once
#include "flight.hpp"
#include <span>

namespace fpvd {
struct SoundInput {
    Rotors speeds{}, wake{};
    double volume{};

    // One lock-free message to the sound thread. The simulation never waits
    // for an audio buffer. Each rotor gets 10 speed bits and 4 wake bits.
    std::uint64_t pack() const;
    static SoundInput unpack(std::uint64_t bits);
};

class MotorSound {
    struct Rotor {
        double phase{},speed{},roughness{},rumble{},hiss{},wander{};
    };
    std::array<Rotor,4> rotors{{{.04},{.33},{.71},{.92}}};
    std::uint32_t random=0x472ba531u;
    double gain{};
    double noise();
public:
    static constexpr unsigned rate=48000;
    static constexpr double referenceRpm=27000; // audio assumption, not measured
    static constexpr int blades=3;
    void render(SoundInput input,std::span<float> stereo);
};
}
