#pragma once
#include "motor_sound.hpp"
#include <atomic>
#include <stop_token>

namespace fpvd {
class Audio {
    static_assert(std::atomic<std::uint64_t>::is_always_lock_free);
    std::atomic<std::uint64_t> message{};
    std::atomic<bool> ready{};
    bool stream(std::stop_token stop);
public:
    void publish(SoundInput input) { message.store(input.pack(),std::memory_order_relaxed); }
    bool available() const { return ready.load(std::memory_order_relaxed); }
    void run(std::stop_token stop);
};
}
