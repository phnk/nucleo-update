#pragma once

#include <cstdint>

constexpr std::uint32_t MAGIC = 0x4C525443;


// TODO: make generic at some point
struct Inputs {
    float x1;
    float x2;
    float target;
};

struct ControllerHeader {
    std::uint32_t magic;
    std::uint32_t version;
    std::uint32_t crc;
    const void* end;
    std::uint32_t init_us;
    void (*init)();
    float (*step)(const Inputs& in);
};
