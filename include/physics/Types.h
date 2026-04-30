#pragma once

#include <cstdint>

namespace physics {

enum class BodyType : uint8_t {
    Static = 0,
    Dynamic = 1,
    Kinematic = 2
};

struct BodyHandle {
    uint32_t index = UINT32_MAX;
    uint32_t generation = 0;

    constexpr bool IsValid() const { return index != UINT32_MAX; }
};

} // namespace physics
