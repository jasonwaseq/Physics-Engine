#pragma once

#include "physics/Math.h"

namespace physics {

struct Aabb {
    Vec2 min{0.0f, 0.0f};
    Vec2 max{0.0f, 0.0f};

    constexpr Vec2 Center() const { return Vec2{(min.x + max.x) * 0.5f, (min.y + max.y) * 0.5f}; }
    constexpr Vec2 HalfExtents() const { return Vec2{(max.x - min.x) * 0.5f, (max.y - min.y) * 0.5f}; }

    bool Overlaps(const Aabb& other) const {
        if (max.x < other.min.x || min.x > other.max.x) return false;
        if (max.y < other.min.y || min.y > other.max.y) return false;
        return true;
    }

    void Expand(float amount) {
        min.x -= amount;
        min.y -= amount;
        max.x += amount;
        max.y += amount;
    }

    static Aabb Merge(const Aabb& a, const Aabb& b) {
        return Aabb{
            Vec2{std::fmin(a.min.x, b.min.x), std::fmin(a.min.y, b.min.y)},
            Vec2{std::fmax(a.max.x, b.max.x), std::fmax(a.max.y, b.max.y)}
        };
    }

    float Perimeter() const {
        float wx = max.x - min.x;
        float wy = max.y - min.y;
        return 2.0f * (wx + wy);
    }
};

} // namespace physics
