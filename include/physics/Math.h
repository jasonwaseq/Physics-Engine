#pragma once

#include <cmath>
#include <cfloat>

namespace physics {

struct Vec2 {
    float x = 0.0f;
    float y = 0.0f;

    constexpr Vec2() = default;
    constexpr Vec2(float xIn, float yIn) : x(xIn), y(yIn) {}

    constexpr Vec2 operator+(const Vec2& rhs) const { return Vec2{x + rhs.x, y + rhs.y}; }
    constexpr Vec2 operator-(const Vec2& rhs) const { return Vec2{x - rhs.x, y - rhs.y}; }
    constexpr Vec2 operator-() const { return Vec2{-x, -y}; }
    constexpr Vec2 operator*(float s) const { return Vec2{x * s, y * s}; }
    constexpr Vec2 operator/(float s) const { return Vec2{x / s, y / s}; }

    constexpr Vec2& operator+=(const Vec2& rhs) { x += rhs.x; y += rhs.y; return *this; }
    constexpr Vec2& operator-=(const Vec2& rhs) { x -= rhs.x; y -= rhs.y; return *this; }
    constexpr Vec2& operator*=(float s) { x *= s; y *= s; return *this; }
    constexpr Vec2& operator/=(float s) { x /= s; y /= s; return *this; }
};

inline constexpr Vec2 operator*(float s, const Vec2& v) { return Vec2{v.x * s, v.y * s}; }

inline constexpr float Dot(const Vec2& a, const Vec2& b) { return a.x * b.x + a.y * b.y; }
inline constexpr float Cross(const Vec2& a, const Vec2& b) { return a.x * b.y - a.y * b.x; }
inline constexpr Vec2 Cross(float s, const Vec2& v) { return Vec2{-s * v.y, s * v.x}; }
inline constexpr Vec2 Cross(const Vec2& v, float s) { return Vec2{s * v.y, -s * v.x}; }
inline constexpr Vec2 Perp(const Vec2& v) { return Vec2{-v.y, v.x}; }

inline float LengthSq(const Vec2& v) { return Dot(v, v); }
inline float Length(const Vec2& v) { return std::sqrt(LengthSq(v)); }

inline Vec2 Normalize(const Vec2& v) {
    float len = Length(v);
    if (len <= FLT_EPSILON) {
        return Vec2{0.0f, 0.0f};
    }
    return v / len;
}

struct Rot {
    float c = 1.0f;
    float s = 0.0f;

    static Rot FromAngle(float radians) {
        return Rot{std::cos(radians), std::sin(radians)};
    }

    Vec2 Rotate(const Vec2& v) const {
        return Vec2{c * v.x - s * v.y, s * v.x + c * v.y};
    }

    Vec2 Unrotate(const Vec2& v) const {
        return Vec2{c * v.x + s * v.y, -s * v.x + c * v.y};
    }
};

} // namespace physics
