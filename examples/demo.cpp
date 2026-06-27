// Physics Engine - Interactive Showcase Demo
//
// A single-scene visual demonstration of the engine's capabilities:
//   * Stable box stacking (pyramid + tower) via two-point contact manifolds
//   * Mixed circle / box collision and friction (inclined ramps)
//   * Distance-joint pendulum and a multi-link hanging chain
//   * Continuous collision detection with a high-speed bullet
//   * Live broadphase (BVH), AABB and contact visualisation
//
// Controls are listed in the on-screen HUD.

#include <SDL.h>
#include <SDL_opengl.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include "physics/PhysicsWorld.h"

namespace {

using physics::Aabb;
using physics::BodyDef;
using physics::BodyHandle;
using physics::BodyType;
using physics::ContactManifold;
using physics::PhysicsWorld;
using physics::Rot;
using physics::Shape;
using physics::ShapeType;
using physics::StepConfig;
using physics::Vec2;

constexpr int kWindowWidth = 1280;
constexpr int kWindowHeight = 720;

// World view (matches the 16:9 window aspect to avoid distortion).
constexpr float kViewHalfHeight = 11.0f;
constexpr float kViewCenterY = 9.0f;
constexpr float kViewHalfWidth = kViewHalfHeight * (float(kWindowWidth) / float(kWindowHeight));

constexpr float kViewLeft = -kViewHalfWidth;
constexpr float kViewRight = kViewHalfWidth;
constexpr float kViewBottom = kViewCenterY - kViewHalfHeight;
constexpr float kViewTop = kViewCenterY + kViewHalfHeight;

constexpr float kTwoPi = 6.28318530718f;

struct Color {
    float r = 1.0f;
    float g = 1.0f;
    float b = 1.0f;
};

struct RenderOptions {
    bool drawAabbs = false;
    bool drawBvh = false;
    bool drawContacts = true;
    bool drawFilled = true;
    bool paused = false;
};

// A nice warm/cool palette cycled for dynamic bodies.
const std::array<Color, 8> kPalette = {{
    {0.95f, 0.45f, 0.30f}, // coral
    {0.98f, 0.74f, 0.28f}, // amber
    {0.40f, 0.80f, 0.55f}, // mint
    {0.36f, 0.62f, 0.92f}, // sky
    {0.69f, 0.49f, 0.92f}, // violet
    {0.94f, 0.55f, 0.74f}, // pink
    {0.50f, 0.84f, 0.83f}, // teal
    {0.86f, 0.84f, 0.42f}, // chartreuse
}};

// -------------------------------------------------------------------------
// Scene state. Colours run parallel to body indices (the world is rebuilt on
// reset, so indices restart from zero and stay aligned).
// -------------------------------------------------------------------------
struct Scene {
    PhysicsWorld world;
    std::vector<Color> colors;
    BodyHandle bullet{};
    bool hasBullet = false;
    int spawnCounter = 0;
};

Color BodyColor(const Scene& scene, uint32_t index) {
    if (index < scene.colors.size()) {
        return scene.colors[index];
    }
    return Color{0.8f, 0.8f, 0.85f};
}

BodyHandle AddBody(Scene& scene, const BodyDef& def, Color color) {
    BodyHandle handle = scene.world.CreateBody(def);
    if (handle.index >= scene.colors.size()) {
        scene.colors.resize(handle.index + 1, Color{0.8f, 0.8f, 0.85f});
    }
    scene.colors[handle.index] = color;
    return handle;
}

BodyHandle AddBox(Scene& scene, Vec2 position, Vec2 halfExtents, BodyType type, Color color, float rotation = 0.0f) {
    BodyDef def;
    def.type = type;
    def.position = position;
    def.rotation = rotation;
    def.shape.type = ShapeType::Box;
    def.shape.halfExtents = halfExtents;
    return AddBody(scene, def, color);
}

BodyHandle AddCircle(Scene& scene, Vec2 position, float radius, BodyType type, Color color) {
    BodyDef def;
    def.type = type;
    def.position = position;
    def.shape.type = ShapeType::Circle;
    def.shape.radius = radius;
    return AddBody(scene, def, color);
}

void FireBullet(Scene& scene) {
    BodyDef def;
    def.type = BodyType::Dynamic;
    def.position = Vec2{kViewLeft + 1.0f, 1.4f};
    def.mass = 6.0f;
    def.shape.type = ShapeType::Circle;
    def.shape.radius = 0.28f;
    def.linearVelocity = Vec2{60.0f, 0.0f};
    scene.bullet = AddBody(scene, def, Color{1.0f, 0.25f, 0.25f});
    scene.hasBullet = true;
}

void BuildScene(Scene& scene) {
    scene.world = PhysicsWorld{};
    scene.colors.clear();
    scene.hasBullet = false;
    scene.spawnCounter = 0;

    const Color kStatic{0.30f, 0.33f, 0.40f};

    // Ground spanning the full view; top surface sits at y = 0.
    AddBox(scene, Vec2{0.0f, -1.0f}, Vec2{kViewHalfWidth, 1.0f}, BodyType::Static, kStatic);

    // Inclined friction ramps on each side.
    AddBox(scene, Vec2{-13.5f, 2.2f}, Vec2{4.0f, 0.3f}, BodyType::Static, kStatic, 0.42f);
    AddBox(scene, Vec2{13.5f, 2.2f}, Vec2{4.0f, 0.3f}, BodyType::Static, kStatic, -0.42f);

    // Bodies sliding/rolling down the ramps.
    AddBox(scene, Vec2{-15.5f, 5.5f}, Vec2{0.45f, 0.45f}, BodyType::Dynamic, kPalette[0]);
    AddCircle(scene, Vec2{15.5f, 5.5f}, 0.5f, BodyType::Dynamic, kPalette[3]);

    // Central pyramid (stable stacking showcase).
    const float box = 0.55f;
    const float gap = 0.04f;
    const float pitch = box * 2.0f + gap;
    const int baseCount = 6;
    const float pyramidCenterX = -3.5f;
    for (int row = 0; row < baseCount; ++row) {
        int count = baseCount - row;
        float y = box + 0.02f + row * pitch;
        float startX = pyramidCenterX - (count - 1) * 0.5f * pitch;
        for (int i = 0; i < count; ++i) {
            float x = startX + i * pitch;
            Color c = kPalette[(row + i) % kPalette.size()];
            AddBox(scene, Vec2{x, y}, Vec2{box, box}, BodyType::Dynamic, c);
        }
    }

    // A tall tower on the right.
    const float towerX = 6.5f;
    for (int i = 0; i < 7; ++i) {
        Color c = kPalette[(i + 2) % kPalette.size()];
        AddBox(scene, Vec2{towerX, box + 0.02f + i * pitch}, Vec2{box, box}, BodyType::Dynamic, c);
    }

    // A column of circles dropping into the centre.
    for (int i = 0; i < 6; ++i) {
        Color c = kPalette[(i + 4) % kPalette.size()];
        AddCircle(scene, Vec2{1.5f + 0.05f * i, 6.0f + i * 1.3f}, 0.45f, BodyType::Dynamic, c);
    }

    // Distance-joint pendulum (top-left).
    Vec2 anchorPos{-9.0f, 18.5f};
    BodyHandle anchor = AddCircle(scene, anchorPos, 0.18f, BodyType::Static, kStatic);
    BodyHandle bob = AddBox(scene, Vec2{-12.5f, 16.0f}, Vec2{0.55f, 0.55f}, BodyType::Dynamic, kPalette[5]);
    scene.world.CreateDistanceJoint(anchor, bob, 4.0f, 0.9f, 0.15f);

    // Multi-link hanging chain (top-right) demonstrating chained joints.
    Vec2 chainAnchorPos{9.0f, 18.5f};
    BodyHandle prev = AddCircle(scene, chainAnchorPos, 0.16f, BodyType::Static, kStatic);
    for (int i = 0; i < 6; ++i) {
        Vec2 pos{9.0f + (i + 1) * 1.1f, 18.5f};
        BodyHandle link = AddBox(scene, pos, Vec2{0.42f, 0.18f}, BodyType::Dynamic, kPalette[6]);
        scene.world.CreateDistanceJoint(prev, link, 1.1f, 0.95f, 0.1f);
        prev = link;
    }

    FireBullet(scene);
}

// -------------------------------------------------------------------------
// Rendering helpers (immediate-mode OpenGL 2.1).
// -------------------------------------------------------------------------
void SetColor(const Color& c, float a = 1.0f) { glColor4f(c.r, c.g, c.b, a); }

void FillCircle(const Vec2& center, float radius) {
    constexpr int kSegments = 28;
    glBegin(GL_TRIANGLE_FAN);
    glVertex2f(center.x, center.y);
    for (int i = 0; i <= kSegments; ++i) {
        float t = (float(i) / kSegments) * kTwoPi;
        glVertex2f(center.x + std::cos(t) * radius, center.y + std::sin(t) * radius);
    }
    glEnd();
}

void StrokeCircle(const Vec2& center, float radius, float angle) {
    constexpr int kSegments = 28;
    glBegin(GL_LINE_LOOP);
    for (int i = 0; i < kSegments; ++i) {
        float t = (float(i) / kSegments) * kTwoPi;
        glVertex2f(center.x + std::cos(t) * radius, center.y + std::sin(t) * radius);
    }
    glEnd();
    // Orientation spoke so rolling is visible.
    glBegin(GL_LINES);
    glVertex2f(center.x, center.y);
    glVertex2f(center.x + std::cos(angle) * radius, center.y + std::sin(angle) * radius);
    glEnd();
}

void BoxCorners(const Vec2& center, const Vec2& he, float rotation, Vec2 out[4]) {
    Rot rot = Rot::FromAngle(rotation);
    const Vec2 local[4] = {
        Vec2{-he.x, -he.y}, Vec2{he.x, -he.y}, Vec2{he.x, he.y}, Vec2{-he.x, he.y}};
    for (int i = 0; i < 4; ++i) {
        out[i] = center + rot.Rotate(local[i]);
    }
}

void FillBox(const Vec2& center, const Vec2& he, float rotation) {
    Vec2 c[4];
    BoxCorners(center, he, rotation, c);
    glBegin(GL_TRIANGLE_FAN);
    for (const Vec2& v : c) glVertex2f(v.x, v.y);
    glEnd();
}

void StrokeBox(const Vec2& center, const Vec2& he, float rotation) {
    Vec2 c[4];
    BoxCorners(center, he, rotation, c);
    glBegin(GL_LINE_LOOP);
    for (const Vec2& v : c) glVertex2f(v.x, v.y);
    glEnd();
}

void StrokeAabb(const Aabb& aabb) {
    glBegin(GL_LINE_LOOP);
    glVertex2f(aabb.min.x, aabb.min.y);
    glVertex2f(aabb.max.x, aabb.min.y);
    glVertex2f(aabb.max.x, aabb.max.y);
    glVertex2f(aabb.min.x, aabb.max.y);
    glEnd();
}

// -------------------------------------------------------------------------
// Minimal 3x5 bitmap font for the HUD (screen-space overlay).
// Each glyph is five rows; the low three bits of each row are the pixels,
// most-significant bit on the left.
// -------------------------------------------------------------------------
const uint8_t* Glyph(char ch) {
    static const uint8_t kUnknown[5] = {0b111, 0b101, 0b101, 0b101, 0b111};
    switch (ch) {
        case ' ': { static const uint8_t g[5] = {0, 0, 0, 0, 0}; return g; }
        case '0': { static const uint8_t g[5] = {0b111,0b101,0b101,0b101,0b111}; return g; }
        case '1': { static const uint8_t g[5] = {0b010,0b110,0b010,0b010,0b111}; return g; }
        case '2': { static const uint8_t g[5] = {0b111,0b001,0b111,0b100,0b111}; return g; }
        case '3': { static const uint8_t g[5] = {0b111,0b001,0b111,0b001,0b111}; return g; }
        case '4': { static const uint8_t g[5] = {0b101,0b101,0b111,0b001,0b001}; return g; }
        case '5': { static const uint8_t g[5] = {0b111,0b100,0b111,0b001,0b111}; return g; }
        case '6': { static const uint8_t g[5] = {0b111,0b100,0b111,0b101,0b111}; return g; }
        case '7': { static const uint8_t g[5] = {0b111,0b001,0b010,0b010,0b010}; return g; }
        case '8': { static const uint8_t g[5] = {0b111,0b101,0b111,0b101,0b111}; return g; }
        case '9': { static const uint8_t g[5] = {0b111,0b101,0b111,0b001,0b111}; return g; }
        case 'A': { static const uint8_t g[5] = {0b111,0b101,0b111,0b101,0b101}; return g; }
        case 'B': { static const uint8_t g[5] = {0b110,0b101,0b110,0b101,0b110}; return g; }
        case 'C': { static const uint8_t g[5] = {0b111,0b100,0b100,0b100,0b111}; return g; }
        case 'D': { static const uint8_t g[5] = {0b110,0b101,0b101,0b101,0b110}; return g; }
        case 'E': { static const uint8_t g[5] = {0b111,0b100,0b110,0b100,0b111}; return g; }
        case 'F': { static const uint8_t g[5] = {0b111,0b100,0b110,0b100,0b100}; return g; }
        case 'G': { static const uint8_t g[5] = {0b111,0b100,0b101,0b101,0b111}; return g; }
        case 'H': { static const uint8_t g[5] = {0b101,0b101,0b111,0b101,0b101}; return g; }
        case 'I': { static const uint8_t g[5] = {0b111,0b010,0b010,0b010,0b111}; return g; }
        case 'J': { static const uint8_t g[5] = {0b001,0b001,0b001,0b101,0b111}; return g; }
        case 'K': { static const uint8_t g[5] = {0b101,0b101,0b110,0b101,0b101}; return g; }
        case 'L': { static const uint8_t g[5] = {0b100,0b100,0b100,0b100,0b111}; return g; }
        case 'M': { static const uint8_t g[5] = {0b101,0b111,0b111,0b101,0b101}; return g; }
        case 'N': { static const uint8_t g[5] = {0b101,0b111,0b111,0b111,0b101}; return g; }
        case 'O': { static const uint8_t g[5] = {0b111,0b101,0b101,0b101,0b111}; return g; }
        case 'P': { static const uint8_t g[5] = {0b111,0b101,0b111,0b100,0b100}; return g; }
        case 'Q': { static const uint8_t g[5] = {0b111,0b101,0b101,0b111,0b011}; return g; }
        case 'R': { static const uint8_t g[5] = {0b111,0b101,0b110,0b101,0b101}; return g; }
        case 'S': { static const uint8_t g[5] = {0b111,0b100,0b111,0b001,0b111}; return g; }
        case 'T': { static const uint8_t g[5] = {0b111,0b010,0b010,0b010,0b010}; return g; }
        case 'U': { static const uint8_t g[5] = {0b101,0b101,0b101,0b101,0b111}; return g; }
        case 'V': { static const uint8_t g[5] = {0b101,0b101,0b101,0b101,0b010}; return g; }
        case 'W': { static const uint8_t g[5] = {0b101,0b101,0b111,0b111,0b101}; return g; }
        case 'X': { static const uint8_t g[5] = {0b101,0b101,0b010,0b101,0b101}; return g; }
        case 'Y': { static const uint8_t g[5] = {0b101,0b101,0b010,0b010,0b010}; return g; }
        case 'Z': { static const uint8_t g[5] = {0b111,0b001,0b010,0b100,0b111}; return g; }
        case '.': { static const uint8_t g[5] = {0,0,0,0,0b010}; return g; }
        case ',': { static const uint8_t g[5] = {0,0,0,0b010,0b100}; return g; }
        case ':': { static const uint8_t g[5] = {0,0b010,0,0b010,0}; return g; }
        case '-': { static const uint8_t g[5] = {0,0,0b111,0,0}; return g; }
        case '+': { static const uint8_t g[5] = {0,0b010,0b111,0b010,0}; return g; }
        case '/': { static const uint8_t g[5] = {0b001,0b001,0b010,0b100,0b100}; return g; }
        case '%': { static const uint8_t g[5] = {0b101,0b001,0b010,0b100,0b101}; return g; }
        case '(': { static const uint8_t g[5] = {0b001,0b010,0b010,0b010,0b001}; return g; }
        case ')': { static const uint8_t g[5] = {0b100,0b010,0b010,0b010,0b100}; return g; }
        case '!': { static const uint8_t g[5] = {0b010,0b010,0b010,0,0b010}; return g; }
        case '=': { static const uint8_t g[5] = {0,0b111,0,0b111,0}; return g; }
        default: return kUnknown;
    }
}

// Draws screen-space text. (x, y) is the top-left in pixels; pixel size scales
// the glyph. Assumes an orthographic pixel projection is already active.
void DrawText(const std::string& text, float x, float y, float pixel, const Color& color) {
    SetColor(color);
    float cursorX = x;
    glBegin(GL_QUADS);
    for (char raw : text) {
        char ch = (raw >= 'a' && raw <= 'z') ? char(raw - 'a' + 'A') : raw;
        const uint8_t* glyph = Glyph(ch);
        for (int row = 0; row < 5; ++row) {
            for (int col = 0; col < 3; ++col) {
                if (glyph[row] & (1 << (2 - col))) {
                    float px = cursorX + col * pixel;
                    float py = y + row * pixel;
                    glVertex2f(px, py);
                    glVertex2f(px + pixel, py);
                    glVertex2f(px + pixel, py + pixel);
                    glVertex2f(px, py + pixel);
                }
            }
        }
        cursorX += 4.0f * pixel; // 3px glyph + 1px spacing
    }
    glEnd();
}

void DrawTextOutlined(const std::string& text, float x, float y, float pixel) {
    DrawText(text, x + 1.0f, y + 1.0f, pixel, Color{0.0f, 0.0f, 0.0f});
    DrawText(text, x, y, pixel, Color{0.92f, 0.94f, 1.0f});
}

void BeginWorldProjection() {
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glOrtho(kViewLeft, kViewRight, kViewBottom, kViewTop, -1.0, 1.0);
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
}

void BeginScreenProjection() {
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    // Top-left origin, y grows downward.
    glOrtho(0.0, kWindowWidth, kWindowHeight, 0.0, -1.0, 1.0);
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
}

Vec2 ScreenToWorld(int sx, int sy) {
    float u = float(sx) / float(kWindowWidth);
    float v = float(sy) / float(kWindowHeight);
    float wx = kViewLeft + u * (kViewRight - kViewLeft);
    float wy = kViewTop - v * (kViewTop - kViewBottom);
    return Vec2{wx, wy};
}

void RenderBodies(const Scene& scene, const RenderOptions& options) {
    const physics::BodyStorage& bodies = scene.world.Bodies();
    const size_t count = bodies.Size();

    for (size_t i = 0; i < count; ++i) {
        uint32_t idx = static_cast<uint32_t>(i);
        if (!bodies.IsAliveIndex(idx)) continue;

        const Shape& shape = bodies.ShapeAt(idx);
        Vec2 pos = bodies.Position(idx);
        float rot = bodies.Rotation(idx);
        Color color = BodyColor(scene, idx);
        bool isStatic = bodies.Type(idx) == BodyType::Static;

        if (shape.type == ShapeType::Circle) {
            Vec2 center = pos + shape.localCenter;
            if (options.drawFilled) {
                SetColor(color, isStatic ? 0.55f : 0.92f);
                FillCircle(center, shape.radius);
            }
            SetColor(Color{color.r * 0.45f + 0.1f, color.g * 0.45f + 0.1f, color.b * 0.45f + 0.1f});
            StrokeCircle(center, shape.radius, rot);
        } else if (shape.type == ShapeType::Box) {
            Vec2 center = pos + Rot::FromAngle(rot).Rotate(shape.localCenter);
            if (options.drawFilled) {
                SetColor(color, isStatic ? 0.55f : 0.92f);
                FillBox(center, shape.halfExtents, rot);
            }
            SetColor(Color{color.r * 0.45f + 0.1f, color.g * 0.45f + 0.1f, color.b * 0.45f + 0.1f});
            StrokeBox(center, shape.halfExtents, rot);
        }
    }
}

size_t RenderContacts(const Scene& scene) {
    size_t points = 0;
    SetColor(Color{1.0f, 0.85f, 0.2f});
    for (const ContactManifold& contact : scene.world.Contacts()) {
        for (int p = 0; p < contact.pointCount; ++p) {
            Vec2 pos = contact.points[p].position;
            float s = 0.07f;
            glBegin(GL_QUADS);
            glVertex2f(pos.x - s, pos.y - s);
            glVertex2f(pos.x + s, pos.y - s);
            glVertex2f(pos.x + s, pos.y + s);
            glVertex2f(pos.x - s, pos.y + s);
            glEnd();
            ++points;
        }
        if (contact.pointCount > 0) {
            Vec2 start = contact.points[0].position;
            Vec2 end = start + contact.normal * 0.6f;
            glBegin(GL_LINES);
            glVertex2f(start.x, start.y);
            glVertex2f(end.x, end.y);
            glEnd();
        }
    }
    return points;
}

size_t CountAliveBodies(const Scene& scene) {
    const physics::BodyStorage& bodies = scene.world.Bodies();
    size_t alive = 0;
    for (size_t i = 0; i < bodies.Size(); ++i) {
        if (bodies.IsAliveIndex(static_cast<uint32_t>(i))) ++alive;
    }
    return alive;
}

std::string OnOff(bool value) { return value ? "ON" : "OFF"; }

// Renders one full frame (world + HUD) into the current framebuffer.
void RenderFrame(const Scene& scene, const RenderOptions& options, float fps) {
    glViewport(0, 0, kWindowWidth, kWindowHeight);
    glClearColor(0.06f, 0.07f, 0.10f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT);

    BeginWorldProjection();
    RenderBodies(scene, options);

    if (options.drawAabbs) {
        const physics::BodyStorage& bodies = scene.world.Bodies();
        SetColor(Color{0.2f, 0.8f, 0.45f}, 0.8f);
        for (size_t i = 0; i < bodies.Size(); ++i) {
            if (bodies.IsAliveIndex(static_cast<uint32_t>(i))) {
                StrokeAabb(bodies.Bounds(static_cast<uint32_t>(i)));
            }
        }
    }

    if (options.drawBvh) {
        std::vector<physics::Bvh::DebugNode> nodes;
        scene.world.GetBroadphaseDebugNodes(nodes);
        SetColor(Color{0.3f, 0.55f, 1.0f}, 0.5f);
        for (const physics::Bvh::DebugNode& node : nodes) {
            if (!node.isLeaf) StrokeAabb(node.bounds);
        }
    }

    size_t contactPoints = 0;
    if (options.drawContacts) {
        contactPoints = RenderContacts(scene);
    } else {
        for (const ContactManifold& c : scene.world.Contacts()) contactPoints += c.pointCount;
    }

    BeginScreenProjection();

    SetColor(Color{0.0f, 0.0f, 0.0f}, 0.45f);
    glBegin(GL_QUADS);
    glVertex2f(12.0f, 12.0f);
    glVertex2f(360.0f, 12.0f);
    glVertex2f(360.0f, 196.0f);
    glVertex2f(12.0f, 196.0f);
    glEnd();

    DrawTextOutlined("PHYSICS ENGINE SHOWCASE", 24.0f, 22.0f, 3.0f);

    char line[96];
    std::snprintf(line, sizeof(line), "FPS %d   BODIES %zu", int(fps + 0.5f), CountAliveBodies(scene));
    DrawText(line, 24.0f, 48.0f, 2.0f, Color{0.7f, 0.95f, 0.8f});

    std::snprintf(line, sizeof(line), "CONTACTS %zu   PTS %zu", scene.world.Contacts().size(), contactPoints);
    DrawText(line, 24.0f, 64.0f, 2.0f, Color{0.7f, 0.95f, 0.8f});

    DrawText("CLICK SPAWN BOX   RIGHTCLICK CIRCLE", 24.0f, 88.0f, 2.0f, Color{0.85f, 0.85f, 0.9f});
    DrawText("B FIRE BULLET   R RESET   SPACE PAUSE", 24.0f, 104.0f, 2.0f, Color{0.85f, 0.85f, 0.9f});

    std::snprintf(line, sizeof(line), "1 AABB %s   2 BVH %s",
                  OnOff(options.drawAabbs).c_str(), OnOff(options.drawBvh).c_str());
    DrawText(line, 24.0f, 128.0f, 2.0f, Color{0.8f, 0.85f, 1.0f});
    std::snprintf(line, sizeof(line), "3 CONTACTS %s   4 FILL %s",
                  OnOff(options.drawContacts).c_str(), OnOff(options.drawFilled).c_str());
    DrawText(line, 24.0f, 144.0f, 2.0f, Color{0.8f, 0.85f, 1.0f});

    if (options.paused) {
        DrawText("PAUSED", 24.0f, 168.0f, 2.5f, Color{1.0f, 0.6f, 0.3f});
    } else {
        DrawText("STACKING  JOINTS  CCD  FRICTION", 24.0f, 168.0f, 2.0f, Color{0.6f, 0.75f, 0.95f});
    }
}

// Writes the current framebuffer to a 24-bit BMP. Returns true on success.
bool SaveScreenshotBmp(const std::string& path) {
    const int w = kWindowWidth;
    const int h = kWindowHeight;
    std::vector<uint8_t> pixels(static_cast<size_t>(w) * h * 3);
    glPixelStorei(GL_PACK_ALIGNMENT, 1);
    glReadPixels(0, 0, w, h, GL_RGB, GL_UNSIGNED_BYTE, pixels.data());

    const int rowSize = w * 3; // multiple of 4 for 1280 width
    const int imageSize = rowSize * h;
    const int fileSize = 54 + imageSize;

    std::vector<uint8_t> header(54, 0);
    header[0] = 'B'; header[1] = 'M';
    header[2] = uint8_t(fileSize); header[3] = uint8_t(fileSize >> 8);
    header[4] = uint8_t(fileSize >> 16); header[5] = uint8_t(fileSize >> 24);
    header[10] = 54;
    header[14] = 40;
    header[18] = uint8_t(w); header[19] = uint8_t(w >> 8);
    header[20] = uint8_t(w >> 16); header[21] = uint8_t(w >> 24);
    header[22] = uint8_t(h); header[23] = uint8_t(h >> 8);
    header[24] = uint8_t(h >> 16); header[25] = uint8_t(h >> 24);
    header[26] = 1;   // planes
    header[28] = 24;  // bpp
    header[34] = uint8_t(imageSize); header[35] = uint8_t(imageSize >> 8);
    header[36] = uint8_t(imageSize >> 16); header[37] = uint8_t(imageSize >> 24);

    // OpenGL returns RGB bottom-up; BMP stores BGR bottom-up.
    std::vector<uint8_t> bgr(imageSize);
    for (int i = 0; i < w * h; ++i) {
        bgr[i * 3 + 0] = pixels[i * 3 + 2];
        bgr[i * 3 + 1] = pixels[i * 3 + 1];
        bgr[i * 3 + 2] = pixels[i * 3 + 0];
    }

    std::FILE* file = std::fopen(path.c_str(), "wb");
    if (!file) return false;
    std::fwrite(header.data(), 1, header.size(), file);
    std::fwrite(bgr.data(), 1, bgr.size(), file);
    std::fclose(file);
    return true;
}

} // namespace

int main(int argc, char** argv) {
    // Optional offscreen capture mode: --screenshot <path> [--frames N]
    std::string screenshotPath;
    int screenshotFrames = 90;
    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--screenshot" && i + 1 < argc) {
            screenshotPath = argv[++i];
        } else if (arg == "--frames" && i + 1 < argc) {
            screenshotFrames = std::atoi(argv[++i]);
        }
    }
    bool shotAabb = false;
    bool shotBvh = false;
    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--aabb") shotAabb = true;
        if (arg == "--bvh") shotBvh = true;
    }

    if (SDL_Init(SDL_INIT_VIDEO) != 0) {
        return 1;
    }

    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, 2);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, 1);
    SDL_GL_SetAttribute(SDL_GL_DOUBLEBUFFER, 1);
    SDL_GL_SetAttribute(SDL_GL_MULTISAMPLEBUFFERS, 1);
    SDL_GL_SetAttribute(SDL_GL_MULTISAMPLESAMPLES, 4);

    SDL_Window* window = SDL_CreateWindow(
        "Physics Engine - Showcase",
        SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
        kWindowWidth, kWindowHeight,
        SDL_WINDOW_OPENGL | SDL_WINDOW_SHOWN);
    if (!window) {
        SDL_Quit();
        return 1;
    }

    SDL_GLContext glContext = SDL_GL_CreateContext(window);
    if (!glContext) {
        SDL_DestroyWindow(window);
        SDL_Quit();
        return 1;
    }
    SDL_GL_SetSwapInterval(1);

    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glEnable(GL_LINE_SMOOTH);
    glHint(GL_LINE_SMOOTH_HINT, GL_NICEST);
    glEnable(GL_MULTISAMPLE);
    glLineWidth(1.6f);

    Scene scene;
    BuildScene(scene);

    StepConfig step;
    step.dt = 1.0f / 60.0f;
    step.restitution = 0.15f;
    step.friction = 0.6f;

    RenderOptions options;

    StepConfig captureStep = step;
    if (!screenshotPath.empty()) {
        // Deterministic, headless-friendly render: advance a fixed number of
        // steps then capture the framebuffer to a file and exit.
        options.drawAabbs = shotAabb;
        options.drawBvh = shotBvh;
        for (int i = 0; i < screenshotFrames; ++i) {
            scene.world.Step(captureStep);
        }
        RenderFrame(scene, options, 60.0f);
        glFinish();
        bool ok = SaveScreenshotBmp(screenshotPath);
        SDL_GL_SwapWindow(window);
        SDL_GL_DeleteContext(glContext);
        SDL_DestroyWindow(window);
        SDL_Quit();
        return ok ? 0 : 2;
    }

    bool running = true;
    Uint64 last = SDL_GetPerformanceCounter();
    float accumulator = 0.0f;
    float bulletTimer = 0.0f;
    float fpsSmoothed = 60.0f;
    int spawnShape = 0; // 0 = box, 1 = circle

    while (running) {
        SDL_Event event;
        while (SDL_PollEvent(&event)) {
            if (event.type == SDL_QUIT) {
                running = false;
            } else if (event.type == SDL_KEYDOWN) {
                switch (event.key.keysym.sym) {
                    case SDLK_ESCAPE: running = false; break;
                    case SDLK_1: options.drawAabbs = !options.drawAabbs; break;
                    case SDLK_2: options.drawBvh = !options.drawBvh; break;
                    case SDLK_3: options.drawContacts = !options.drawContacts; break;
                    case SDLK_4: options.drawFilled = !options.drawFilled; break;
                    case SDLK_SPACE: options.paused = !options.paused; break;
                    case SDLK_r: BuildScene(scene); break;
                    case SDLK_b: FireBullet(scene); break;
                    case SDLK_s: spawnShape = 1 - spawnShape; break;
                    default: break;
                }
            } else if (event.type == SDL_MOUSEBUTTONDOWN) {
                Vec2 worldPos = ScreenToWorld(event.button.x, event.button.y);
                Color c = kPalette[scene.spawnCounter++ % kPalette.size()];
                if (event.button.button == SDL_BUTTON_RIGHT || spawnShape == 1) {
                    AddCircle(scene, worldPos, 0.45f, BodyType::Dynamic, c);
                } else {
                    AddBox(scene, worldPos, Vec2{0.5f, 0.5f}, BodyType::Dynamic, c);
                }
            }
        }

        Uint64 now = SDL_GetPerformanceCounter();
        float frameDt = float(now - last) / float(SDL_GetPerformanceFrequency());
        last = now;
        if (frameDt > 0.1f) frameDt = 0.1f; // clamp after stalls
        if (frameDt > 0.0f) {
            fpsSmoothed = fpsSmoothed * 0.9f + (1.0f / frameDt) * 0.1f;
        }

        if (!options.paused) {
            accumulator += frameDt;
            int safety = 0;
            while (accumulator >= step.dt && safety < 5) {
                scene.world.Step(step);
                accumulator -= step.dt;
                ++safety;
            }

            // Auto-fire a bullet periodically to keep the CCD demo lively.
            bulletTimer += frameDt;
            if (bulletTimer > 5.0f) {
                FireBullet(scene);
                bulletTimer = 0.0f;
            }

            // Retire a bullet once it has left the play area.
            if (scene.hasBullet && scene.world.Bodies().IsAlive(scene.bullet)) {
                Vec2 p = scene.world.Bodies().Position(scene.bullet.index);
                if (p.x > kViewRight + 2.0f || p.y < kViewBottom - 3.0f) {
                    scene.world.DestroyBody(scene.bullet);
                    scene.hasBullet = false;
                }
            }
        }

        RenderFrame(scene, options, fpsSmoothed);
        SDL_GL_SwapWindow(window);
    }

    SDL_GL_DeleteContext(glContext);
    SDL_DestroyWindow(window);
    SDL_Quit();
    return 0;
}
