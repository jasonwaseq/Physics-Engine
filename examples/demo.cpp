#include <SDL.h>
#include <SDL_opengl.h>

#include <cmath>

#include <vector>

#include "physics/PhysicsWorld.h"

namespace {

struct RenderOptions {
    bool drawAabbs = false;
    bool drawBvh = false;
    bool drawNormals = true;
};

constexpr float kWorldHalfWidth = 16.0f;
constexpr float kWorldHalfHeight = 9.0f;

void SetColor(float r, float g, float b) {
    glColor3f(r, g, b);
}

void DrawLine(const physics::Vec2& a, const physics::Vec2& b) {
    glBegin(GL_LINES);
    glVertex2f(a.x, a.y);
    glVertex2f(b.x, b.y);
    glEnd();
}

void DrawCircle(const physics::Vec2& center, float radius) {
    constexpr int kSegments = 32;
    glBegin(GL_LINE_LOOP);
    for (int i = 0; i < kSegments; ++i) {
        float t = (static_cast<float>(i) / kSegments) * 6.2831853f;
        float x = center.x + std::cos(t) * radius;
        float y = center.y + std::sin(t) * radius;
        glVertex2f(x, y);
    }
    glEnd();
}

void DrawBox(const physics::Vec2& center, const physics::Vec2& halfExtents, float rotation) {
    physics::Rot rot = physics::Rot::FromAngle(rotation);
    physics::Vec2 corners[4] = {
        physics::Vec2{-halfExtents.x, -halfExtents.y},
        physics::Vec2{halfExtents.x, -halfExtents.y},
        physics::Vec2{halfExtents.x, halfExtents.y},
        physics::Vec2{-halfExtents.x, halfExtents.y}
    };

    glBegin(GL_LINE_LOOP);
    for (const physics::Vec2& local : corners) {
        physics::Vec2 world = center + rot.Rotate(local);
        glVertex2f(world.x, world.y);
    }
    glEnd();
}

void DrawAabb(const physics::Aabb& aabb) {
    glBegin(GL_LINE_LOOP);
    glVertex2f(aabb.min.x, aabb.min.y);
    glVertex2f(aabb.max.x, aabb.min.y);
    glVertex2f(aabb.max.x, aabb.max.y);
    glVertex2f(aabb.min.x, aabb.max.y);
    glEnd();
}

} // namespace

int main(int, char**) {
    if (SDL_Init(SDL_INIT_VIDEO) != 0) {
        return 1;
    }

    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, 2);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, 1);
    SDL_GL_SetAttribute(SDL_GL_DOUBLEBUFFER, 1);

    SDL_Window* window = SDL_CreateWindow(
        "Physics Engine Demo",
        SDL_WINDOWPOS_CENTERED,
        SDL_WINDOWPOS_CENTERED,
        1280,
        720,
        SDL_WINDOW_OPENGL | SDL_WINDOW_SHOWN
    );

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

    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glOrtho(-kWorldHalfWidth, kWorldHalfWidth, -kWorldHalfHeight, kWorldHalfHeight, -1.0, 1.0);
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();

    physics::PhysicsWorld world;

    physics::BodyDef groundDef;
    groundDef.type = physics::BodyType::Static;
    groundDef.position = physics::Vec2{0.0f, -10.0f};
    groundDef.shape.type = physics::ShapeType::Box;
    groundDef.shape.halfExtents = physics::Vec2{25.0f, 1.0f};
    world.CreateBody(groundDef);

    for (int i = 0; i < 8; ++i) {
        physics::BodyDef boxDef;
        boxDef.type = physics::BodyType::Dynamic;
        boxDef.position = physics::Vec2{-2.0f + i * 0.6f, 2.0f + i * 0.6f};
        boxDef.shape.type = physics::ShapeType::Box;
        boxDef.shape.halfExtents = physics::Vec2{0.4f, 0.4f};
        world.CreateBody(boxDef);
    }

    physics::BodyDef anchorDef;
    anchorDef.type = physics::BodyType::Static;
    anchorDef.position = physics::Vec2{-6.0f, 4.0f};
    anchorDef.shape.type = physics::ShapeType::Circle;
    anchorDef.shape.radius = 0.2f;
    physics::BodyHandle anchor = world.CreateBody(anchorDef);

    physics::BodyDef pendulumDef;
    pendulumDef.type = physics::BodyType::Dynamic;
    pendulumDef.position = physics::Vec2{-6.0f, 2.0f};
    pendulumDef.shape.type = physics::ShapeType::Box;
    pendulumDef.shape.halfExtents = physics::Vec2{0.3f, 0.6f};
    physics::BodyHandle bob = world.CreateBody(pendulumDef);
    world.CreateDistanceJoint(anchor, bob, 2.0f, 0.9f, 0.1f);

    physics::BodyDef bulletDef;
    bulletDef.type = physics::BodyType::Dynamic;
    bulletDef.position = physics::Vec2{-12.0f, 0.5f};
    bulletDef.shape.type = physics::ShapeType::Circle;
    bulletDef.shape.radius = 0.2f;
    physics::BodyHandle bullet = world.CreateBody(bulletDef);
    world.Bodies().LinearVelocity(bullet.index) = physics::Vec2{35.0f, 0.0f};

    RenderOptions options;
    bool running = true;
    Uint64 last = SDL_GetPerformanceCounter();
    while (running) {
        SDL_Event event;
        while (SDL_PollEvent(&event)) {
            if (event.type == SDL_QUIT) {
                running = false;
            } else if (event.type == SDL_KEYDOWN) {
                if (event.key.keysym.sym == SDLK_1) {
                    options.drawAabbs = !options.drawAabbs;
                } else if (event.key.keysym.sym == SDLK_2) {
                    options.drawBvh = !options.drawBvh;
                } else if (event.key.keysym.sym == SDLK_3) {
                    options.drawNormals = !options.drawNormals;
                }
            }
        }

        Uint64 now = SDL_GetPerformanceCounter();
        float dt = static_cast<float>(now - last) / static_cast<float>(SDL_GetPerformanceFrequency());
        last = now;

        float accumulator = dt;
        const float fixedDt = 1.0f / 60.0f;
        physics::StepConfig step;
        step.dt = fixedDt;

        while (accumulator >= fixedDt) {
            world.Step(step);
            accumulator -= fixedDt;
        }

        glClearColor(0.07f, 0.08f, 0.1f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT);

        const physics::BodyStorage& bodies = world.Bodies();
        const size_t count = bodies.Size();

        SetColor(0.9f, 0.9f, 0.95f);
        for (size_t i = 0; i < count; ++i) {
            if (!bodies.IsAliveIndex(static_cast<uint32_t>(i))) {
                continue;
            }

            const physics::Shape& shape = bodies.ShapeAt(static_cast<uint32_t>(i));
            physics::Vec2 pos = bodies.Position(static_cast<uint32_t>(i));
            float rot = bodies.Rotation(static_cast<uint32_t>(i));

            if (shape.type == physics::ShapeType::Circle) {
                DrawCircle(pos + shape.localCenter, shape.radius);
            } else if (shape.type == physics::ShapeType::Box) {
                DrawBox(pos + physics::Rot::FromAngle(rot).Rotate(shape.localCenter), shape.halfExtents, rot);
            }
        }

        if (options.drawAabbs) {
            SetColor(0.2f, 0.8f, 0.4f);
            for (size_t i = 0; i < count; ++i) {
                if (!bodies.IsAliveIndex(static_cast<uint32_t>(i))) {
                    continue;
                }
                DrawAabb(bodies.Bounds(static_cast<uint32_t>(i)));
            }
        }

        if (options.drawBvh) {
            std::vector<physics::Bvh::DebugNode> nodes;
            world.GetBroadphaseDebugNodes(nodes);
            SetColor(0.3f, 0.6f, 1.0f);
            for (const physics::Bvh::DebugNode& node : nodes) {
                DrawAabb(node.bounds);
            }
        }

        if (options.drawNormals) {
            SetColor(1.0f, 0.3f, 0.3f);
            for (const physics::ContactManifold& contact : world.Contacts()) {
                if (contact.pointCount == 0) {
                    continue;
                }
                physics::Vec2 start = contact.points[0].position;
                physics::Vec2 end = start + contact.normal * 0.8f;
                DrawLine(start, end);
            }
        }

        SDL_GL_SwapWindow(window);
        SDL_Delay(1);
    }

    SDL_GL_DeleteContext(glContext);
    SDL_DestroyWindow(window);
    SDL_Quit();
    return 0;
}
