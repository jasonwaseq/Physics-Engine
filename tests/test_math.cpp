#include "physics/Math.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

using namespace physics;

TEST_CASE("Vec2 basic operations", "[math]") {
    Vec2 a{1.0f, 2.0f};
    Vec2 b{3.0f, -1.0f};

    REQUIRE((a + b).x == Catch::Approx(4.0f));
    REQUIRE((a + b).y == Catch::Approx(1.0f));

    REQUIRE(Dot(a, b) == Catch::Approx(1.0f));
    REQUIRE(Cross(a, b) == Catch::Approx(-7.0f));
}

TEST_CASE("Vec2 normalization", "[math]") {
    Vec2 v{3.0f, 4.0f};
    Vec2 n = Normalize(v);

    REQUIRE(Length(n) == Catch::Approx(1.0f));
}
