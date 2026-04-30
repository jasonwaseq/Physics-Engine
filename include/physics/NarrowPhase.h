#pragma once

#include "physics/BodyStorage.h"
#include "physics/Collision.h"

namespace physics {

bool ComputeManifold(uint32_t indexA, uint32_t indexB, const BodyStorage& bodies, ContactManifold& outManifold);

} // namespace physics
