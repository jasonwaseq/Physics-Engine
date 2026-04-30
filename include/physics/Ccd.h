#pragma once

#include <vector>

#include "physics/Aabb.h"
#include "physics/BroadPhase.h"
#include "physics/BodyStorage.h"

namespace physics {

float ComputeMinToi(const BodyStorage& bodies, const std::vector<PotentialPair>& pairs, float dt, float speedThreshold);

} // namespace physics
