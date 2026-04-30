#pragma once

#include <vector>

#include "physics/BodyStorage.h"
#include "physics/Collision.h"
#include "physics/WorldConfig.h"

namespace physics {

void SolveVelocityConstraints(BodyStorage& bodies, const StepConfig& config, std::vector<ContactManifold>& contacts);
void SolvePositionConstraints(BodyStorage& bodies, const StepConfig& config, std::vector<ContactManifold>& contacts);

} // namespace physics
