#pragma once

#include <vector>

#include "physics/BodyStorage.h"
#include "physics/Constraints.h"
#include "physics/WorldConfig.h"

namespace physics {

void SolveJointVelocity(BodyStorage& bodies, const StepConfig& config, std::vector<DistanceJoint>& distanceJoints, std::vector<FixedJoint>& fixedJoints);
void SolveJointPosition(BodyStorage& bodies, const StepConfig& config, std::vector<DistanceJoint>& distanceJoints, std::vector<FixedJoint>& fixedJoints);

} // namespace physics
