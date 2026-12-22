// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <algorithm>
#include <media/QuaternionUtil.h>

namespace android::dap {

// Type 37 supplies local angular velocity in radians per second. Match the
// multiplication order of libheadtracking. Limit extrapolation on fast turns.
inline Eigen::Quaternionf predict(const Eigen::Quaternionf& pose,
                                  const Eigen::Vector3f& velocity, int ms) {
    if (ms <= 0 || !velocity.allFinite()) return pose;
    const float speed = velocity.norm();
    if (speed <= 0.15f || speed >= 10.f) return pose;
    const float seconds = std::min(std::min(ms, 80) * 0.001f, 0.14f / speed);
    return (pose * media::rotationVectorToQuaternion(velocity * seconds)).normalized();
}

} // namespace android::dap
