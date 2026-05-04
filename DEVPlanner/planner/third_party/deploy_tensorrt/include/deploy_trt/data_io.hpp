#pragma once

#include <string>

#include "deploy_trt/types.hpp"

namespace devdiffusion::trt {

Vec3Sequence LoadVec3SequenceFromFile(const std::string& path);
void SaveTrajectoryToTxt(const std::string& path, const Vec3Sequence& trajectory_world);

}  // namespace devdiffusion::trt
