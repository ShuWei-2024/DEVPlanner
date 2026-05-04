#pragma once

#include <functional>

#include "deploy_trt/config.hpp"
#include "deploy_trt/diffusion_scheduler.hpp"
#include "deploy_trt/trt_engine.hpp"
#include "deploy_trt/types.hpp"

namespace devdiffusion::trt {

class TrajectorySampler {
public:
    using StepGradientProvider = std::function<Vec3Sequence(int timestep, const Vec3Sequence& x_t_world)>;

    TrajectorySampler(const DeployConfig& config, TrtDenoiserEngine* denoiser_engine);

    Vec3Sequence Sample(const Vec3Sequence& history_world, const Vec3Sequence& guidance_gradient) const;
    Vec3Sequence Sample(const Vec3Sequence& history_world, const StepGradientProvider& gradient_provider) const;

private:
    std::vector<float> BuildCondition(const Vec3Sequence& history_world) const;
    std::vector<float> BuildGradientNorm(const Vec3Sequence& guidance_gradient) const;
    Vec3 ResolveGoal(const Vec3Sequence& history_world) const;

    const DeployConfig& cfg_;
    TrtDenoiserEngine* engine_;
    DiffusionScheduler scheduler_;
};

}  // namespace devdiffusion::trt
