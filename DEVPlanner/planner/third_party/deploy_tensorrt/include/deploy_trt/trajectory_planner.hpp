#pragma once

#include <functional>
#include <memory>
#include <string>

#include "deploy_trt/config.hpp"
#include "deploy_trt/trt_engine.hpp"
#include "deploy_trt/types.hpp"

namespace devdiffusion::trt {

struct PlannerRequest {
    Vec3 start{0.0f, 0.0f, 0.0f};
    Vec3 goal{0.0f, 0.0f, 0.0f};
    Vec3Sequence history_world;
};

using GradientProvider =
    std::function<Vec3Sequence(
        const PlannerRequest& request,
        int timestep,
        int horizon,
        const Vec3Sequence& x_t_world,
        GradientSpace gradient_space)>;

struct PlannerResult {
    Vec3Sequence trajectory_world;
    double infer_ms = 0.0;
};

class TrajectoryPlanner {
public:
    explicit TrajectoryPlanner(DeployConfig config);

    static TrajectoryPlanner CreateFromConfigFile(const std::string& config_path);

    void Initialize();
    bool IsInitialized() const { return initialized_; }

    PlannerResult Infer(
        const Vec3& start,
        const Vec3& goal,
        const Vec3Sequence& history_world,
        const GradientProvider& gradient_provider) const;

    PlannerResult InferWithGradient(
        const Vec3& start,
        const Vec3& goal,
        const Vec3Sequence& history_world,
        const Vec3Sequence& guidance_gradient) const;

    // Keeps the previous file-driven flow for regression testing.
    PlannerResult RunConfiguredTestCase() const;

    Vec3Sequence LoadHistoryFromFileForTest(const std::string& path) const;
    void SaveTrajectoryToFile(const std::string& path, const Vec3Sequence& trajectory_world) const;

    const DeployConfig& config() const { return cfg_; }

private:
    void ResolveAutoConfigFromOnnx();
    void ValidateResolvedConfig() const;
    void EnsureInitialized() const;
    Vec3 ResolveConfiguredGoal(const Vec3Sequence& history_world) const;
    Vec3Sequence ResolveConfiguredHistory() const;

    DeployConfig cfg_;
    std::unique_ptr<TrtDenoiserEngine> engine_;
    bool initialized_ = false;
};

}  // namespace devdiffusion::trt
