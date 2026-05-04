#include "deploy_trt/trajectory_planner.hpp"

#include "deploy_trt/data_io.hpp"
#include "deploy_trt/trajectory_sampler.hpp"

#include <chrono>
#include <iostream>
#include <stdexcept>
#include <utility>

namespace devdiffusion::trt {

TrajectoryPlanner::TrajectoryPlanner(DeployConfig config) : cfg_(std::move(config)) {}

TrajectoryPlanner TrajectoryPlanner::CreateFromConfigFile(const std::string& config_path) {
    DeployConfigParser parser(config_path);
    return TrajectoryPlanner(parser.Parse());
}

void TrajectoryPlanner::Initialize() {
    ResolveAutoConfigFromOnnx();
    ValidateResolvedConfig();

    engine_ = std::make_unique<TrtDenoiserEngine>(cfg_);
    engine_->Initialize();
    initialized_ = true;
}

PlannerResult TrajectoryPlanner::Infer(
    const Vec3& start,
    const Vec3& goal,
    const Vec3Sequence& history_world,
    const GradientProvider& gradient_provider) const {
    PlannerRequest request;
    request.start = start;
    request.goal = goal;
    request.history_world = history_world;

    EnsureInitialized();

    DeployConfig runtime_cfg = cfg_;
    runtime_cfg.input.start = start;
    runtime_cfg.input.goal = goal;
    runtime_cfg.input.has_goal = true;

    TrajectorySampler sampler(runtime_cfg, engine_.get());

    const auto infer_start = std::chrono::steady_clock::now();
    Vec3Sequence trajectory = sampler.Sample(
        history_world,
        [&request, &gradient_provider, this](int timestep, const Vec3Sequence& x_t_world) {
            if (!gradient_provider) {
                return Vec3Sequence{};
            }
            return gradient_provider(
                request,
                timestep,
                cfg_.model.horizon,
                x_t_world,
                cfg_.input.gradient_space);
        });
    const auto infer_end = std::chrono::steady_clock::now();

    PlannerResult result;
    result.trajectory_world = std::move(trajectory);
    result.infer_ms = std::chrono::duration<double, std::milli>(infer_end - infer_start).count();
    return result;
}

PlannerResult TrajectoryPlanner::InferWithGradient(
    const Vec3& start,
    const Vec3& goal,
    const Vec3Sequence& history_world,
    const Vec3Sequence& guidance_gradient) const {
    EnsureInitialized();

    DeployConfig runtime_cfg = cfg_;
    runtime_cfg.input.start = start;
    runtime_cfg.input.goal = goal;
    runtime_cfg.input.has_goal = true;

    TrajectorySampler sampler(runtime_cfg, engine_.get());

    const auto infer_start = std::chrono::steady_clock::now();
    Vec3Sequence trajectory = sampler.Sample(history_world, guidance_gradient);
    const auto infer_end = std::chrono::steady_clock::now();

    PlannerResult result;
    result.trajectory_world = std::move(trajectory);
    result.infer_ms = std::chrono::duration<double, std::milli>(infer_end - infer_start).count();
    return result;
}

PlannerResult TrajectoryPlanner::RunConfiguredTestCase() const {
    EnsureInitialized();

    const Vec3Sequence history_world = ResolveConfiguredHistory();

    if (history_world.empty()) {
        std::cerr << "[WARN] input history is empty; sampler will use start-based fallback when cond_dim>3" << std::endl;
    }

    std::cerr << "[INFO] guidance gradient provider not set in configured test mode; using zero gradient per step"
              << std::endl;

    const Vec3 goal = ResolveConfiguredGoal(history_world);
    return Infer(cfg_.input.start, goal, history_world, nullptr);
}

Vec3Sequence TrajectoryPlanner::LoadHistoryFromFileForTest(const std::string& path) const {
    if (path.empty()) {
        return Vec3Sequence{};
    }
    return LoadVec3SequenceFromFile(path);
}

void TrajectoryPlanner::SaveTrajectoryToFile(const std::string& path, const Vec3Sequence& trajectory_world) const {
    SaveTrajectoryToTxt(path, trajectory_world);
}

void TrajectoryPlanner::ResolveAutoConfigFromOnnx() {
    if (cfg_.model.auto_from_onnx) {
        const OnnxModelShape shape = InferOnnxModelShape(cfg_.paths.onnx_model_path);
        if (shape.horizon.has_value()) {
            cfg_.model.horizon = shape.horizon.value();
        }
        if (shape.traj_dim.has_value()) {
            cfg_.model.traj_dim = shape.traj_dim.value();
        }
        if (shape.cond_dim.has_value()) {
            cfg_.model.cond_dim = shape.cond_dim.value();
        }

        std::cout << "Model dims resolved from ONNX | horizon=" << cfg_.model.horizon
                  << " traj_dim=" << cfg_.model.traj_dim
                  << " cond_dim=" << cfg_.model.cond_dim << std::endl;
    }

    if (cfg_.stats.auto_from_onnx_metadata) {
        StatsConfig stats_from_onnx = cfg_.stats;
        const bool ok = TryLoadStatsFromOnnxMetadata(cfg_.paths.onnx_model_path, &stats_from_onnx);
        if (ok) {
            cfg_.stats = stats_from_onnx;
            std::cout << "Loaded stats from ONNX metadata | pos_mean="
                      << cfg_.stats.pos_mean[0] << "," << cfg_.stats.pos_mean[1] << "," << cfg_.stats.pos_mean[2]
                      << " pos_std="
                      << cfg_.stats.pos_std[0] << "," << cfg_.stats.pos_std[1] << "," << cfg_.stats.pos_std[2]
                      << std::endl;
        } else {
            std::cerr << "[WARN] Failed to read stats from ONNX metadata, fallback to config stats.* values" << std::endl;
        }
    }

    if (cfg_.diffusion.auto_from_onnx_metadata) {
        DiffusionConfig diffusion_from_onnx = cfg_.diffusion;
        const bool ok = TryLoadDiffusionFromOnnxMetadata(
            cfg_.paths.onnx_model_path,
            &diffusion_from_onnx);
        if (ok) {
            cfg_.diffusion.timesteps = diffusion_from_onnx.timesteps;
            cfg_.diffusion.cosine_s = diffusion_from_onnx.cosine_s;
            std::cout << "Loaded diffusion config from ONNX metadata | timesteps="
                      << cfg_.diffusion.timesteps << " cosine_s=" << cfg_.diffusion.cosine_s
                      << std::endl;
        } else {
            std::cerr << "[WARN] Failed to read diffusion metadata from ONNX, fallback to config diffusion.timesteps/cosine_s"
                      << std::endl;
        }
    }
}

void TrajectoryPlanner::ValidateResolvedConfig() const {
    if (cfg_.model.horizon <= 0 || cfg_.model.cond_dim <= 0 || cfg_.model.traj_dim != 3) {
        throw std::runtime_error("Invalid resolved model dims (expect horizon>0, cond_dim>0, traj_dim=3)");
    }
    if (cfg_.diffusion.timesteps <= 0) {
        throw std::runtime_error("Invalid diffusion.timesteps after config resolution");
    }
}

void TrajectoryPlanner::EnsureInitialized() const {
    if (!initialized_ || engine_ == nullptr) {
        throw std::runtime_error("TrajectoryPlanner is not initialized. Call Initialize() first");
    }
}

Vec3 TrajectoryPlanner::ResolveConfiguredGoal(const Vec3Sequence& history_world) const {
    if (cfg_.input.has_goal) {
        return cfg_.input.goal;
    }
    if (!history_world.empty()) {
        return history_world.back();
    }
    return cfg_.input.start;
}

Vec3Sequence TrajectoryPlanner::ResolveConfiguredHistory() const {
    Vec3Sequence history_world = cfg_.input.history_inline;
    if (history_world.empty() && !cfg_.input.history_path.empty()) {
        history_world = LoadVec3SequenceFromFile(cfg_.input.history_path);
    }
    return history_world;
}

}  // namespace devdiffusion::trt
