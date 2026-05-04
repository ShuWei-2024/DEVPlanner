#pragma once

#include <string>

#include "deploy_trt/types.hpp"

namespace devdiffusion::trt {

enum class GradientSpace {
    kNormalized,
    kWorld,
};

struct PathsConfig {
    std::string onnx_model_path;
    std::string engine_path;
    std::string output_path;
};

struct ModelConfig {
    int horizon = 64;
    int traj_dim = 3;
    int cond_dim = 3;
    bool auto_from_onnx = true;
};

struct DiffusionConfig {
    int timesteps = 400;
    float cosine_s = 0.008f;
    float guidance_scale = 2.0f;
    float grad_guidance_weight = 0.0f;
    float clip_x0 = 5.0f;
    bool auto_from_onnx_metadata = false;
};

struct RuntimeConfig {
    bool use_fp16 = true;
    int max_workspace_mb = 2048;
    int random_seed = 42;
};

struct StatsConfig {
    Vec3 pos_mean{0.0f, 0.0f, 0.0f};
    Vec3 pos_std{1.0f, 1.0f, 1.0f};
    bool auto_from_onnx_metadata = false;
};

struct InputConfig {
    Vec3 start{0.0f, 0.0f, 0.0f};
    Vec3 goal{0.0f, 0.0f, 0.0f};
    bool has_goal = false;
    std::string history_path;
    Vec3Sequence history_inline;
    GradientSpace gradient_space = GradientSpace::kNormalized;
};

struct DeployConfig {
    PathsConfig paths;
    ModelConfig model;
    DiffusionConfig diffusion;
    RuntimeConfig runtime;
    StatsConfig stats;
    InputConfig input;
};

class DeployConfigParser {
public:
    explicit DeployConfigParser(std::string config_path);

    const std::string& config_path() const { return config_path_; }
    DeployConfig Parse() const;

private:
    std::string config_path_;
};

DeployConfig LoadDeployConfig(const std::string& config_path);
Vec3 ParseVec3(const std::string& text);
Vec3Sequence ParseVec3SequenceInline(const std::string& text);
bool TryLoadStatsFromOnnxMetadata(const std::string& onnx_path, StatsConfig* out_stats);
bool TryLoadDiffusionFromOnnxMetadata(const std::string& onnx_path, DiffusionConfig* out_diffusion);

}  // namespace devdiffusion::trt
