#include "deploy_trt/trajectory_sampler.hpp"

#include <algorithm>
#include <cmath>
#include <random>
#include <stdexcept>
#include <vector>

namespace devdiffusion::trt {
namespace {

inline float Clamp(float v, float lo, float hi) {
    return std::max(lo, std::min(v, hi));
}

}  // namespace

TrajectorySampler::TrajectorySampler(const DeployConfig& config, TrtDenoiserEngine* denoiser_engine)
    : cfg_(config), engine_(denoiser_engine), scheduler_(config.diffusion.timesteps, config.diffusion.cosine_s) {
    if (engine_ == nullptr) {
        throw std::runtime_error("TrajectorySampler requires a non-null TrtDenoiserEngine");
    }
}

Vec3 TrajectorySampler::ResolveGoal(const Vec3Sequence& history_world) const {
    if (cfg_.input.has_goal) {
        return cfg_.input.goal;
    }
    if (!history_world.empty()) {
        return history_world.back();
    }
    return cfg_.input.start;
}

std::vector<float> TrajectorySampler::BuildCondition(const Vec3Sequence& history_world) const {
    const Vec3 start = cfg_.input.start;
    const Vec3 goal = ResolveGoal(history_world);

    const Vec3 displacement = Vec3Sub(goal, start);
    const Vec3 goal_cond = Vec3Div(displacement, cfg_.stats.pos_std);

    if (cfg_.model.cond_dim == 3) {
        return std::vector<float>{goal_cond[0], goal_cond[1], goal_cond[2]};
    }

    if (cfg_.model.cond_dim % 6 != 0) {
        throw std::runtime_error("Unsupported cond_dim: expected 3 or 6*K");
    }

    const int k = cfg_.model.cond_dim / 6;
    Vec3Sequence history_norm;
    history_norm.reserve(static_cast<size_t>(k));

    if (history_world.empty()) {
        const Vec3 start_norm = Vec3Div(Vec3Sub(start, cfg_.stats.pos_mean), cfg_.stats.pos_std);
        history_norm.assign(static_cast<size_t>(k), start_norm);
    } else {
        for (const Vec3& p : history_world) {
            history_norm.push_back(Vec3Div(Vec3Sub(p, cfg_.stats.pos_mean), cfg_.stats.pos_std));
        }

        if (static_cast<int>(history_norm.size()) > k) {
            history_norm.resize(static_cast<size_t>(k));
        } else if (static_cast<int>(history_norm.size()) < k) {
            const Vec3 pad = history_norm.back();
            history_norm.resize(static_cast<size_t>(k), pad);
        }
    }

    std::vector<float> cond;
    cond.reserve(static_cast<size_t>(cfg_.model.cond_dim));

    cond.push_back(goal_cond[0]);
    cond.push_back(goal_cond[1]);
    cond.push_back(goal_cond[2]);

    for (const Vec3& p : history_norm) {
        cond.push_back(p[0]);
        cond.push_back(p[1]);
        cond.push_back(p[2]);
    }

    for (int i = 0; i < k - 1; ++i) {
        const Vec3 vel = Vec3Sub(history_norm[static_cast<size_t>(i + 1)], history_norm[static_cast<size_t>(i)]);
        cond.push_back(vel[0]);
        cond.push_back(vel[1]);
        cond.push_back(vel[2]);
    }

    if (static_cast<int>(cond.size()) != cfg_.model.cond_dim) {
        throw std::runtime_error("Composed condition dimension mismatch");
    }

    return cond;
}

std::vector<float> TrajectorySampler::BuildGradientNorm(const Vec3Sequence& guidance_gradient) const {
    const int h = cfg_.model.horizon;
    std::vector<float> grad(static_cast<size_t>(h * 3), 0.0f);

    if (guidance_gradient.empty()) {
        return grad;
    }

    Vec3Sequence seq = guidance_gradient;
    if (seq.size() == 1) {
        seq.resize(static_cast<size_t>(h), seq.front());
    } else if (static_cast<int>(seq.size()) > h) {
        seq.resize(static_cast<size_t>(h));
    } else if (static_cast<int>(seq.size()) < h) {
        seq.resize(static_cast<size_t>(h), seq.back());
    }

    for (int i = 0; i < h; ++i) {
        Vec3 g = seq[static_cast<size_t>(i)];
        if (cfg_.input.gradient_space == GradientSpace::kWorld) {
            // Chain rule: x_world = x_norm * std + mean -> dJ/dx_norm = dJ/dx_world * std
            g = Vec3Mul(g, cfg_.stats.pos_std);
        }

        grad[static_cast<size_t>(i * 3 + 0)] = g[0];
        grad[static_cast<size_t>(i * 3 + 1)] = g[1];
        grad[static_cast<size_t>(i * 3 + 2)] = g[2];
    }

    return grad;
}

Vec3Sequence TrajectorySampler::Sample(const Vec3Sequence& history_world, const Vec3Sequence& guidance_gradient) const {
    return Sample(
        history_world,
        [&guidance_gradient](int /*timestep*/, const Vec3Sequence& /*x_t_world*/) {
            return guidance_gradient;
        });
}

Vec3Sequence TrajectorySampler::Sample(const Vec3Sequence& history_world, const StepGradientProvider& gradient_provider) const {
    const int h = cfg_.model.horizon;
    const int d = cfg_.model.traj_dim;
    if (d != 3) {
        throw std::runtime_error("Only traj_dim=3 is currently supported");
    }

    const std::vector<float> cond = BuildCondition(history_world);
    std::vector<float> zero_cond(cond.size(), 0.0f);
    std::vector<float> grad_norm(static_cast<size_t>(h * 3), 0.0f);

    std::mt19937 rng(static_cast<uint32_t>(cfg_.runtime.random_seed));
    std::normal_distribution<float> normal(0.0f, 1.0f);

    std::vector<float> x(static_cast<size_t>(h * d));
    for (float& v : x) {
        v = normal(rng);
    }

    const auto& betas = scheduler_.betas();
    const auto& sqrt_recip = scheduler_.sqrt_recip_alphas_cumprod();
    const auto& sqrt_recipm1 = scheduler_.sqrt_recipm1_alphas_cumprod();
    const auto& post_log_var = scheduler_.posterior_log_variance_clipped();
    const auto& post_coef1 = scheduler_.posterior_mean_coef1();
    const auto& post_coef2 = scheduler_.posterior_mean_coef2();

    for (int t = scheduler_.timesteps() - 1; t >= 0; --t) {
        if (gradient_provider) {
            Vec3Sequence x_t_world(static_cast<size_t>(h));
            for (int i = 0; i < h; ++i) {
                x_t_world[static_cast<size_t>(i)] = Vec3{
                    x[static_cast<size_t>(i * 3 + 0)] * cfg_.stats.pos_std[0] + cfg_.stats.pos_mean[0],
                    x[static_cast<size_t>(i * 3 + 1)] * cfg_.stats.pos_std[1] + cfg_.stats.pos_mean[1],
                    x[static_cast<size_t>(i * 3 + 2)] * cfg_.stats.pos_std[2] + cfg_.stats.pos_mean[2],
                };
            }

            const Vec3Sequence step_gradient = gradient_provider(t, x_t_world);
            grad_norm = BuildGradientNorm(step_gradient);
        }

        const std::vector<float> eps_cond = engine_->InferEps(x, t, cond);
        if (eps_cond.size() != x.size()) {
            throw std::runtime_error("Engine output size mismatch");
        }

        std::vector<float> eps = eps_cond;
        if (std::abs(cfg_.diffusion.guidance_scale - 1.0f) > 1e-6f) {
            const std::vector<float> eps_uncond = engine_->InferEps(x, t, zero_cond);
            if (eps_uncond.size() != x.size()) {
                throw std::runtime_error("Unconditional engine output size mismatch");
            }
            for (size_t i = 0; i < eps.size(); ++i) {
                eps[i] = eps_uncond[i] + cfg_.diffusion.guidance_scale * (eps_cond[i] - eps_uncond[i]);
            }
        }

        std::vector<float> x0(x.size(), 0.0f);
        for (size_t i = 0; i < x.size(); ++i) {
            const float pred = sqrt_recip[static_cast<size_t>(t)] * x[i] -
                               sqrt_recipm1[static_cast<size_t>(t)] * eps[i];
            x0[i] = Clamp(pred, -cfg_.diffusion.clip_x0, cfg_.diffusion.clip_x0);
        }

        std::vector<float> mean(x.size(), 0.0f);
        const float beta_t = betas[static_cast<size_t>(t)];
        for (size_t i = 0; i < x.size(); ++i) {
            float m = post_coef1[static_cast<size_t>(t)] * x0[i] + post_coef2[static_cast<size_t>(t)] * x[i];
            if (cfg_.diffusion.grad_guidance_weight > 0.0f) {
                m -= cfg_.diffusion.grad_guidance_weight * beta_t * grad_norm[i];
            }
            mean[i] = m;
        }

        if (t == 0) {
            x = std::move(mean);
        } else {
            const float sigma = std::exp(0.5f * post_log_var[static_cast<size_t>(t)]);
            for (size_t i = 0; i < x.size(); ++i) {
                x[i] = mean[i] + sigma * normal(rng);
            }
        }
    }

    Vec3Sequence out(static_cast<size_t>(h));
    for (int i = 0; i < h; ++i) {
        const float xn = x[static_cast<size_t>(i * 3 + 0)];
        const float yn = x[static_cast<size_t>(i * 3 + 1)];
        const float zn = x[static_cast<size_t>(i * 3 + 2)];

        out[static_cast<size_t>(i)] = Vec3{
            xn * cfg_.stats.pos_std[0] + cfg_.stats.pos_mean[0],
            yn * cfg_.stats.pos_std[1] + cfg_.stats.pos_mean[1],
            zn * cfg_.stats.pos_std[2] + cfg_.stats.pos_mean[2],
        };
    }

    return out;
}

}  // namespace devdiffusion::trt
