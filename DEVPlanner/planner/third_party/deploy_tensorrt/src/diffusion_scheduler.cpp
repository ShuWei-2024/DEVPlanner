#include "deploy_trt/diffusion_scheduler.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace devdiffusion::trt {
namespace {

inline float Clamp(float v, float lo, float hi) {
    return std::max(lo, std::min(v, hi));
}

}  // namespace

DiffusionScheduler::DiffusionScheduler(int timesteps, float cosine_s) : timesteps_(timesteps) {
    if (timesteps_ <= 0) {
        throw std::runtime_error("Diffusion timesteps must be > 0");
    }

    constexpr double kPi = 3.14159265358979323846;

    std::vector<float> alphas_cumprod(static_cast<size_t>(timesteps_) + 1U, 0.0f);
    for (int i = 0; i <= timesteps_; ++i) {
        const double x = static_cast<double>(i);
        const double t = (x / static_cast<double>(timesteps_) + static_cast<double>(cosine_s)) /
                         (1.0 + static_cast<double>(cosine_s));
        const double value = std::pow(std::cos(t * kPi * 0.5), 2.0);
        alphas_cumprod[static_cast<size_t>(i)] = static_cast<float>(value);
    }

    const float first = std::max(alphas_cumprod[0], 1e-12f);
    for (float& v : alphas_cumprod) {
        v = v / first;
    }

    betas_.resize(static_cast<size_t>(timesteps_));
    std::vector<float> alphas(static_cast<size_t>(timesteps_));
    std::vector<float> alpha_cum_only(static_cast<size_t>(timesteps_));
    std::vector<float> alpha_cum_prev(static_cast<size_t>(timesteps_));

    for (int i = 0; i < timesteps_; ++i) {
        const float beta = 1.0f - (alphas_cumprod[static_cast<size_t>(i + 1)] / alphas_cumprod[static_cast<size_t>(i)]);
        betas_[static_cast<size_t>(i)] = Clamp(beta, 1e-5f, 0.999f);
        alphas[static_cast<size_t>(i)] = 1.0f - betas_[static_cast<size_t>(i)];
    }

    float running = 1.0f;
    for (int i = 0; i < timesteps_; ++i) {
        running *= alphas[static_cast<size_t>(i)];
        alpha_cum_only[static_cast<size_t>(i)] = running;
        alpha_cum_prev[static_cast<size_t>(i)] = (i == 0) ? 1.0f : alpha_cum_only[static_cast<size_t>(i - 1)];
    }

    sqrt_alphas_cumprod_.resize(static_cast<size_t>(timesteps_));
    sqrt_one_minus_alphas_cumprod_.resize(static_cast<size_t>(timesteps_));
    sqrt_recip_alphas_cumprod_.resize(static_cast<size_t>(timesteps_));
    sqrt_recipm1_alphas_cumprod_.resize(static_cast<size_t>(timesteps_));
    posterior_log_variance_clipped_.resize(static_cast<size_t>(timesteps_));
    posterior_mean_coef1_.resize(static_cast<size_t>(timesteps_));
    posterior_mean_coef2_.resize(static_cast<size_t>(timesteps_));

    for (int i = 0; i < timesteps_; ++i) {
        const float ac = alpha_cum_only[static_cast<size_t>(i)];
        const float ac_prev = alpha_cum_prev[static_cast<size_t>(i)];
        const float beta = betas_[static_cast<size_t>(i)];
        const float alpha = alphas[static_cast<size_t>(i)];

        sqrt_alphas_cumprod_[static_cast<size_t>(i)] = std::sqrt(std::max(ac, 0.0f));
        sqrt_one_minus_alphas_cumprod_[static_cast<size_t>(i)] = std::sqrt(std::max(1.0f - ac, 0.0f));
        sqrt_recip_alphas_cumprod_[static_cast<size_t>(i)] = std::sqrt(1.0f / std::max(ac, 1e-20f));
        sqrt_recipm1_alphas_cumprod_[static_cast<size_t>(i)] = std::sqrt(std::max(1.0f / std::max(ac, 1e-20f) - 1.0f, 0.0f));

        const float denom = std::max(1.0f - ac, 1e-20f);
        const float posterior_var = beta * (1.0f - ac_prev) / denom;
        posterior_log_variance_clipped_[static_cast<size_t>(i)] = std::log(std::max(posterior_var, 1e-20f));

        posterior_mean_coef1_[static_cast<size_t>(i)] = beta * std::sqrt(std::max(ac_prev, 0.0f)) / denom;
        posterior_mean_coef2_[static_cast<size_t>(i)] = (1.0f - ac_prev) * std::sqrt(std::max(alpha, 0.0f)) / denom;
    }
}

}  // namespace devdiffusion::trt
