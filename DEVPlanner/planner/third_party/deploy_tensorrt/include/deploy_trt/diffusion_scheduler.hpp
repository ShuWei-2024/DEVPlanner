#pragma once

#include <vector>

namespace devdiffusion::trt {

class DiffusionScheduler {
public:
    DiffusionScheduler(int timesteps, float cosine_s);

    int timesteps() const { return timesteps_; }

    const std::vector<float>& betas() const { return betas_; }
    const std::vector<float>& sqrt_alphas_cumprod() const { return sqrt_alphas_cumprod_; }
    const std::vector<float>& sqrt_one_minus_alphas_cumprod() const { return sqrt_one_minus_alphas_cumprod_; }
    const std::vector<float>& sqrt_recip_alphas_cumprod() const { return sqrt_recip_alphas_cumprod_; }
    const std::vector<float>& sqrt_recipm1_alphas_cumprod() const { return sqrt_recipm1_alphas_cumprod_; }
    const std::vector<float>& posterior_log_variance_clipped() const { return posterior_log_variance_clipped_; }
    const std::vector<float>& posterior_mean_coef1() const { return posterior_mean_coef1_; }
    const std::vector<float>& posterior_mean_coef2() const { return posterior_mean_coef2_; }

private:
    int timesteps_;

    std::vector<float> betas_;
    std::vector<float> sqrt_alphas_cumprod_;
    std::vector<float> sqrt_one_minus_alphas_cumprod_;
    std::vector<float> sqrt_recip_alphas_cumprod_;
    std::vector<float> sqrt_recipm1_alphas_cumprod_;
    std::vector<float> posterior_log_variance_clipped_;
    std::vector<float> posterior_mean_coef1_;
    std::vector<float> posterior_mean_coef2_;
};

}  // namespace devdiffusion::trt
