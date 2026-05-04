#pragma once

#include <NvInfer.h>
#include <cuda_runtime_api.h>

#include <optional>
#include <string>
#include <vector>

#include "deploy_trt/config.hpp"

namespace devdiffusion::trt {

struct OnnxModelShape {
    std::optional<int> horizon;
    std::optional<int> traj_dim;
    std::optional<int> cond_dim;
};

OnnxModelShape InferOnnxModelShape(const std::string& onnx_path);

class TrtLogger : public nvinfer1::ILogger {
public:
    void log(Severity severity, const char* msg) noexcept override;
};

class TrtDenoiserEngine {
public:
    explicit TrtDenoiserEngine(const DeployConfig& config);
    ~TrtDenoiserEngine();

    void Initialize();
    std::vector<float> InferEps(const std::vector<float>& x_t, int timestep, const std::vector<float>& cond);

private:
    void BuildEngineFromOnnx();
    void LoadEngineFromSerialized();
    void ResolveBindingIndices();

    size_t DataTypeBytes(nvinfer1::DataType dtype) const;
    size_t DimsVolume(const nvinfer1::Dims& dims) const;
    nvinfer1::Dims MakeDimsForBinding(int binding_index) const;

    const DeployConfig& cfg_;
    TrtLogger logger_;

    nvinfer1::IRuntime* runtime_ = nullptr;
    nvinfer1::ICudaEngine* engine_ = nullptr;
    nvinfer1::IExecutionContext* context_ = nullptr;

    int x_binding_ = -1;
    int t_binding_ = -1;
    int cond_binding_ = -1;
    int out_binding_ = -1;

    cudaStream_t stream_ = nullptr;
};

}  // namespace devdiffusion::trt
