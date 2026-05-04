#include "deploy_trt/trt_engine.hpp"

#include <NvOnnxParser.h>
#include <cuda_fp16.h>
#include <cuda_runtime_api.h>

#include <algorithm>
#include <cctype>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace devdiffusion::trt {
namespace {

#define CUDA_CHECK(call)                                                                                              \
    do {                                                                                                               \
        cudaError_t _err = (call);                                                                                     \
        if (_err != cudaSuccess) {                                                                                     \
            throw std::runtime_error(std::string("CUDA error: ") + cudaGetErrorString(_err));                        \
        }                                                                                                              \
    } while (0)

template <typename T>
struct TrtDeleter {
    void operator()(T* p) const {
        if (p != nullptr) {
            p->destroy();
        }
    }
};

template <>
struct TrtDeleter<nvinfer1::IOptimizationProfile> {
    void operator()(nvinfer1::IOptimizationProfile* p) const {
        // TensorRT 8.6 IOptimizationProfile has no destroy(); ownership is
        // managed by IBuilderConfig after addOptimizationProfile.
        (void)p;
    }
};

std::string ToLower(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return s;
}

std::vector<char> ReadAllBytes(const std::string& path) {
    std::ifstream fin(path, std::ios::binary);
    if (!fin.is_open()) {
        throw std::runtime_error("Failed to open file for reading: " + path);
    }

    fin.seekg(0, std::ios::end);
    const std::streamoff size = fin.tellg();
    fin.seekg(0, std::ios::beg);

    if (size <= 0) {
        throw std::runtime_error("Empty file: " + path);
    }

    std::vector<char> buffer(static_cast<size_t>(size));
    fin.read(buffer.data(), size);
    if (!fin.good()) {
        throw std::runtime_error("Failed to read bytes from: " + path);
    }
    return buffer;
}

void WriteAllBytes(const std::string& path, const void* data, size_t size) {
    std::filesystem::path p(path);
    if (!p.parent_path().empty()) {
        std::filesystem::create_directories(p.parent_path());
    }

    std::ofstream fout(path, std::ios::binary);
    if (!fout.is_open()) {
        throw std::runtime_error("Failed to open file for writing: " + path);
    }
    fout.write(reinterpret_cast<const char*>(data), static_cast<std::streamsize>(size));
    if (!fout.good()) {
        throw std::runtime_error("Failed to write bytes to: " + path);
    }
}

class DeviceBufferGuard {
public:
    explicit DeviceBufferGuard(int n) : ptrs_(static_cast<size_t>(n), nullptr) {}
    ~DeviceBufferGuard() {
        for (void* p : ptrs_) {
            if (p != nullptr) {
                cudaFree(p);
            }
        }
    }

    std::vector<void*>& Ptrs() { return ptrs_; }

private:
    std::vector<void*> ptrs_;
};

std::vector<__half> FloatToHalf(const std::vector<float>& src) {
    std::vector<__half> dst(src.size());
    for (size_t i = 0; i < src.size(); ++i) {
        dst[i] = __float2half(src[i]);
    }
    return dst;
}

std::vector<float> HalfToFloat(const std::vector<__half>& src) {
    std::vector<float> dst(src.size());
    for (size_t i = 0; i < src.size(); ++i) {
        dst[i] = __half2float(src[i]);
    }
    return dst;
}

}  // namespace

OnnxModelShape InferOnnxModelShape(const std::string& onnx_path) {
    using BuilderPtr = std::unique_ptr<nvinfer1::IBuilder, TrtDeleter<nvinfer1::IBuilder>>;
    using NetworkPtr = std::unique_ptr<nvinfer1::INetworkDefinition, TrtDeleter<nvinfer1::INetworkDefinition>>;
    using ParserPtr = std::unique_ptr<nvonnxparser::IParser, TrtDeleter<nvonnxparser::IParser>>;

    TrtLogger logger;
    BuilderPtr builder(nvinfer1::createInferBuilder(logger));
    if (!builder) {
        throw std::runtime_error("Failed to create TensorRT builder for ONNX shape inference");
    }

    const uint32_t flags = 1U << static_cast<uint32_t>(nvinfer1::NetworkDefinitionCreationFlag::kEXPLICIT_BATCH);
    NetworkPtr network(builder->createNetworkV2(flags));
    if (!network) {
        throw std::runtime_error("Failed to create TensorRT network for ONNX shape inference");
    }

    ParserPtr parser(nvonnxparser::createParser(*network, logger));
    if (!parser) {
        throw std::runtime_error("Failed to create ONNX parser for shape inference");
    }

    if (!parser->parseFromFile(onnx_path.c_str(), static_cast<int>(nvinfer1::ILogger::Severity::kWARNING))) {
        throw std::runtime_error("Failed to parse ONNX model for shape inference: " + onnx_path);
    }

    int x_idx = -1;
    int cond_idx = -1;
    int t_idx = -1;

    for (int i = 0; i < network->getNbInputs(); ++i) {
        nvinfer1::ITensor* input = network->getInput(i);
        const std::string name = ToLower(input->getName());
        if (name.find("cond") != std::string::npos && cond_idx < 0) {
            cond_idx = i;
        } else if ((name == "t" || name.find("time") != std::string::npos) && t_idx < 0) {
            t_idx = i;
        } else if ((name == "x" || name.find("traj") != std::string::npos) && x_idx < 0) {
            x_idx = i;
        }
    }

    for (int i = 0; i < network->getNbInputs(); ++i) {
        nvinfer1::ITensor* input = network->getInput(i);
        const nvinfer1::Dims dims = input->getDimensions();
        if (dims.nbDims == 3 && x_idx < 0) {
            x_idx = i;
        } else if (dims.nbDims == 2 && cond_idx < 0) {
            cond_idx = i;
        } else if (dims.nbDims == 1 && t_idx < 0) {
            t_idx = i;
        }
    }

    OnnxModelShape shape;

    if (x_idx >= 0) {
        const nvinfer1::Dims x_dims = network->getInput(x_idx)->getDimensions();
        if (x_dims.nbDims == 3) {
            if (x_dims.d[1] > 0) {
                shape.horizon = x_dims.d[1];
            }
            if (x_dims.d[2] > 0) {
                shape.traj_dim = x_dims.d[2];
            }
        }
    }

    if (cond_idx >= 0) {
        const nvinfer1::Dims cond_dims = network->getInput(cond_idx)->getDimensions();
        if (cond_dims.nbDims == 2 && cond_dims.d[1] > 0) {
            shape.cond_dim = cond_dims.d[1];
        }
    }

    (void)t_idx;
    return shape;
}

void TrtLogger::log(Severity severity, const char* msg) noexcept {
    if (severity <= Severity::kWARNING) {
        std::fprintf(stderr, "[TensorRT] %s\n", msg);
    }
}

TrtDenoiserEngine::TrtDenoiserEngine(const DeployConfig& config) : cfg_(config) {}

TrtDenoiserEngine::~TrtDenoiserEngine() {
    if (stream_ != nullptr) {
        cudaStreamDestroy(stream_);
        stream_ = nullptr;
    }
    if (context_ != nullptr) {
        context_->destroy();
        context_ = nullptr;
    }
    if (engine_ != nullptr) {
        engine_->destroy();
        engine_ = nullptr;
    }
    if (runtime_ != nullptr) {
        runtime_->destroy();
        runtime_ = nullptr;
    }
}

void TrtDenoiserEngine::Initialize() {
    if (std::filesystem::exists(cfg_.paths.engine_path)) {
        LoadEngineFromSerialized();
    } else {
        BuildEngineFromOnnx();
    }

    ResolveBindingIndices();
    CUDA_CHECK(cudaStreamCreate(&stream_));
}

void TrtDenoiserEngine::BuildEngineFromOnnx() {
    using BuilderPtr = std::unique_ptr<nvinfer1::IBuilder, TrtDeleter<nvinfer1::IBuilder>>;
    using NetworkPtr = std::unique_ptr<nvinfer1::INetworkDefinition, TrtDeleter<nvinfer1::INetworkDefinition>>;
    using ConfigPtr = std::unique_ptr<nvinfer1::IBuilderConfig, TrtDeleter<nvinfer1::IBuilderConfig>>;
    using ParserPtr = std::unique_ptr<nvonnxparser::IParser, TrtDeleter<nvonnxparser::IParser>>;
    using ProfilePtr = std::unique_ptr<nvinfer1::IOptimizationProfile, TrtDeleter<nvinfer1::IOptimizationProfile>>;
    using RuntimePtr = std::unique_ptr<nvinfer1::IRuntime, TrtDeleter<nvinfer1::IRuntime>>;
    using HostMemPtr = std::unique_ptr<nvinfer1::IHostMemory, TrtDeleter<nvinfer1::IHostMemory>>;

    BuilderPtr builder(nvinfer1::createInferBuilder(logger_));
    if (!builder) {
        throw std::runtime_error("Failed to create TensorRT builder");
    }

    const uint32_t network_flags = 1U << static_cast<uint32_t>(nvinfer1::NetworkDefinitionCreationFlag::kEXPLICIT_BATCH);
    NetworkPtr network(builder->createNetworkV2(network_flags));
    if (!network) {
        throw std::runtime_error("Failed to create TensorRT network");
    }

    ParserPtr parser(nvonnxparser::createParser(*network, logger_));
    if (!parser) {
        throw std::runtime_error("Failed to create ONNX parser");
    }

    if (!parser->parseFromFile(cfg_.paths.onnx_model_path.c_str(), static_cast<int>(nvinfer1::ILogger::Severity::kWARNING))) {
        throw std::runtime_error("Failed to parse ONNX model: " + cfg_.paths.onnx_model_path);
    }

    ConfigPtr builder_config(builder->createBuilderConfig());
    if (!builder_config) {
        throw std::runtime_error("Failed to create TensorRT builder config");
    }

    const size_t workspace_bytes = static_cast<size_t>(cfg_.runtime.max_workspace_mb) * 1024ULL * 1024ULL;
#if NV_TENSORRT_MAJOR >= 8
    builder_config->setMemoryPoolLimit(nvinfer1::MemoryPoolType::kWORKSPACE, workspace_bytes);
#else
    builder_config->setMaxWorkspaceSize(workspace_bytes);
#endif

    if (cfg_.runtime.use_fp16 && builder->platformHasFastFp16()) {
        builder_config->setFlag(nvinfer1::BuilderFlag::kFP16);
    }

    ProfilePtr profile;
    bool has_any_dynamic_input = false;

    for (int i = 0; i < network->getNbInputs(); ++i) {
        nvinfer1::ITensor* input = network->getInput(i);
        nvinfer1::Dims dims = input->getDimensions();

        bool has_dynamic = false;
        for (int d = 0; d < dims.nbDims; ++d) {
            if (dims.d[d] < 0) {
                has_dynamic = true;
            }
        }

        if (!has_dynamic) {
            continue;
        }

        if (!profile) {
            profile.reset(builder->createOptimizationProfile());
            if (!profile) {
                throw std::runtime_error("Failed to create optimization profile");
            }
        }
        has_any_dynamic_input = true;

        if (dims.nbDims == 3) {
            dims.d[0] = 1;
            dims.d[1] = cfg_.model.horizon;
            dims.d[2] = cfg_.model.traj_dim;
        } else if (dims.nbDims == 2) {
            dims.d[0] = 1;
            dims.d[1] = cfg_.model.cond_dim;
        } else if (dims.nbDims == 1) {
            dims.d[0] = 1;
        } else {
            throw std::runtime_error("Unsupported dynamic input rank in ONNX model");
        }

        if (!profile->setDimensions(input->getName(), nvinfer1::OptProfileSelector::kMIN, dims) ||
            !profile->setDimensions(input->getName(), nvinfer1::OptProfileSelector::kOPT, dims) ||
            !profile->setDimensions(input->getName(), nvinfer1::OptProfileSelector::kMAX, dims)) {
            throw std::runtime_error(std::string("Failed to set profile dims for input ") + input->getName());
        }
    }

    if (has_any_dynamic_input) {
        builder_config->addOptimizationProfile(profile.get());
    }

    HostMemPtr serialized(builder->buildSerializedNetwork(*network, *builder_config));
    if (!serialized) {
        throw std::runtime_error("Failed to build serialized TensorRT engine from ONNX");
    }

    WriteAllBytes(cfg_.paths.engine_path, serialized->data(), serialized->size());

    RuntimePtr runtime_local(nvinfer1::createInferRuntime(logger_));
    if (!runtime_local) {
        throw std::runtime_error("Failed to create TensorRT runtime");
    }

    nvinfer1::ICudaEngine* engine_local = runtime_local->deserializeCudaEngine(serialized->data(), serialized->size());
    if (!engine_local) {
        throw std::runtime_error("Failed to deserialize built TensorRT engine");
    }

    nvinfer1::IExecutionContext* context_local = engine_local->createExecutionContext();
    if (!context_local) {
        engine_local->destroy();
        throw std::runtime_error("Failed to create execution context for built engine");
    }

    runtime_ = runtime_local.release();
    engine_ = engine_local;
    context_ = context_local;
}

void TrtDenoiserEngine::LoadEngineFromSerialized() {
    const std::vector<char> bytes = ReadAllBytes(cfg_.paths.engine_path);

    runtime_ = nvinfer1::createInferRuntime(logger_);
    if (runtime_ == nullptr) {
        throw std::runtime_error("Failed to create TensorRT runtime");
    }

    engine_ = runtime_->deserializeCudaEngine(bytes.data(), bytes.size());
    if (engine_ == nullptr) {
        throw std::runtime_error("Failed to deserialize TensorRT engine: " + cfg_.paths.engine_path);
    }

    context_ = engine_->createExecutionContext();
    if (context_ == nullptr) {
        throw std::runtime_error("Failed to create TensorRT execution context");
    }
}

void TrtDenoiserEngine::ResolveBindingIndices() {
    const int nb = engine_->getNbBindings();
    if (nb <= 0) {
        throw std::runtime_error("TensorRT engine has no bindings");
    }

    for (int i = 0; i < nb; ++i) {
        const bool is_input = engine_->bindingIsInput(i);
        const std::string name = ToLower(engine_->getBindingName(i));

        if (is_input) {
            if (name.find("cond") != std::string::npos && cond_binding_ < 0) {
                cond_binding_ = i;
            } else if ((name == "t" || name.find("time") != std::string::npos) && t_binding_ < 0) {
                t_binding_ = i;
            } else if ((name == "x" || name.find("traj") != std::string::npos) && x_binding_ < 0) {
                x_binding_ = i;
            }
        } else if (out_binding_ < 0) {
            out_binding_ = i;
        }
    }

    for (int i = 0; i < nb; ++i) {
        if (!engine_->bindingIsInput(i)) {
            continue;
        }
        const nvinfer1::Dims dims = engine_->getBindingDimensions(i);
        if (dims.nbDims == 3 && x_binding_ < 0) {
            x_binding_ = i;
        } else if (dims.nbDims == 2 && cond_binding_ < 0) {
            cond_binding_ = i;
        } else if (dims.nbDims == 1 && t_binding_ < 0) {
            t_binding_ = i;
        }
    }

    if (x_binding_ < 0 || t_binding_ < 0 || cond_binding_ < 0 || out_binding_ < 0) {
        throw std::runtime_error("Failed to resolve TensorRT binding indices for x/t/cond/output");
    }
}

size_t TrtDenoiserEngine::DataTypeBytes(nvinfer1::DataType dtype) const {
    switch (dtype) {
        case nvinfer1::DataType::kFLOAT:
            return 4;
        case nvinfer1::DataType::kHALF:
            return 2;
        case nvinfer1::DataType::kINT8:
            return 1;
        case nvinfer1::DataType::kINT32:
            return 4;
#if NV_TENSORRT_MAJOR > 8
        case nvinfer1::DataType::kBOOL:
            return 1;
        case nvinfer1::DataType::kINT64:
            return 8;
#endif
        default:
            throw std::runtime_error("Unsupported TensorRT DataType in bindings");
    }
}

size_t TrtDenoiserEngine::DimsVolume(const nvinfer1::Dims& dims) const {
    size_t v = 1;
    for (int i = 0; i < dims.nbDims; ++i) {
        if (dims.d[i] <= 0) {
            throw std::runtime_error("Encountered unresolved or invalid binding dimension");
        }
        v *= static_cast<size_t>(dims.d[i]);
    }
    return v;
}

nvinfer1::Dims TrtDenoiserEngine::MakeDimsForBinding(int binding_index) const {
    nvinfer1::Dims d = engine_->getBindingDimensions(binding_index);
    if (d.nbDims == 3) {
        d.d[0] = 1;
        d.d[1] = cfg_.model.horizon;
        d.d[2] = cfg_.model.traj_dim;
    } else if (d.nbDims == 2) {
        d.d[0] = 1;
        d.d[1] = cfg_.model.cond_dim;
    } else if (d.nbDims == 1) {
        d.d[0] = 1;
    } else {
        throw std::runtime_error("Unsupported input rank in TensorRT binding");
    }
    return d;
}

std::vector<float> TrtDenoiserEngine::InferEps(const std::vector<float>& x_t, int timestep, const std::vector<float>& cond) {
    if (context_ == nullptr || engine_ == nullptr) {
        throw std::runtime_error("InferEps called before engine initialization");
    }

    const size_t x_expected = static_cast<size_t>(cfg_.model.horizon) * static_cast<size_t>(cfg_.model.traj_dim);
    if (x_t.size() != x_expected) {
        throw std::runtime_error("x_t size mismatch, expected horizon*traj_dim");
    }
    if (cond.size() != static_cast<size_t>(cfg_.model.cond_dim)) {
        throw std::runtime_error("cond size mismatch with model.cond_dim");
    }

    for (int idx : {x_binding_, t_binding_, cond_binding_}) {
        nvinfer1::Dims dims = engine_->getBindingDimensions(idx);
        bool has_dynamic = false;
        for (int j = 0; j < dims.nbDims; ++j) {
            if (dims.d[j] < 0) {
                has_dynamic = true;
                break;
            }
        }
        if (has_dynamic) {
            if (!context_->setBindingDimensions(idx, MakeDimsForBinding(idx))) {
                throw std::runtime_error("Failed to set dynamic binding dimensions before inference");
            }
        }
    }

    if (!context_->allInputDimensionsSpecified()) {
        throw std::runtime_error("TensorRT input dimensions are not fully specified");
    }

    const int nb = engine_->getNbBindings();
    DeviceBufferGuard device_buffers(nb);
    std::vector<void*>& bindings = device_buffers.Ptrs();

    for (int i = 0; i < nb; ++i) {
        const nvinfer1::Dims dims = context_->getBindingDimensions(i);
        const size_t bytes = DimsVolume(dims) * DataTypeBytes(engine_->getBindingDataType(i));
        CUDA_CHECK(cudaMalloc(&bindings[static_cast<size_t>(i)], bytes));
    }

    {
        const nvinfer1::DataType dtype = engine_->getBindingDataType(x_binding_);
        if (dtype == nvinfer1::DataType::kFLOAT) {
            const size_t bytes = x_t.size() * sizeof(float);
            CUDA_CHECK(cudaMemcpyAsync(bindings[static_cast<size_t>(x_binding_)], x_t.data(), bytes, cudaMemcpyHostToDevice, stream_));
        } else if (dtype == nvinfer1::DataType::kHALF) {
            const std::vector<__half> x_half = FloatToHalf(x_t);
            const size_t bytes = x_half.size() * sizeof(__half);
            CUDA_CHECK(cudaMemcpyAsync(bindings[static_cast<size_t>(x_binding_)], x_half.data(), bytes, cudaMemcpyHostToDevice, stream_));
        } else {
            throw std::runtime_error("Unsupported x input dtype; expected FLOAT/HALF");
        }
    }

    {
        const nvinfer1::DataType dtype = engine_->getBindingDataType(cond_binding_);
        if (dtype == nvinfer1::DataType::kFLOAT) {
            const size_t bytes = cond.size() * sizeof(float);
            CUDA_CHECK(cudaMemcpyAsync(bindings[static_cast<size_t>(cond_binding_)], cond.data(), bytes, cudaMemcpyHostToDevice, stream_));
        } else if (dtype == nvinfer1::DataType::kHALF) {
            const std::vector<__half> cond_half = FloatToHalf(cond);
            const size_t bytes = cond_half.size() * sizeof(__half);
            CUDA_CHECK(cudaMemcpyAsync(bindings[static_cast<size_t>(cond_binding_)], cond_half.data(), bytes, cudaMemcpyHostToDevice, stream_));
        } else {
            throw std::runtime_error("Unsupported cond input dtype; expected FLOAT/HALF");
        }
    }

    {
        const nvinfer1::DataType dtype = engine_->getBindingDataType(t_binding_);
        if (dtype == nvinfer1::DataType::kINT32) {
            const int32_t t = static_cast<int32_t>(timestep);
            CUDA_CHECK(cudaMemcpyAsync(bindings[static_cast<size_t>(t_binding_)], &t, sizeof(t), cudaMemcpyHostToDevice, stream_));
#if NV_TENSORRT_MAJOR > 8
        } else if (dtype == nvinfer1::DataType::kINT64) {
            const int64_t t = static_cast<int64_t>(timestep);
            CUDA_CHECK(cudaMemcpyAsync(bindings[static_cast<size_t>(t_binding_)], &t, sizeof(t), cudaMemcpyHostToDevice, stream_));
#endif
        } else if (dtype == nvinfer1::DataType::kFLOAT) {
            const float t = static_cast<float>(timestep);
            CUDA_CHECK(cudaMemcpyAsync(bindings[static_cast<size_t>(t_binding_)], &t, sizeof(t), cudaMemcpyHostToDevice, stream_));
        } else {
            throw std::runtime_error("Unsupported t input dtype; expected INT32/INT64/FLOAT");
        }
    }

    if (!context_->enqueueV2(bindings.data(), stream_, nullptr)) {
        throw std::runtime_error("TensorRT enqueueV2 failed");
    }

    const nvinfer1::Dims out_dims = context_->getBindingDimensions(out_binding_);
    const size_t out_elems = DimsVolume(out_dims);
    std::vector<float> out(out_elems);

    const nvinfer1::DataType out_dtype = engine_->getBindingDataType(out_binding_);
    if (out_dtype == nvinfer1::DataType::kFLOAT) {
        CUDA_CHECK(cudaMemcpyAsync(out.data(), bindings[static_cast<size_t>(out_binding_)], out.size() * sizeof(float), cudaMemcpyDeviceToHost, stream_));
    } else if (out_dtype == nvinfer1::DataType::kHALF) {
        std::vector<__half> out_half(out_elems);
        CUDA_CHECK(cudaMemcpyAsync(out_half.data(), bindings[static_cast<size_t>(out_binding_)], out_half.size() * sizeof(__half), cudaMemcpyDeviceToHost, stream_));
        CUDA_CHECK(cudaStreamSynchronize(stream_));
        out = HalfToFloat(out_half);
        return out;
    } else {
        throw std::runtime_error("Unsupported output dtype; expected FLOAT/HALF");
    }

    CUDA_CHECK(cudaStreamSynchronize(stream_));
    return out;
}

}  // namespace devdiffusion::trt
