// 校验引擎身份、预热并执行 TensorRT 推理。
#include "tensorrt_policy.hpp"
#include "control/math.hpp"
#include "io/file_identity.hpp"
#include <NvInfer.h>
#include <cuda_runtime_api.h>
#include <fstream>
#include <iostream>
#include <vector>
#include <stdexcept>

namespace direct::control {
namespace {
class TrtLogger : public nvinfer1::ILogger {
    void log(Severity severity, const char* message) noexcept override {
        if (severity <= Severity::kWARNING)
            std::cerr << "TensorRT: " << message << '\n';
    }
};

void cuda_check(cudaError_t error) {
    if (error != cudaSuccess)
        throw std::runtime_error(cudaGetErrorString(error));
}

struct CudaBuffer {
    void* pointer = nullptr;

    ~CudaBuffer() {
        if (pointer)
            cudaFree(pointer);
    }
};

struct CudaStream {
    cudaStream_t stream = nullptr;

    ~CudaStream() {
        if (stream) {
            cudaStreamSynchronize(stream);
            cudaStreamDestroy(stream);
        }
    }
};
}

struct TensorRtPolicy::Impl {
    TrtLogger logger;
    std::unique_ptr<nvinfer1::IRuntime> runtime;
    std::unique_ptr<nvinfer1::ICudaEngine> engine;
    std::unique_ptr<nvinfer1::IExecutionContext> context;
    std::array<CudaBuffer, 3> buffers;
    CudaStream stream;

    explicit Impl(const std::string& path, const std::string& sha) {
        verify_sha256(path, sha);
        std::ifstream file(path, std::ios::binary);
        const std::vector<char> bytes{std::istreambuf_iterator<char>(file), {}};
        if (!file || bytes.empty())
            throw std::runtime_error("Cannot read TensorRT engine");
        cuda_check(cudaSetDevice(0));
        runtime.reset(nvinfer1::createInferRuntime(logger));
        if (!runtime)
            throw std::runtime_error("Cannot create TensorRT runtime");
        engine.reset(runtime->deserializeCudaEngine(bytes.data(), bytes.size()));
        if (!engine)
            throw std::runtime_error("TensorRT engine is incompatible or invalid; rebuild for this Jetson");
        if (engine->getNbIOTensors() != 3)
            throw std::runtime_error("Policy requires obs[1,25], obs_history[1,125], actions[1,6]");
        context.reset(engine->createExecutionContext());
        if (!context)
            throw std::runtime_error("Cannot create policy execution context");
        cuda_check(cudaStreamCreateWithFlags(&stream.stream, cudaStreamNonBlocking));
        const char* names[] = {"obs", "obs_history", "actions"};
        const int sizes[] = {int(observation_size), int(history_size), int(action_size)};
        for (unsigned i = 0; i < 3; ++i) {
            const auto shape = engine->getTensorShape(names[i]);
            if (shape.nbDims != 2 || shape.d[0] != 1 || shape.d[1] != sizes[i] ||
                engine->getTensorDataType(names[i]) != nvinfer1::DataType::kFLOAT ||
                engine->getTensorIOMode(names[i]) !=
                    (i == 2 ? nvinfer1::TensorIOMode::kOUTPUT : nvinfer1::TensorIOMode::kINPUT) ||
                engine->getTensorLocation(names[i]) != nvinfer1::TensorLocation::kDEVICE)
                throw std::runtime_error("Policy tensor name/shape/type/location mismatch");
            cuda_check(cudaMalloc(&buffers[i].pointer, std::size_t(sizes[i]) * sizeof(float)));
            if (!context->setTensorAddress(names[i], buffers[i].pointer))
                throw std::runtime_error("Cannot bind policy tensors");
        }
        // 使能设备前完成 GPU 预热；合成输入仅用于预热，不作为控制动作。
        const PolicyInput warmup{};
        for (unsigned i = 0; i < 3; ++i) {
            const auto discarded = run(warmup);
            for (float value : discarded)
                if (!std::isfinite(value))
                    throw std::runtime_error("Policy warmup returned nonfinite output");
        }
    }

    std::array<float, action_size> run(const PolicyInput& input) {
        if (!finite(input.observation) || !finite(input.history))
            throw std::runtime_error("Non-finite policy input");
        cuda_check(cudaSetDevice(0));
        std::array<float, action_size> action{};
        cuda_check(cudaMemcpyAsync(buffers[0].pointer,
                                   input.observation.data(),
                                   sizeof(input.observation),
                                   cudaMemcpyHostToDevice,
                                   stream.stream));
        cuda_check(cudaMemcpyAsync(buffers[1].pointer,
                                   input.history.data(),
                                   sizeof(input.history),
                                   cudaMemcpyHostToDevice,
                                   stream.stream));
        if (!context->enqueueV3(stream.stream))
            throw std::runtime_error("Policy enqueue failed");
        cuda_check(cudaMemcpyAsync(
            action.data(), buffers[2].pointer, sizeof(action), cudaMemcpyDeviceToHost, stream.stream));
        cuda_check(cudaStreamSynchronize(stream.stream));
        if (!finite(action))
            throw std::runtime_error("Non-finite policy output");
        return action;
    }
};

TensorRtPolicy::TensorRtPolicy(const std::string& path, const std::string& sha)
    : impl_(std::make_unique<Impl>(path, sha)) {
    PolicyInput zero{};
    for (unsigned i = 0; i < 20; ++i)
        impl_->run(zero); // 设备打开前先完成启动预热。
}

TensorRtPolicy::~TensorRtPolicy() = default;

std::array<float, action_size> TensorRtPolicy::run(const PolicyInput& input) {
    return impl_->run(input);
}
}
