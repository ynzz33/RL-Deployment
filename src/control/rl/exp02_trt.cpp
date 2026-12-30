#include "exp02_trt.hpp"
#include "io/file_identity.hpp"
#include <NvInfer.h>
#include <cuda_runtime_api.h>
#include <fstream>
#include <iostream>
#include <vector>
#include <stdexcept>

namespace direct::control::exp02 {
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

struct Engine::Impl {
    TrtLogger logger;
    std::unique_ptr<nvinfer1::IRuntime> runtime;
    std::unique_ptr<nvinfer1::ICudaEngine> engine;
    std::unique_ptr<nvinfer1::IExecutionContext> context;
    std::array<CudaBuffer, 5> buffers;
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
        if (engine->getNbIOTensors() != 5)
            throw std::runtime_error("Expected five exp02 tensors");
        context.reset(engine->createExecutionContext());
        if (!context)
            throw std::runtime_error("Cannot create exp02 context");
        cuda_check(cudaStreamCreateWithFlags(&stream.stream, cudaStreamNonBlocking));
        const char* names[] = {"obs", "depth", "h_in", "action", "h_out"};
        const std::vector<int> dims[] = {{1,25}, {1,1,27,48}, {1,1,state_size}, {1,6}, {1,1,state_size}};
        for (int i = 0; i < 5; ++i) {
            const auto name = names[i];
            const auto shape = engine->getTensorShape(name);
            const auto mode = i < 3 ? nvinfer1::TensorIOMode::kINPUT : nvinfer1::TensorIOMode::kOUTPUT;
            if (shape.nbDims != int(dims[i].size()) ||
                !std::equal(dims[i].begin(), dims[i].end(), shape.d) ||
                engine->getTensorDataType(name) != nvinfer1::DataType::kFLOAT ||
                engine->getTensorLocation(name) != nvinfer1::TensorLocation::kDEVICE ||
                engine->getTensorFormat(name) != nvinfer1::TensorFormat::kLINEAR ||
                engine->getTensorIOMode(name) != mode)
                throw std::runtime_error(std::string("Invalid binding: ") + name);
            size_t bytes = sizeof(float);
            for (auto dim : dims[i])
                bytes *= dim;
            cuda_check(cudaMalloc(&buffers[i].pointer, bytes));
            if (!context->setTensorAddress(name, buffers[i].pointer))
                throw std::runtime_error("Cannot bind exp02 buffer");
        }
    }
};

Engine::Engine(const std::string& path, const std::string& sha) : impl_(std::make_unique<Impl>(path, sha)) {}
Engine::~Engine() = default;

Result Engine::run(const Obs& obs, const Depth& depth, const State& state) {
    if (!finite(obs) || !finite(depth) || !finite(state))
        throw std::runtime_error("Nonfinite exp02 input");
    cuda_check(cudaSetDevice(0));
    auto& b = impl_->buffers;
    auto stream = impl_->stream.stream;
    Result out;
    try {
        cuda_check(cudaMemcpyAsync(b[0].pointer, obs.data(), sizeof(obs), cudaMemcpyHostToDevice, stream));
        cuda_check(cudaMemcpyAsync(b[1].pointer, depth.data(), sizeof(depth), cudaMemcpyHostToDevice, stream));
        cuda_check(cudaMemcpyAsync(b[2].pointer, state.data(), sizeof(state), cudaMemcpyHostToDevice, stream));
        if (!impl_->context->enqueueV3(stream))
            throw std::runtime_error("exp02 enqueue failed");
        cuda_check(cudaMemcpyAsync(out.action.data(), b[3].pointer, sizeof(out.action), cudaMemcpyDeviceToHost, stream));
        cuda_check(cudaMemcpyAsync(out.state.data(), b[4].pointer, sizeof(out.state), cudaMemcpyDeviceToHost, stream));
        cuda_check(cudaStreamSynchronize(stream));
    } catch (...) {
        cudaStreamSynchronize(stream);
        throw;
    }
    if (!finite(out.action) || !finite(out.state))
        throw std::runtime_error("Nonfinite exp02 output");
    return out;
}
}
