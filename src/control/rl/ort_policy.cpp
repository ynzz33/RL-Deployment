#include "tensorrt_policy.hpp"
#include "exp02_trt.hpp"
#include "control/math.hpp"
#include "io/file_identity.hpp"
#include <onnxruntime_cxx_api.h>
#include <vector>
#include <stdexcept>

namespace direct::control {
namespace cpu {
struct Port {
    const char* name;
    std::vector<int64_t> shape;
};
struct Model {
    Ort::Session session{nullptr};
    std::vector<const char*> names;
    std::vector<Ort::Value> tensors;
    size_t inputs;

    Model(const std::string& path, const std::string& sha, size_t n, std::initializer_list<Port> ports)
        : inputs(n) {
        verify_sha256(path, sha);
        static Ort::Env env(ORT_LOGGING_LEVEL_WARNING, "direct");
        Ort::SessionOptions settings;
        settings.SetIntraOpNumThreads(1);
        settings.SetInterOpNumThreads(1);
        session = Ort::Session(env, path.c_str(), settings);
        if (session.GetInputCount()!=n || session.GetOutputCount()!=ports.size()-n)
            throw std::runtime_error("Unexpected ONNX port count");
        Ort::AllocatorWithDefaultOptions alloc;
        for (const auto& port : ports) {
            size_t i = names.size();
            auto name = i<n ? session.GetInputNameAllocated(i,alloc) : session.GetOutputNameAllocated(i-n,alloc);
            auto type = i<n ? session.GetInputTypeInfo(i) : session.GetOutputTypeInfo(i-n);
            auto info = type.GetTensorTypeAndShapeInfo();
            if (std::string(name.get())!=port.name || info.GetShape()!=port.shape ||
                info.GetElementType()!=ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT)
                throw std::runtime_error(std::string("Invalid ONNX binding: ")+port.name);
            names.push_back(port.name);
            tensors.push_back(Ort::Value::CreateTensor<float>(alloc,port.shape.data(),port.shape.size()));
        }
    }
    template<size_t N> void put(size_t index,const std::array<float,N>& a) {
        if (tensors[index].GetTensorTypeAndShapeInfo().GetElementCount()!=N)
            throw std::runtime_error("Input length mismatch");
        std::copy(a.begin(),a.end(),tensors[index].GetTensorMutableData<float>());
    }
    template<size_t N> void get(size_t index,std::array<float,N>& a) {
        if (tensors[index].GetTensorTypeAndShapeInfo().GetElementCount()!=N)
            throw std::runtime_error("Output length mismatch");
        std::copy_n(tensors[index].GetTensorData<float>(),N,a.begin());
    }
    void infer() {
        session.Run(Ort::RunOptions{nullptr},names.data(),tensors.data(),inputs,
                    names.data()+inputs,tensors.data()+inputs,names.size()-inputs);
    }
};
}
struct TensorRtPolicy::Impl : cpu::Model {
    static constexpr const char* sm4500 =
        "95216e125954c3c897c856f21d1895fe16e80b852c6ceb7b97f01bb700422f86";
    bool recurrent;
    Impl(const std::string& path,const std::string& sha)
        : Model(path, sha, 2, sha == sm4500
              ? std::initializer_list<cpu::Port>{{"obs",{1,25}},{"memory_in",{1,139}},
                                                 {"actions",{1,6}},{"memory_out",{1,139}}}
              : std::initializer_list<cpu::Port>{{"obs",{1,25}},{"obs_history",{1,125}},{"actions",{1,6}}}),
          recurrent(sha == sm4500) {}
};
TensorRtPolicy::TensorRtPolicy(const std::string& path,const std::string& sha)
    : impl_(std::make_unique<Impl>(path,sha)) {
    PolicyInput zero{};
    if (recurrent_walk())
        zero.walk_memory.emplace();
    for (unsigned i=0;i<23;++i) run(zero);
}
TensorRtPolicy::~TensorRtPolicy() = default;
bool TensorRtPolicy::recurrent_walk() const {
    return impl_->recurrent;
}
WalkMemory TensorRtPolicy::walk_output() const {
    if (!recurrent_walk())
        throw std::logic_error("Walk memory unavailable");
    WalkMemory output{};
    impl_->get(3, output);
    if (!finite(output) || output[132] != 1.f)
        throw std::runtime_error("Invalid SuperMimic state");
    return output;
}
std::array<float,action_size> TensorRtPolicy::run(const PolicyInput& input) {
    if (recurrent_walk() != input.walk_memory.has_value() ||
        (recurrent_walk() && !uses_walk_memory(input.profile)))
        throw std::runtime_error("Unexpected Walk memory binding");
    if (!finite(input.observation) || (recurrent_walk() ? !finite(*input.walk_memory) : !finite(input.history)))
        throw std::runtime_error("Non-finite policy input");
    impl_->put(0,input.observation);
    if (recurrent_walk())
        impl_->put(1, *input.walk_memory);
    else
        impl_->put(1,input.history);
    impl_->infer();
    std::array<float,action_size> action{};
    impl_->get(2,action);
    if (!finite(action)) throw std::runtime_error("Non-finite policy output");
    if (recurrent_walk()) {
        for (size_t i = 0; i < action.size(); ++i)
            if (std::abs(action[i]) > (i % 3 == 2 ? 15.f : 6.f))
                throw std::runtime_error("SuperMimic action outside model contract");
    }
    return action;
}
namespace exp02 {
struct Engine::Impl : cpu::Model {
    Impl(const std::string& path,const std::string& sha)
        : Model(path,sha,3,{{"obs",{1,25}},{"depth",{1,1,27,48}},{"h_in",{1,1,state_size}},
                            {"action",{1,6}},{"h_out",{1,1,state_size}}}) {}
};
Engine::Engine(const std::string& path,const std::string& sha)
    : impl_(std::make_unique<Impl>(path,sha)) {}
Engine::~Engine() = default;
Result Engine::run(const Obs& obs,const Depth& depth,const State& state) {
    if (!finite(obs) || !finite(depth) || !finite(state)) throw std::runtime_error("Nonfinite exp02 input");
    impl_->put(0,obs);
    impl_->put(1,depth);
    impl_->put(2,state);
    impl_->infer();
    Result out;
    impl_->get(3,out.action);
    impl_->get(4,out.state);
    if (!finite(out.action) || !finite(out.state)) throw std::runtime_error("Nonfinite exp02 output");
    return out;
}
}
}
