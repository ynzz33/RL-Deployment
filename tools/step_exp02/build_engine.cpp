// 只构建 exp02 联调引擎，不打开控制设备。
#include <NvInfer.h>
#include <NvOnnxParser.h>
#include <fstream>
#include <iostream>
#include <memory>

struct Logger final : nvinfer1::ILogger {
    void log(Severity level, const char* msg) noexcept override {
        if (level <= Severity::kWARNING)
            std::cerr << msg << '\n';
    }
};

int main(int argc, char** argv) {
    using namespace nvinfer1;
    if (argc != 3 || std::ifstream(argv[2]).good())
        return 1;
    Logger logger;
    std::unique_ptr<IBuilder> builder(createInferBuilder(logger));
    if (!builder)
        return 2;
    std::unique_ptr<INetworkDefinition> net(builder->createNetworkV2(0));
    std::unique_ptr<IBuilderConfig> cfg(builder->createBuilderConfig());
    if (!net || !cfg)
        return 3;
    std::unique_ptr<nvonnxparser::IParser> parser(nvonnxparser::createParser(*net, logger));
    if (!parser || !parser->parseFromFile(argv[1], int(ILogger::Severity::kWARNING)))
        return 4;
    if (net->getNbInputs() != 3 || net->getNbOutputs() != 2)
        return 5;
    cfg->clearFlag(BuilderFlag::kTF32);
    cfg->setMemoryPoolLimit(MemoryPoolType::kWORKSPACE, 512ULL << 20);
    std::unique_ptr<IHostMemory> plan(builder->buildSerializedNetwork(*net, *cfg));
    if (!plan)
        return 6;
    std::ofstream file(argv[2], std::ios::binary);
    file.write(static_cast<const char*>(plan->data()), plan->size());
    file.close();
    return file ? 0 : 7;
}
