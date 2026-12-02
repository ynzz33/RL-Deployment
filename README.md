# Jetson 直连部署

本工程属于 `RL-Deployment` 仓库的 `codex/jetson-direct` 独立历史分支，只维护 Jetson 直连所需的代码、工具和测试。

`CMakeLists.txt`、`include/`、`src/`、`tools/` 和 `tests/` 均位于工程根目录。不依赖 H7 固件源码；电机配置由 `src/motor_profile.cpp` 提供独立快照，达妙 SDK 仍为外部依赖。旧的 H7 固件、影子对照工程、模型日志和构建产物不纳入本分支。

本目录为 C++17 通信底座；观察工具只读，不启动控制服务、不发送电机命令。

## 组成

- `serial.hpp/.cpp`：Linux 串口只读接收、配置和关闭；调用者处理重连。
- `hi229.hpp/.cpp`：HI229 字节流拼帧、CRC、原始坐标解析及错误计数。
- `dr16.hpp/.cpp`：DR16 18 字节候选帧解码；无帧头和 CRC，范围检查不能证明正确，必须结合实际动作验证。
- `socketcan.hpp/.cpp`：Linux SocketCAN 经典 CAN 帧收发，包括错误帧接收。发送为单次非阻塞提交，失败交由调用者处理；提交成功不代表电机执行。不代表达妙 USB2FDCAN 已支持 SocketCAN。
- `tools`：独立观察工具及明确命名的 `dji_current_experiment` 主动电流实验；串口和 CAN 必须由操作者明确指定设备。

Judge 暂使用 `serial_monitor` 查看原始字节；具体版本协议和处理等待确认。达妙 USB2CANFD 接收适配已做单设备实机试验；经典 CAN 发送接口不用于当前达妙模块。正式电机控制、裁判协议和自动投入尚未实现，观察工具不调用发送接口。

## M3508/C620 接收与电流实验

2026-12-02：两程序已在 Jetson Orin Nano 上编译并链接原版达妙 SDK v1.1。单电调台架测试先观察反馈，核对实际 ID 和现场条件，再进行电流实验。

同日单台 M3508/C620 在经典 CAN 1 Mbit/s 下以 `0x202` 回传。按项目左轮配置请求 +1 N·m（−3419 raw）持续 30 秒，SDK 接受 29,991 次非零提交和 3 次归零。出力窗口收到 30,203 帧目标反馈，日志队列丢弃为 0；原版 SDK 的 Jetson 回调间出现 298 次超过 100 ms 的间隔，最长 100.335 ms。该窗口未独立测量总线上的帧间隔、逐帧丢包率或电调接收命令的时刻。停后独立采集末尾连续 500 帧转速为 0，同时全通道接收器累计记录 260 个非法帧。后续单电机点动按项目轮轴 +0.4 N·m（该左轮映射为 −1367 raw）准备。

- `dji_feedback_logger 设备索引 反馈ID 新日志.csv [时长ms]`：只接收，ID 为十六进制 `201`/`202`；`0` 表示同时观察两者，便于识别实际接线。可指定时长或 Ctrl+C 退出。支持转换器已配置为经典 CAN 1 Mbit/s 或 CAN FD 1M/4M，仅解析 C620 的经典 CAN 帧。
- `dji_current_experiment 反馈ID 电流raw 时长ms 新日志.csv`：恰好一台达妙转换器，仲裁段 1M。使用经典 CAN、BRS 关闭、标准 ID `0x200`，目标反馈 ID 对应槽位填有符号原始电流，其余槽位零。电流参数为 C620 协议 raw，非 N·m、非速度闭环给定；程序不改变原有物理极性或减速比。非零 raw 范围 ±16384，实验时长上限 30 秒，不预设现场测试电流。
- 启动先观察300ms目标反馈；无有效目标反馈时不发送。运行期没有加入“迟到5ms停止”或“500ms无反馈停止”。SDK报告错误、发送失败、日志写入失败及 Ctrl+C 均结束电流循环，随后尝试提交3次零电流；C620没有MIT式失能，这不证明电流已被执行或轮轴静止。
- 0x200覆盖同总线四个电流槽位，因此主动实验要求单独连接被测电调，不能与其他控制发送程序并行运行。

日志采用独占创建，已有文件拒绝覆盖，周期刷新；记录 `R`反馈、`T`电流提交、`Z`零电流提交、`E`SDK错误。phase为0启动观察、1电流实验、2归零观察。发送行含调用前后主机单调时间，接收行含回调时间、SDK原始时间戳、编码器、RPM、电流raw、温度和原始8字节。反馈与发送没有逐帧匹配，不能用相邻记录差值宣称端到端延迟。终端汇总提交数、失败、SDK错误、日志丢弃和调度迟到次数，运行时也应重定向保存终端输出。

本地主机模拟（C++程序链接模拟SDK，不访问USB）：

```powershell
./tests/run_dji_offline.ps1 -Compiler '实际zig.exe路径' -SdkInclude '包含dmcan.h的SDK目录'
```

检查两个ID的正负电流编码、有符号反馈、发送失败/Ctrl+C/SDK错误后的归零、无反馈/波特率错误/打开失败不发送、拒绝覆盖日志、拒绝越界电流及只接收工具。测试输出编译后的程序、各场景CSV和终端日志目录。它不证明真实SDK的打开失败崩溃已修复，也不验证实机时序。

## 单电机力矩与反馈试验记录

`tests/dm_torque_1khz_experiment.cpp` 是独立的实机试验程序，会发送使能、约 +0.791 N·m 力矩和失能命令，不属于只读观察工具。单次 20 秒以 1 kHz 提交命令；量程按已确认的 ±40 N·m。该程序仅适用于已确认的空载测试环境，不构成正式控制或完整故障恢复。发送 API 接受不代表总线上线或电机执行；失能阶段的状态反馈不能严格证明它发生在失能命令之后。

2026-12-02 使用电机 ID 0x01、反馈 ID 0x11、CAN FD 1M/4M 测试：20,000 次力矩发送提交、20,002 条反馈，日志无记录丢弃。力矩测试窗口反馈间隔中位数 1.035 ms、99% 分位数 1.092 ms、最大 2.658 ms；实际命令到反馈延迟未可靠配对。此试验使用单独修改通知线程等待时间为 100 微秒的 SDK v1.1 二进制副本，非官方版本，原库和固件未修改；此 SDK 副本不包含在仓库中，结果不代表原版或长期稳定性。

## 达妙单路 USB2CANFD 接收试验

`dm_can_receiver.hpp/.cpp` 基于官方 DM Device SDK C/C++ v1.1.0 管理接收，不依赖 SocketCAN；`dm_can_monitor` 独立负责显示。SDK 接收回调只将帧放入预分配的有界队列，主线程打印 CAN ID、通道、FD/BRS、长度、设备原始时间戳、主机单调时钟和数据；输出统计包括回调数、SDK 错误、队列丢弃和非法帧。设备时间戳的单位和起点尚未确认，不能当成总线上线时间。实机确认正常关闭时只能调用 SDK `dmcan_context_destroy` 自动关闭设备，不能再单独调用 `dmcan_device_close`。SDK 发现设备但尚未成功打开时销毁上下文仍有崩溃问题，异常路径尚未解决，不可用于实车控制。

准备达妙 SDK 的 `C&C++/lib/v1.1.0`，其中包含 `dmcan.h` 和 `linux/arm64/libdm_device.so`。库还依赖 Jetson 的 `libusb-1.0.so.0`、标准 C++ 和 C 运行库。参考仓库为 https://github.com/dmBots/dm-device-sdk，提交 `36a8b3971dc35608701d128f353a32cad3ee6cdb`；头文件 SHA-256 `f4bde913bcdb910774210c7102252861669fae27a3b9f3daae09d349a2ac42369`，ARM64 库 SHA-256 `4a73c8ec7d64342f0d0a1156d5102f519c5f176fb23696740f254fe6492c3f2a`。SDK 为外部依赖，不复制进项目仓库；授权、固件和架构兼容性需另行核对。

```sh
cmake -S . -B build -DDIRECT_WITH_DM_SDK=ON -DDM_SDK_ROOT='/实际路径/DM_Device_SDK/C&C++/lib/v1.1.0'
cmake --build build -j4
./build/dm_can_monitor --list
./build/dm_can_monitor --monitor 0
```

以后可指定多个单路设备索引，例如 `--monitor 0 1`。索引可能因 USB 插拔或枚举顺序改变，**仅用于人工观察，不得作为电机控制的固定身份映射**。`--list` 使用 Linux sysfs 只读列出序列号，并非 SDK 索引；`--monitor` 启动时输出 SDK 列表，应人工核对身份。程序打开设备后读取配置，仅当报告为 CAN FD、仲裁 1M、数据段 4M 时启用通道；读取配置失败或不匹配就退出，不写入波特率。程序不调用 CAN 发送 API，但普通接收通道可能在总线上产生 CAN ACK，不能称为电气静默或 listen-only。监控程序不自动重连设备，防止插拔后将新索引误认成旧设备；错误计数不保证覆盖 SDK 未报告的 USB 故障。

可选离线模拟检查：配置时额外加入 `-DDIRECT_BUILD_DM_MOCK_TEST=ON`，然后 `ctest --test-dir build --output-on-failure`。模拟检查不连接设备，不证明 SDK 兼容性、时序或故障恢复。

## 旧车电机反馈解析

`motor_feedback.hpp/.cpp` 将达妙接收层的原始帧解析为 DM 髋电机和 DJI 轮电机反馈；`motor_profile.cpp` 是从旧车配置取值的独立快照，不再编译或读取板端代码。快照不会随板端变化自动同步，上车前须核对设备、零点、极性、量程和减速比。接收工具不发送控制帧。

独立配置由本目录提供，不能据此认为实际设备与该快照一致。

```sh
cmake -S . -B build -DDIRECT_WITH_DM_SDK=ON -DDM_SDK_ROOT='/实际SDK路径/v1.1.0' \
  -DDIRECT_WITH_H7_MOTOR_PROFILE=ON \
  -DDIRECT_BUILD_MOTOR_TESTS=ON -DDIRECT_BUILD_DM_MOCK_TEST=ON
cmake --build build -j4
ctest --test-dir build --output-on-failure
./build/dm_can_monitor --list
./build/dm_motor_monitor --hip 0
# 第二个设备若接轮电机，先确认索引和总线，再按需加 --wheel 1。
```

`--hip` 和 `--wheel` 须由操作者指定 SDK 设备索引；设备索引不绑定序列号，插拔后要重新核对。当前固定 ID 表按 H7 `dm.c`/`dji.c`：髋左前/左后/右前/右后 `0x11/0x13/0x12/0x14`（兼容 `0x01/0x03/0x02/0x04`）；轮左/右 `0x202/0x201`。若 H7 的 ID 表变化，须同步核对本实现。

DM 输出原始状态码、电机协议估算力矩、角度和速度；DJI 输出轮轴角度、速度和电流原始值。单电机超过 100ms 无新反馈标记离线，离线显示的数值是旧缓存。持续故障 100ms 的诊断沿用当前 H7 判定，不用于电机出力。超过 100ms 反馈间隙、SDK 错误、无效帧或接收队列丢帧会将已见电机的连续角标为不可信，直至显式重置；数值仅供诊断。DJI 编码器超出 0～8191、DM 载荷电机 ID 与指定报文对应的电机不一致时会拒收；这是额外源头有效性检查，与 H7 对异常帧的处理不完全相同。仅凭 ID 匹配仍不能绝对排除控制帧被误识别，必须在正确总线上核验。

解析器只接受标准 ID、非远程、8 字节帧，忽略未知设备和 ID。CAN 接收回调时间不是电机采样时间；未实机核对映射前不得接入控制。旧车 H7 数据段时序在初始化后被 `Machine_Apply_Fdcan_Data_Timing` 覆盖；按当前源码 24MHz、预分频 1 和 6 个时间量计算为 4M。板上固件身份仍需核对。

## Jetson 编译

```sh
cmake -S . -B build
cmake --build build -j4
```

示例：

```sh
./build/imu_monitor /dev/serial/by-id/实际IMU设备
./build/dr16_monitor /dev/serial/by-id/实际遥控设备
./build/serial_monitor /dev/serial/by-id/实际裁判设备 115200 8N1
./build/can_monitor can0
```

Judge 波特率示例只适用于与之匹配的实际协议，不是默认赛季配置；`can0` 仅为示例，须确认其对应硬件及已配置状态。DR16 接收端必须具备正确电平反相；候选帧仅供观察，不用于电机许可。仅允许一个进程读取同一设备，先检查其他服务或监控程序是否占用。断线后的打开重试不代表系统自动恢复出力。
