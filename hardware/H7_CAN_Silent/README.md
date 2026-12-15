# H7 CAN 静默固件

专用于 Jetson 无下位机测试时，让仍接在车上的旧 H7 保留原有供电/USB/串口及任务，而不参与任何电机 CAN 通信。它不属于 Jetson 控制程序依赖。

来源：同一 RL-Deployment 仓库旧车 `main`，提交 `99ca4bd2b2756dd74ded6f472904a9819a726e39`。未采用旧车当前未提交的 PACE2 等修改；未修改旧车工作区或归档。

## 改了什么

唯一改变固件运行行为的文件是 `imcalib/bsp/can_bus.c`。原文件保存在 `reference/can_bus.original.c`，不参与编译。

- 启动前清理旧 FDCAN 状态；CubeMX 外设初始化后，`Can_Bus_Init()` 再复位全部三路、关闭时钟及六路中断。
- PD1、PB6、PD13 三个 TX 引脚改为输入上拉，使收发器 TXD 保持隐性电平。三路不启动、不收帧、不发 ACK，也不发命令。
- 所有 CAN 提交固定返回 `HAL_ERROR`；在线查询固定返回 `false`、状态固定 `DEAD`；没有任何恢复、重启 CAN 的路径。
- 电源 GPIO、USB、串口、遥控、IMU、控制参数、标定及数学源码保留原版。它们保留不代表本次验证了各项硬件功能。

附带构建脚本、工作区、EIDE 显示名称与检查脚本作了相应调整。原工程根目录的 CMake 不构建此辅助固件。

## 构建与验证

用 `H7_CAN_Silent.code-workspace` 打开。当前 Windows 已安装的 EIDE/AC5 可执行：

```powershell
& 'D:/python/python.exe' tools/build_silent.py
& 'D:/python/python.exe' tools/check_dm_torque_limit.py
```

`build_silent.py` 同时生成与HEX对应的构建身份。EIDE界面重新编译后，烧录前再执行该脚本，确保HEX与`build_identity.json`匹配；不匹配时烧录脚本会拒绝写入。

输出：`build/H7_CAN_Silent/H7_CAN_Silent.hex`。`build_identity.json` 记录源码和产物 SHA-256、基线与未烧录状态；`symbols.txt`、`silent_functions.txt` 保存符号及反汇编。构建脚本不烧录。

检查最终 AXF 不含 `HAL_FDCAN_Start`、`HAL_FDCAN_AddMessageToTxFifoQ`、`HAL_FDCAN_ActivateNotification`；反汇编确认发送返回失败、在线返回假。固定 ±40 N·m 原版数学参数保留；检查脚本区分“原版有力矩门控”与“本固件彻底拒绝全部 CAN 发送”。

## 每次切换到 Jetson 直连测试

1. 停止旧控制，保持设备处于可安全复位/撤力状态，连接 H7 的 SWD 调试器。
2. 构建上面这份静默固件。执行下列命令才会实际烧录，并进行 verify；默认调试器类型为原 EIDE 的 CMSIS-DAP，ST-Link 使用 `-Interface stlink`。
3. 重新只读观察两路 CAN：确认旧 H7 的四髋控制 ID `1/3/2/4` 和轮电流 ID `0x200` 不再持续出现，再做 Jetson 使能测试。

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File tools/flash_silent.ps1
```

烧录脚本先核对源码及 HEX 与构建记录一致；OpenOCD 原始结果保存在 `build/H7_CAN_Silent/flash.log`。脚本成功不等于完成 CAN 总线静默观察。恢复旧车板端控制时，须重新烧录原旧车固件。

2026-12-06：用户接好 Windows CMSIS-DAP 后，本固件已烧录，OpenOCD 返回 `Verified OK` 并复位运行。HEX SHA-256 为 `c00a5beb2d570f14f0d4363238d6566d278b2c65c3d657b2cbfbcd0eb061b8cc`。烧录前读取了完整 1MB Flash，备份位于 `../../../交接以及jetson/电机测试日志_20261206/双路FDCAN_只读排查/H7_烧录静默版前_完整Flash.bin`，SHA-256 为 `2e16c45a9c9eca6cf4e8d937b2f7127e2921ced267e47babd0c4080e8aefa899`。

烧录后第一次采集短暂出现旧控制帧；随后独立采集未再观察到髋控制 ID 和 `0x200`，两轮反馈继续约1kHz。当时双路 SDK 打开阶段仍出现非法帧/通道号；后续已定位并修复 USB 跨块拆帧问题，四髋使能/失能及六电机反馈台架通过，详见 [SDK修复与台架记录](../../docs/双路SDK异常帧修复与六电机测试.md)。静默复查只证明相应观察窗口，不等于已经验证全部硬件功能。

同日后续台架复测：板上程序与静默HEX不一致，先读取当前完整1MB Flash备份，再重新构建本工程、烧录并获得 `Verified OK`，HEX仍为上述 `c00a5b...`。本次烧录前备份SHA-256为 `e3bff31672c1907ef8d810415112f0d25745bfb9c34f72a7a64dcb14ec226b8f`。

再次按用户要求命令行重刷：CMSIS-DAPv2识别H72x/73x、1MB Flash，先保存完整Flash，SHA-256为`9982c2c19f5f4c7b6c2907d0c67938b53df71ed16c9ab98a91b9bba1ab0263d0`；重新构建及源码/HEX身份核对通过，写入上述`c00a5b...`HEX，OpenOCD返回`Verified OK`并复位运行。运行时读取`RCC_APB1HENR`（`0x580244EC`）为`0x01000000`，FDCANEN=0；PB6、PD1、PD13均为输入上拉。首次采集仍记录到62条0x200和496个异常字段，另起独立采集后只见两轮0x201/0x202（6382/6404帧），0x200及髋控制ID均未出现，invalid/sdk_errors/queue_drops均为0。本轮所有采集均未加`--enable-hips`，enable/disable提交数均为0。证据保存在`../../../交接以及jetson/电机测试日志_20261206/H7_CAN静默_重刷_A1/`，含完整备份、HEX、构建身份、写入verify、最终寄存器和两轮CAN原始观察；首次异常窗口不作为正式启动安全通过的证明。

运行时只读检查寄存器确认 `RCC_APB1HENR=0x01000000`，其中FDCANEN(bit8)=0；PB6、PD1、PD13均为输入上拉。随后31秒左右的采集窗口（含启动观察）只出现轮反馈0x201/0x202，共31,511/31,618帧，没有旧控制帧；四髋状态测试各收到一次使能、三次失能确认，最终全部失能。无非零力矩或轮电流命令，无闭环。证据在 `../../../交接以及jetson/电机测试日志_20261206/台架复测_静默固件烧录与六电机/`。
