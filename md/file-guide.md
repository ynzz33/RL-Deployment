# H7_NewCar_SysID 新车总览

## 当前用途与状态

新板接口适配及双腿气弹簧标定工程，复制来源H7_RL；不要混淆两车参数或把复制来的旧试验当新车证据。分支codex/newcar-sysid；2026-11-26初版提交ed2ac20，工作区另有未提交历史改动。新车初版已完成14~33cm、每1cm一点双腿同步实采并获用户批准归档；最终纯气弹簧查表尚未完成。

## 硬件与构建

CAN1 PB8/PB9；HI229 UART5 RX PD2/TX PC12；遥控USART2 RX PD6/TX PD5；UART4 TX PC10/RX PC11经CN3 CH340N转USB。UART4 2Mbps/8N1作1kHz采集；原生USB PA11/PA12与CH340不是同一路，不能用H7 CDC设置解释CH340枚举。

内核使用PWR_EXTERNAL_SOURCE_SUPPLY，源码/Keil/EIDE保持一致。LPUART1 PA9/PA10初始化仍保留，本次6117不镜像发送。旧SPI6灯带及TIM12初始化停用。物理零点/极性/量程/杆长不得猜改。

EIDE[配置](../.eide/eide.yml)、Keil[工程](../MDK-ARM/CtrBoard-H7_ALL.uvprojx)、CubeMX[.ioc](../CtrBoard-H7_ALL.ioc)、[链接布局](../MDK-ARM/CtrBoard-H7_ALL.sct)。AC5构建；本地工具/构建证据按交接目录或实际环境核实，不硬编码旧临时路径。

## 控制与采集入口

- [joint_sysid.c](../imcalib/task/control/system_identification/joint_sysid.c)及[.h](../imcalib/task/control/system_identification/inc/joint_sysid.h)：双腿独立积分、相同绝对目标，虚拟摆矩请求0。当前源码目标0.14m，过渡2秒、目标保持10秒、4秒平滑返回0.33m后继续保持。早期点回程不同，按各记录阶段解释。
- [machine_config.c](../imcalib/config/machine_config.c)：当前源码P=40000/I=40000/配置D=105000，SYSID实际D乘0.001=105；CSV未记录历史增益，不证明各点参数相同。
- [rc_command.c](../imcalib/task/service/rc_command.c)：左下禁用，左中右上SYSID；一次试验需先观察禁用再触发，不自动重复。动作前核实现场固定状态和侧别。
- [task_actuation.c](../imcalib/task/task_actuation.c)执行拍统一采样；[vofa_debug.c](../imcalib/task/service/vofa_debug.c)固定6117通道；[Vofa_send.c](../imcalib/bsp/Vofa_send.c)非阻塞UART4 DMA。
- [can_bus.c](../imcalib/bsp/can_bus.c)：CAN1 FD+BRS和TDC；bus-off分控制器Abort/Stop/Start、10ms指数退避最多6次；SYSID发送失败只诊断、确认DEAD保留CAN撤力。四髋反馈<=5ms正常算，5~100ms保持上一有效请求并冻结积分，超时/无效退出。CAN恢复仍存在，不称故障已消失。

## 6117数据契约摘要

40个小端float32+尾00 00 80 7f，共164字节，1kHz快照；不等于四电机同步刷新。CRC32覆盖160字节，验算时36/37对应8字节置零；CRC低/高16位分别写36/37，38=6117。

零基：0在线/CAN位，1输出状态，2原始故障，3采样序号；4~19四髋按**左前、左后、右前、右后**，每髋依次**连续角rad、速度rad/s、反馈矩Nm、请求矩Nm**；20~23各髋反馈年龄us；24策略、25有效位、26忙累计、27接纳累计；28/29左右目标m，30试次ms，31阶段，32原因，33试次，34/35左右积分力N，36/37 CRC，38布局，39主控ms。

phase：1预备、2初始保持、7收腿过渡、3目标保持、8回程、5返回后保持、6失败。CSV前40列为原始通道，末7列为试次秒、该侧实际腿长、误差mm、摆角rad、轴向力N、摆矩Nm、序号缺口。左右CSV前40列相同，是同次同步试验，不能当独立重复试验。

## 数据和交接（按需读）

正式数据：桌面`气弹簧标定_双腿_14-33cm_20261126`；左右各20点，每点完整获准试次。未批准记录在工作区交接以及jetson/气弹簧标定_待确认。保存先让用户看误差并明确批准，整次记录保留，末2秒仅分析子集。

完整[训练端交接](../../交接以及jetson/气弹簧标定_训练端交接_20261126.md)按数据任务读取；桌面ZIP为此前打包版本，不自动包含后增曲线。曲线及逐点汇总在正式数据目录/标定曲线汇总。数据为电机反馈矩逆映射的装配整腿等效负载，未分离气弹簧、重力和摩擦；各点姿态不同且部分力仍漂移，尚不作为最终纯弹簧表。

历史协议和排障只查[历史入口](sysid-change-map.md)。本文不累积试次流水账；参数与启用逻辑始终以当前源码为准。

## 两车通信与范围约定

DM/DJI及CAN RX/TX离线看门狗统一100ms；CAN恢复实现两车一致。SYSID发送失败仅诊断；所有策略的CAN恢复态均不因健康告警直接撤力，髋/轮电机总线确认DEAD保留CAN故障；反馈间隙5~100ms保持最近有效请求。最大目标腿长0.33m，实际腿长超范围不单独撤力。USB临时枚举/发送计数已移除。
