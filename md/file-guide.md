# H7_RL 旧车总览

本文为入口摘要，参数、布局和启用路径以当前源码及本次构建身份为准。旧试验详见[历史入口](sysid-change-map.md)，不要将旧“当前”段落当现行配置。

## 控制链与源码入口

- [freertos.c](../Core/Src/freertos.c)：创建任务与节拍。
- [task_comm.c](../imcalib/task/task_comm.c)：通信状态与反馈发布；[task_imu.c](../imcalib/task/task_imu.c)：IMU。
- [task_actuation.c](../imcalib/task/task_actuation.c)：执行拍快照、策略、候选计算和统一输出。
- [control_compute.c](../imcalib/task/control/control_compute.c)、[control_output.c](../imcalib/task/control/control_output.c)：控制计算和最终出力许可。
- [machine_config.c](../imcalib/config/machine_config.c)及[.h](../imcalib/config/machine_config.h)：机型参数/周期/开关。几何见[leg_solver.c](../imcalib/Algorithm/estimation/leg_solver.c)，LQR见Algorithm/lqr，RL见Algorithm/rl，自起等动作见Algorithm/process。
- [rc_command.c](../imcalib/task/service/rc_command.c)：拨杆唯一解码点；测试前查当前分支，不沿用另一车模式。

## Jetson和诊断

RL策略由Jetson推理，H7负责反馈/观测、动作校验、板端执行和最终许可。当前模型契约、观测维数、动作期限先查[jetson_protocol.h](../imcalib/common/inc/jetson_protocol.h)、[jetson_usb.c](../USB_DEVICE/App/jetson_usb.c)和本次模型元数据，旧RL35/39/其他模型说明仅历史。

Jetson工具在tools/jetson，部署入口在RL_Jetson_Nona；不要默认读模型日志或整套部署文档。JRL2实控日志与旧H7LAT/H7OUT专用采集不能混用。

VOFA入口[vofa_debug.c](../imcalib/task/service/vofa_debug.c)，布局版本/通道以当前启用赋值为准，旧文档曾记录5013。排查先核零基索引、单位和实际烧录版本；不把此车数据按新车6117解读。SYSID在[对应模块](../imcalib/task/control/system_identification/joint_sysid.c)，旧车与新车不是同一测试实现。

## 构建与验证边界

EIDE入口[.eide/eide.yml](../.eide/eide.yml)，Keil入口[uvprojx](../MDK-ARM/CtrBoard-H7_ALL.uvprojx)，CubeMX入口[.ioc](../CtrBoard-H7_ALL.ioc)。工具链及链接地址查当前配置；独立构建用匹配参数，不能把历史HEX当本次结果。

本次仅精简文档，未构建、烧录或重新验证旧车控制效果。现有脏工作区保留，不恢复旧参数、不借整理改算法。新车标定源码与数据见[新车总览](../../H7_NewCar_SysID/md/file-guide.md)，不要反向覆盖旧车。

## 阅读预算

默认只读共享流程、公共规则和本文。遇到具体模块再读对应C/H及必要专题；历史按sysid-change-map入口检索。总览只维护当前职责/入口/未完成项，不追加逐次测试流水账。

## 两车通信与范围约定

DM/DJI及CAN RX/TX离线看门狗统一100ms；CAN恢复实现两车一致。SYSID发送失败仅诊断；所有策略的CAN恢复态均不因健康告警直接撤力，髋/轮电机总线确认DEAD保留CAN故障；反馈间隙5~100ms保持最近有效请求。最大目标腿长0.33m，实际腿长超范围不单独撤力。USB临时枚举/发送计数已移除。

DM驱动状态码8~E须连续100ms才确认为故障，正常帧立即清计时；待确认期间只沿用此前已确认使能，未使能电机不冒充使能。下档/离线条件不延长。新机日志valid_mask的bit8~23保留LF/LR/RF/RR各4位原始状态码，不改变低位有效/稳定标志。

四髋固定输出红线：所有策略/纯力矩驱动/CAN提交统一±40Nm，MACHINE_DM_OUTPUT_LIMIT_NM=40，dm_trq_clamp同源；禁止调大或调小这个上限，调PID/采集模式也不例外。MIT协议编码/反馈解码均为±40Nm，与电机内部配置相同。后续检查必须执行tools/check_dm_torque_limit.py，并核对最终日志/编码帧；历史50Nm记录仅作历史不可恢复。

2026-11-27作者确认：电机内部协议一直为±40Nm，此前软件±54Nm刻度错误；历史原始日志保留并另附刻度勘误，反馈矩/逆解力乘40/54才是协议一致值，请求矩需按当次实际编码复核。不得将历史错误刻度恢复。
