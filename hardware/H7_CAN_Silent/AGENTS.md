# H7 CAN 静默辅助工程

这是用户明确要求保留在直连项目内的独立烧录辅助工程，不是 Jetson C++ 控制的依赖。
先读 ../../../AI任务工作流程.md 和 ../../AGENTS.md。
固件源自旧车 main 的 99ca4bd，只有 imcalib/bsp/can_bus.c 修改了运行行为。
不要把旧车当前未提交修改覆盖进来，不改变电源 GPIO、标定或控制参数。
三路 CAN 必须始终关闭：不启动、不接收、不发 ACK、不发送、不自动恢复。
编译使用 tools/build_silent.py，检查 build/H7_CAN_Silent/build_identity.json。
烧录必须与编译证据分开记录；未实际 verify 及总线观察，不宣称板上生效。
不提交、不推送。
