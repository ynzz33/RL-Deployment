# Step exp02 单级 20 cm 双目离线联调

## v69-dir50 Step 零速等待回切（已部署，待实车验证）

一级第一次、二级第二次承重恢复当拍进入 HANDOFF_WAIT，仍请求 A-A v20 D430 v2，前进和偏航命令归零，继续停车深度遮挡并更新 GRU。二级第一次承重恢复不进入等待。按控制拍读取 FN_left、FN_right、IMU 角度及双轮角速度，按单调时间计时。双轮等效速度取两侧角速度绝对值均值乘 0.0525 m。

- ready：左右支撑力各 >35 N，俯仰和横滚绝对值均 ≤8°，轮速 ≤0.8 m/s，连续满足 250 ms。中断后稳定时间重新计。
- fallback：等待至少 1000 ms 后，左右支撑力仍各 >35 N、俯仰绝对值 ≤12°、轮速 ≤1.0 m/s。按给定伪代码，该分支不检查横滚。未满足则保持 Step 零速。
- manual：人工退档优先，不等稳定计时。沿用原手动退出斜坡，急停仍走原撤力路径。

自动放行在策略请求拍执行。Walk fric-hiphold 6000 继承主控本体观测、历史和上拍动作，首拍零速；若仍推杆，待速度和转向回中后恢复操控。双上档仍为高位 Walk。capture.csv 增加 step_wait_ms、step_calm_ms、step_return_reason（none/ready/fallback/manual）。step_phase=3 和 step_zero_hold=1 表示等待，自动切回请求拍 step_phase=2。核对时区分请求模型和实际采用模型。

## v67-dir50 连续识别

v66 自动完成后保持双上档会停留在高位 Walk。v67 完成拍请求高位 Walk，下一拍重新等待新图识别下一处台阶，完成标志仅持续一拍。旧版每次双上档只执行一次的记录仅适用于历史版本。

## v66-dir50 双上档分级回切

默认 A-A 规则使用 48×27 深度图，零基列 14～33，行 6～10 的有效深度先按行取中位数再取中位数。前框深度 600～750 mm、与其相差小于 60 mm 的像素至少 80 个时切 Step。行 12～19 统计后方 650～850 mm 的像素数，取各相邻行对较小计数的最大值，达到 10 分为二级。仅触发时确定级数。自定义旧窗口文件不包含分级参数，正式启动未传该选项。

沿用原后摆承重判断。二级第一次承重恢复不离开 Step，仅重新计下一次后摆和承重恢复。一级一次、二级两次后切回高位 Walk，目标机高 0.30 m。capture.csv 追加 step_second_score（看触发拍）、step_levels、step_recoveries。现场标注的 21 段均匹配，未标注的第 20 段没触发。该批数据同时用于选阈值，不代表新场地准确率。

## A-A v20 双上档自动切换（v62 已部署，待实车验证）

左上右上先用 Walk fric-hiphold 6000，目标机高 0.30 m。摇杆前推沿用 0～1 m/s。D430 的 48×27 归一化图中，横向 [14,34)、纵向 [3,9) 这 120 个像素里，若有 90 个落在 0.60～0.75 m 就切 A-A v20 Step，目标机高 0.35 m。只取一帧，距离为光轴深度。该规则会响应相似距离的障碍物，尚未在无台阶的高位 Walk 采集中量化误触发率。

每个策略请求拍取已接受的 Step 动作。按电机方向合并四髋，后摆指标为 (a0+a1−a3−a4)/4，使用动作单位。峰值达到 1.5 且有过较弱侧估计支撑力低于 30 N 的阶段后，指标从峰值回落且较弱侧恢复至 30 N 记作开始恢复。后续策略拍较弱侧达到 60 N，切回 0.30 m 高位 Walk，速度继续听杆。一次双上档执行一次，保持双上档时不重复切入，退档后可再进。step_phase 的 0、1、2 分别表示未开始恢复、恢复中、已回 Walk，step_completed 是算法判定。没有碰沿、定时停车或姿态条件。

候选参数来自[九段复算](../../日志与交接包_jetson/20261222_v61_Step视觉待定复算/replay.csv)。在复算目录用 samples.py 从 v61 的 NPZ 生成 samples.bin，编译 replay.cpp 链接本工程 chassis_control 后在同目录运行。按到达时间关联深度，使用历史动作和支撑力，-1 表示没有触发。旧数据进入双上档时已使用 Step，不能据此推断新控制闭环表现或真实登台成功率。

## 历史记录：exp02 视觉待定

本地 exp02 入口使用双上档待定。板端 v53 仍为直接 Step，持续前推候选也未包含这次视觉待定改动。非视觉旧引擎保持直接选 Step。

| 阶段 | 使用模型 | 行为 |
|---|---|---|
| 左上右中 | Walk | 保持原 CH5 高度和操控 |
| 左上右上，等待视觉 | Walk | 调用 walk_leg_max()，模型目标机高 0.30 m。右杆控制移动和转向，正向速度上限暂用 Step 的 1.4 m/s |
| 确认触发 | exp02 | 在策略请求拍切换，机高指令 0.35 m，沿用 exp02 首拍清空状态。视觉只触发切模，摇杆没有满推时不自动给前进速度 |
| 已切 Step | exp02 | 视觉结果不再决定模式。CH1 ≥ 600 持续前进，未碰沿时松杆或反拉归零。碰沿后保持 300 ms 再锁零，手动退档 |
| 左上右下 | Jump 待定 | 原下蹲和跳跃逻辑 |

视觉待定复用同一个 48×27 FP32 深度包。策略线程在待定 Walk 推理后读取图像，控制线程只使用本代次有效 Walk 结果，判断是否连续命中。相同帧不累加，入档前图像、超龄、断帧、无效图和读失败均不能触发。未切模时丢图仍由操作手控制 Walk，不会自动避障；切入后仍执行原 exp02 失效保护，不自动退回 Walk。

### 标定与记录

不传 `--exp02-step-rule` 时，仅待定采集，不自动切换。规则文件一行 8 个值，依次是 `x0 y0 x1 y1 near_m far_m min_pixels frames`。窗口按原图左上角起算、左闭右开；零值忽略，其余按 0.25 + 2.25 × 像素值还原米，统计落入距离闭区间的像素数；达到数量且连续满足指定帧数时切换。参数只在启动时读取。未提供正式实车阈值。

control.csv 末尾新增 step_standby。相机记录从待定 Walk 的首次请求开始，跨切换保留同一段，退出后恢复普通记录。requests.csv 同时保存请求模型、待定标志和按到帧时间关联的图像编号；该编号不能证明实际送入学生网络的帧号。capture.csv 追加 step_standby、step_visual_trigger、step_depth_frame、step_depth_capture_ns、step_valid_pixels、step_depth_hits、step_depth_match 和 step_confirmed_frames，描述待定判定证据。后续部署需要同步更新主控和 step_record.py。

离线使用 `tools/step_exp02` 下的 CMake 目标 `step_depth_replay`，参数为记录目录、允许帧间隔毫秒、可选规则文件。读取 frames.csv 和 input.f32；输出逐帧统计和首个命中位置。到帧时刻仅用于离线估算，不复原实时线程调度。

主机 10 项回归通过。用[五段复算脚本](../../日志与交接包_jetson/20261221_v53_23f86ef8_五段复盘/replay_standby.py) 检查旧数据 1011 帧，未配置时均未触发。单元测试规则在合成平地也命中，不能用作实车配置。[原始输入方向示例](../../日志与交接包_jetson/20261221_v53_23f86ef8_五段复盘/standby_depth.png)。下一步需核对上下方向，采集高位 Walk 的平地、正对及斜对单级台阶、墙面、遮挡数据，比较误触发与漏检。

## 2026-12-21 22:08 持续前推候选（未切换运行或自启动）

基于板端 v53，新程序位于 `~/Desktop/rl-ynzz_33/step-exp02/ctrl-hold/build/jetson_control_socketcan`，摘要前缀 `a78ae4ae4db4`。仅改变 Step 接近阶段。入档先回中，右杆 CH1 ≥ 600 持续给定 1.4 m/s，取消 1500 ms 接近超时。未锁存碰沿时低于阈值即撤销前进，清空碰沿检测历史，回中后同档可重推。若同拍松杆和新冲击同时出现，松杆优先。已锁存碰沿后保持原推进 300 ms，随后锁定 Step 零速。日志 step_auto 仍表示推进中，step_aborted 保留兼容列。目标归零不等于实际静止。

主机 8 项回归和四模型 ONNX 回放通过。板端 [12 项回归](../../日志与交接包_jetson/20261221_v53_Step持续前推_候选/tests.log) 及 [策略与 PD 回放](../../日志与交接包_jetson/20261221_v53_Step持续前推_候选/worker.log) 通过，后者复用实录图像、模拟反馈和时钟。未进行带动力验证。v53 在用程序仍含 1500 ms 接近超时。

训练仓 26_wheelleg 的 [ec15754 接口](https://github.com/zn1135/wheelleg_RL_2026/blob/ec15754/docs/interfaces/20261221-step-exp02-d430-link-validation.md)，模型 20261221_exp02_single_level_d430_v1。

## 2026-12-21 21:43 v53 已切换

[板端核验](../../日志与交接包_jetson/20261221_v53_exp02_CAN/verify.txt) 对应运行和自启动 20261221-socketcan-d16-walk5400-step-exp02-jump100-can-rebind-v53，主程序 7788，双目 7791，首次会话 23f86ef8bf62496e9b387824b7166555。原 Step 槽已改为 exp02，读取 /dev/shm/step-exp02/latest。采用此前独立验证的 50 ms 帧龄上限，尚未通过带动力验收。下方 v52 和候选状态为历史记录。

启动后主控先于相机 READY。相机发布需先等新鲜 Idle，跟随新控制会话。切换前曾有一次 D430 时间映射异常触发相机服务自动重启。切换后 D16 自检两次 4/4，待机无许可、无故障、六路零请求。旧引擎兼容警告仍存在。未验证 v53 整机冷启动、带动力闭环和物理断链恢复。

## 部署基线 v52

以 [v52 发布核对记录](../../日志与交接包_jetson/20261221_v52_Jump6500_100/verify.txt) 中的 `20261221-socketcan-d16-walk5400-step3300-jump100-step300-walk3-v52` 为基线。保留 Walk 5400、Step v19-3300、Jump v8-6500 ×1.0 和原 Step 碰沿后推进 300 ms。视觉策略使用独立引擎及独立记忆，尚未选定视觉策略的碰沿与停车时序。

本地 chassis_config.hpp 统一为 LF 后与 [v52 构建记录](../../日志与交接包_jetson/20261221_v52_Jump6500_100/build.py) 的目标摘要一致。仓库通用启动模板仍引用 step4300.engine，后续打包应核对 v52 实际发布脚本及 step3300.engine 的身份，不能直接套用模板。板端运行身份在联调前重新核实。

## 数据与状态

[exp02.hpp](../src/control/rl/exp02.hpp) 中 preprocess 接收经采集方验证为 848×480 的 Z16 和真实米比例，保留视场、左 59 列置零、像素中心最近邻缩采、0.25～2.50 m 有效、归一化至 27×48。实机光轴深度与训练射线距离尚未对齐。

采集方以单调时钟的采集时间发布 Frames。策略实例显式 reset 后，每 10 ms 用独立连续策略拍号调用 Session::step。输入前 19 项需按训练约定提前缩放，末六项由 Session 填入上拍限幅动作。Engine 仅执行五张量推理，Session 持有全部 229 维状态。返回六维限幅动作，无电机输出。重置后以时间戳隔离旧帧，等待新图。帧龄上限由调用方提供，测试值不作为装车参数。

帧无效、缓存争用、拍号异常或推理失败会拒绝输出并要求复位。当前异常处理仅供离线验证。正式接入前须确定时间同步、缓存争用处理、失步判定、复位联锁、故障交接与切回 Walk 的历史初始化。禁止断流自动切盲策略。

## 复算

在部署工程根目录执行，TRAINING 指向含 ec15754 的训练仓。Python 需要 numpy 与 onnxruntime。提取使用 git show，不更改训练仓工作树。

```sh
python tools/step_exp02/prepare.py "$TRAINING" build-exp02
cmake -S tools/step_exp02 -B build-exp02/host
cmake --build build-exp02/host
ctest --test-dir build-exp02/host --output-on-failure
python tools/step_exp02/loop.py build-exp02 build-exp02/host/exp02_loop
```

Windows 单配置生成器的程序名加 .exe。主机使用 ONNX Runtime CPU。固定 256 组单拍的动作/状态最大绝对误差为 7.63e-6 / 5.96e-8，四段各 64 拍递推为 7.84e-6 / 8.94e-8。递推只回填状态，保留训练包的观测。前 64 拍为零图，仅用于模型验证。另用其余 192 拍通过 C++ 会话和 ONNX 双向回放，逐拍核对输入记忆及上拍动作，复位三次。该测试改变了观测动作槽，不与固定动作参考值比较。

## v52 控制链回放

工程根目录编译 `exp02_v52_host`。该目标复用 v52 的 LiveInput、ChassisControl 和 Step 交接测试场景，使用同步回放模拟策略返回，没有 PolicyWorker 异步调度、设备输入或发送器。运行前先按上文生成 build-exp02 下的模型。

```sh
cmake -S . -B build-exp02/v52 -DDIRECT_BUILD_CONTROL_TESTS=ON
cmake --build build-exp02/v52 --target exp02_v52_host
python tools/step_exp02/v52.py "$TRAINING" build-exp02 build-exp02/v52/src/control/exp02_v52_host --age-ms 40
```

默认生成 30 Hz 合成 Z16。四个 ONNX 均按文件摘要核对。旧三模型与视觉替代 Step 两组分别执行 Walk → Step → Walk 和 Walk → Step → Walk → Jump → Walk → Step，实际共调用 Walk 654 拍、Jump 12 拍、原 Step 54 拍、视觉 Step 54 拍。三次进入视觉策略都清零状态及上拍动作。试验性回切方案将首拍普通观测的动作槽清零并复制五帧，滚动五拍后恢复 v52 原历史。仅在联调路由内生效。40 ms 为合成测试值，15 ms 反例触发拒绝。模拟首帧在切入后 1 ms 到达，尚未验证实际等待首帧的行为。

[capture.py](../tools/step_exp02/capture.py) 依赖 pyrealsense2，限定序列号 116622071784。无动力独立采集时传入新的归档文件路径，保存 30 帧及相对设备时间，并将标准输出中的主机到达时间和缺帧数一并归档。回放增加 `--depth 文件路径`。记录为小端 float 米比例，随后每帧为 int64 相对纳秒及 848×480 个 uint16。每次进入从首帧重播，未和实车本体观测同步。采集文件格式和时钟重复拒绝仅经模拟测试。

板端启用 DIRECT_BUILD_SOCKETCAN_LIVE 和 DIRECT_BUILD_CONTROL_TESTS 后单独构建 `exp02_v52_check`，参数依次为深度记录、回放允许帧龄毫秒、Walk/Step/Jump/exp02 四组引擎路径和对应摘要。该目标不参与默认构建，不改变服务入口。板端分支已用本机 ARM64 头文件交叉编译为对象，未链接或运行。

## 2026-12-21 Jetson 独立部署

SSH 别名 Jetson_wheelleg 已验证指向 10.42.1.75。板端目录 `/home/imca/Desktop/rl-ynzz_33/step-exp02`。原 v52 服务 PID 956 保持运行，最后一次核对等待遥控、髋未使能。未修改服务或启动实车视觉控制。

板上没有 trtexec 和 pyrealsense2，本次使用 build_engine.cpp 调用 TensorRT C++ API 构建 FP32 引擎，关闭 TF32，工作区 512 MiB。check 与 v52 链接实际 v52 工程的静态库。两次 256 组单拍及递推检查最大动作误差 4.77e-6，最大状态误差 7.46e-8 以内。首轮最大 1.854 ms 以内，复测单拍与递推 P95 分别为 0.344 和 0.332 ms，仅含推理及拷贝同步。

capture_c.py 通过板端 librealsense2 采集 30 帧，序号 15 至 44。v52 使用 depth.bin 和 40 ms 回放阈值通过两组切模场景，视觉进入 3 次共 54 拍。原引擎存在设备型号兼容警告，多实例还有 logger 警告。回放无电机发送器，模拟反馈与实拍深度未同步。下一步验证异步调度、实际数据龄、USB 并行负载及失效处理。

[录像和板端验证记录](../../日志与交接包_jetson/20261221_v52_exp02_D430_2039/evidence.tgz) 已与板端校验一致，包含 depth.bin、capture.log、check.log、timing.log、v52.log、verify.txt 和联调源码。以下为有 trtexec 的环境可选构建方法。

## v52 实车同步记录（2026-12-21 20:48）

在 Jetson_wheelleg 的 v52 会话 fcddf8c9acbd4afd880f21908f831342 启动独立用户临时服务 step-d430-fcddf8c9，运行 [step_record.py](../tools/step_exp02/step_record.py)，仅限本次会话。服务以 imca 身份读取 control.csv，持续采集 D430，用单调到帧时间对齐已刷新的日志，控制日志停止更新时退出。不改变 v52 自启动、控制引擎和控制许可。

数据在该控制会话的 d430/step-起始纳秒/ 下。从 RL 首个 profile=3 请求开始，至首次不同策略请求或退出 RL 为止，左闭右开，无额外前后录制。depth.bin 按到帧相对时间记录原始 Z16，input.f32 逐帧保存 27×48 预处理结果，frames.csv 含设备时间、时间域、到帧时间、帧号和缺帧，requests.csv 以 request_ns 对齐 control.csv.policy.csv。请求前还没有本段图像时对应项为空。summary.json 记录结束原因和帧数。

图像只供对齐分析，arrival_age_ms 只计算从主机收到图像至请求的时间。Step3300 未消费深度，不生成视觉 GRU 记忆。主机和板端用原会话前 8000 行加合成帧测试，识别到 489 次请求、148 帧、一次退出。独立相机进程的实际切档采集须另核对。

## 2026-12-21 21:06 v52 + exp02 + CAN 重绑候选

板端 `~/Desktop/rl-ynzz_33/step-exp02/ctrl/build/jetson_control_socketcan` 摘要前缀 22b317f0d3a1。[核验记录](../../日志与交接包_jetson/20261221_v52_exp02_CAN_候选/identity.txt) 已核对 CAN 恢复的实际调用点。原 v52 服务 PID 956 和原独立记录进程未替换。候选需启用 DIRECT_EXP02_CANDIDATE，显式提供 exp02 的 Step 引擎、帧文件与帧龄限制；对应记录进程增加可选的 tmpfs 发布功能。运行中的记录器未开启发布。

候选在双上档原始输入时建立图像准备时间，取图以 GLOBAL_TIME 换算的单调采集时间为准。无新鲜首帧、断流、时序异常或推理失败拒绝本段后续动作，不自动切盲策略。尚需验证首帧、重新切档、代次切换、故障后撤出与许可，不得据此放行实车。候选尚未记录完整视觉 h_in/h_out。

板端 [18 项回归](../../日志与交接包_jetson/20261221_v52_exp02_CAN_候选/can-final.log) 和 [6 项补测](../../日志与交接包_jetson/20261221_v52_exp02_CAN_候选/additional.log) 均通过，重绑重复一次。原会话 step-1217315271554 共 183 帧通过发布及读取一致性检查；后台线程和 PD 场景使用其中部分帧，54 拍为模拟时钟。实机实时闭环、CAN 物理断链和独立撤力未验证。训练交付只允许单级 20 cm 链路联调。

## 2026-12-21 21:25 双目采集独立自启动

step-exp02-depth.service 已替代临时记录进程，active、enabled，发布 /dev/shm/step-exp02/latest。只读跟随 jetson-direct 会话，等待新鲜 Idle 和失能标志后采集；该标志不能单独证明四髋均已物理失能。若会话 d430 目录不可写则使用 ~/Desktop/rl-ynzz_33/step-exp02/records/session-对应ID/d430。尚未实际重启验收。

切换独立服务前用同版发布逻辑、实时图像和实录本体做 [612 拍独立推理](../../日志与交接包_jetson/20261221_v52_exp02_CAN_候选/live-2124.csv)，限龄 50 ms 只用于测试。有效 612 拍，提交到结果取回最长 1.11647 ms。未连接 PD 或电机。电机控制和自启动仍是 v52，未启用 exp02。右前髋在本次撤出时缺失失能确认，见[原始反馈](../../日志与交接包_jetson/20261221_v52_exp02_CAN_候选/fcddf8c9_2518706ms/raw_can.csv)。

## 可选构建方法

在目标板独立目录核验包再构建。需要 TensorRT、CUDA 和 trtexec。下列步骤没有在板端执行。禁用 TF32 作为首次 FP32 对齐基线。保存引擎摘要和构建日志，重用引擎前核对可信摘要。

```sh
(cd build-exp02 && sha256sum -c SHA256SUMS) || exit 1
echo '6efda114a950db25dc895863d795f3fb62d9a3ae4dfb4da9adcf29da08898d13  build-exp02/vectors.bin' | sha256sum -c - || exit 1
cmake -S tools/step_exp02 -B build-exp02/board -DEXP02_TRT=ON && cmake --build build-exp02/board || exit 1
trtexec --onnx=build-exp02/policy.onnx --noTF32 --skipInference --saveEngine=build-exp02/exp02.engine >build-exp02/build.log 2>&1 || exit 1
sha256sum build-exp02/exp02.engine >build-exp02/engine.sha256
build-exp02/board/exp02_check build-exp02/exp02.engine "$(cut -d' ' -f1 build-exp02/engine.sha256)" build-exp02/vectors.bin
```

检查器预热五拍，报告含拷贝及同步的最坏推理时间。动作和状态最大绝对误差暂用 1e-4 作本地筛查，非训练侧实车验收门槛。ARM64 对象编译不代表板端链接、执行或满足 10 ms。下一步核对 D430 的采集及帧龄、USB 拓扑和并行负载，再进行无动力联调。
