/*
 * 集中保存大机的几何、驱动映射、补偿表、遥控和LQR/RL参数。
 * 节拍/功能开关在头文件，具体数值在machine_big；物理标定值须由作者台架确认。
 */
#include "machine_config.h"
fallen_process_param_t fallen_process_param = {
    /* 普通起立腿长 */
    .length_rate             = 0.5f,                            /* 腿长 m/s */
    .angle_rate              = 15.0f,                            /* 普通自起准备位及摆正 rad/s */
    .recovery_angle_rate     = 2.0f,                            /* 倒置前点对齐及翻身 rad/s */
    .length_tol              = 0.02f,                           /* 伸/收腿到位容差 m */
    .angle_tol               = 0.2f,                            /* 准备位/摆正及倒置前点共用容差 rad */

    .extend_len              = 0.28f,                           /* 目标 m */
    .length_timeout          = 1.5f,                            /* 伸/收腿超时 s */

    /* 普通起立摆角 */
    .front_angle             = 1.20f,                           /* 普通前侧，CSV初姿约1.73~1.76 rad */
    .normal_swing_window     = 1.0f,                            /* 普通身下入口，不绕前/后准备位 rad */
    .rear_angle              = -1.42f,                          /* 后点 rad */
    .angle_timeout           = 1.5f,                            /* 后摆/摆正超时 s */

    /* 收腿与站立 */
    .retract_len             = 0.15f,                           /* 目标 m */

    /* 摆角串级PD */
    .angle_pos_kp            = 45.0f,                           /* 位置 P */
    .angle_pos_kd            = 15.0f,                           /* 位置 D */
    .angle_speed_kp          = 5.0f,                            /* 速度 P */
    .angle_speed_kd          = 5.0f,                            /* 速度 D */
    .angle_speed_max         = 10.0f,                           /* 目标 rad/s */

    /* 翻倒恢复 */
    .recovery_settle_time    = 0.05f,                            /* 缓冲 s */
    .recovery_len            = 0.28f,                           /* 扫腿长 m */
    .recovery_front_angle    = 1.45f,                           /* 作者确认的倒置前点 rad */
    .recovery_pitch_tol      = 0.6f,                            /* 回正窗口 rad */
    .recovery_stall_time     = 0.3f,                            /* 卡住 s */

    /* 持稳与交接 */
    .stable_time             = 0.05f,                           /* 持稳 s */
    .support_time            = 0.4f,                            /* 支撑渐入 s */

    /* 失败重试 */
    .retry_wait              = 0.3f,                            /* 撤力等待 s */
    .recovery_retry_max      = 5u,                              /* 重试次数 */
};

/* Leg3 原模型常量 */
const machine_spring_cfg_t machine_spring_leg3 = {
    0.05F, 0.45F, 0.1066F, 0.105F, 0.0473512858F,
    0.0206288453F, 0.213803F, 0.0103144227F, 0.0525F, 150.0F
};
/* 现有有效质心节点 */
static const machine_gravity_node_t gravity_nodes_big[] = {
    {0.12f, 1.547540780f, 0.082774438f},
    {0.13f, 1.482622500f, 0.083321300f},
    {0.14f, 1.422705770f, 0.083949737f},
    {0.15f, 1.366822240f, 0.084648691f},
    {0.16f, 1.314255480f, 0.085410394f},
    {0.17f, 1.264462590f, 0.086229079f},
    {0.18f, 1.217022660f, 0.087100260f},
    {0.19f, 1.171603200f, 0.088020340f},
    {0.20f, 1.127936120f, 0.088986315f},
    {0.21f, 1.085801010f, 0.089995585f},
    {0.22f, 1.045013310f, 0.091045864f},
    {0.23f, 1.005415920f, 0.092135100f},
    {0.24f, 0.966871858f, 0.093261413f},
    {0.25f, 0.929259896f, 0.094423070f},
    {0.26f, 0.892470241f, 0.095618449f},
    {0.27f, 0.856401622f, 0.096846037f},
    {0.28f, 0.820958257f, 0.098104380f},
    {0.29f, 0.786047876f, 0.099392131f},
    {0.30f, 0.751579165f, 0.100707993f},
    {0.31f, 0.717459798f, 0.102050722f},
    {0.32f, 0.683594167f, 0.103419140f},
};
static const machine_gravity_cfg_t gravity_big = {
    .mass = 1.408f,
    .gravity = 9.81f,
    .nodes = gravity_nodes_big,
    .count = sizeof(gravity_nodes_big) / sizeof(gravity_nodes_big[0]),
};
/* 固定大机配置，所有控制模块共用machine接口。 */
static const machine_cfg_t machine_big = {
    .name = "big_wheelleg",
    /* 作者批准AUTO首轮：LHX目标，控制参数与自起同源，实机越阶待验证。 */
    .stair = {
        .mode = STAIR_MODE_AUTO,
        .detection = {
            .confirmed = 1u,
            .minimum_length = 0.3f, .minimum_forward_speed = 0.0f,
            .angle_threshold = -0.01f, .acceleration_threshold = -60.0f,
            .acceleration_tau = 0.01f, .confirm_time = 0.005f,
        },
        .process = {
            .confirmed = 1u,
            .angle_rate = 4.0f,
            .stall_angle_progress = 0.01f,
            .angle_tolerance = 0.1f, .confirm_time = 0.05f,
            .swing_timeout_ms = 1500u,
            .total_timeout_ms = 3000u, .stall_timeout_ms = 300u, .wait_ms = 300u,
        },
    },
    /* 跳跃：全部为待台架试用值，未接入控制流程；confirmed=0拒绝启动。 */
    .jump = {
        .process = {
            .confirmed = 0u,
            .crouch_len = 0.15f, .crouch_tol = 0.01f, .crouch_hold = 0.03f,
            .thrust_force = 100.0f, .thrust_ramp = 25.0f, .thrust_len = 0.30f,
            .liftoff_ratio = 0.3f, .liftoff_speed = 0.3f, .liftoff_time = 0.01f,
            .retract_len = 0.27f, .retract_rate = 3.0f, .flight_kp = 3000.0f, .flight_kd = 60.0f,
            .touchdown_ratio = 0.3f, .touchdown_compression = 0.015f, .touchdown_speed = 0.5f, .touchdown_time = 0.005f,
            .land_len = 0.20f, .land_rate = 0.3f, .land_time = 0.15f, .land_kp = 800.0f, .land_kd = 150.0f,
            .angle_kp = 20.0f, .angle_kd = 1.5f, .angle_torque_max = 10.0f,
            .pitch_max = 0.5f, .roll_max = 0.4f, .angle_max = 0.8f,
            .crouch_timeout_ms = 1500u, .thrust_timeout_ms = 350u, .flight_timeout_ms = 600u,
            .handoff_timeout_ms = 300u, .total_timeout_ms = 3000u, .wait_ms = 300u,
        },
    },
    /* 遥控：死区为DR16计数，速度m/s、偏航rad/s、腿长m */
    .rc = {
        .deadband_vel = 10u,
        .deadband_yaw = 20u,
        .deadband_len = 20u,
        .vel_max = 3.0f,
        .vel_max_rev = 3.0f,
        .yaw_max = 5.0f,
        .len_init = 0.15f,
        .len_rate = 1.3f,
    },
    /* IMU安装映射；只迁移，不改标定 */
    .imu = {
        .eul_src   = {0,1, 2},
        .eul_sign  = {-1, 1, 1},
        .gyr_src   = {1,0, 2},
        .gyr_sign  = {-1, 1, 1},
        .acc_src   = {1,0, 2},
        .acc_sign  = {-1, -1, -1},
        .quat_src  = {1, 0, 2},
        .quat_sign = {-1, 1, 1},
    },
    /* 十态平衡及腿长/roll控制 */
    .lqr = {
        /* 向心前馈：mass kg、track/height_offset m、gain倍率 */
        .turn_comp = {25.544f, 0.42551f , 0.07113f, 0.2f},
        .motion_guard = {MACHINE_MOTION_GUARD_ENABLE, 0.70f, 3.0f}, /* 试用包线；放宽rad/s² */
        /* 十态姿态参考rad及yaw反馈开关 */
        .reference = {
            .leg_trim = {-0.0f, -0.0f},
            .pitch_trim = 0.0f * (3.14159265358979323846f / 180.0f),
            .yaw_hold = 1u,
            .yaw_rate_hold = 1u,
        }, /* 十态姿态参考及偏航反馈开关 */
        /* 停车位置保持：距离m、速度m/s、角度rad */
        .position_hold = {
            .pos_target = 0.17f,
            .pos_reset_dist = 3.5f,
            .pos_arm_vel = 0.15f,
            .pos_leg_tol = 0.15f,
            .pos_hold = 1u,
        }, /* 停车位置保持；m、m/s、rad */
        /* 1kHz低通α：pitch/yaw/roll角速度、高度速度 */
        .filter = {
            .lpf_alpha = {0.6f, 0.6f, 0.01f, 0.30f},
        }, /* 状态低通，顺序见结构体 */
        /* 四态：轴向力/偏置N，参考加速度m/s² */
        .roll_height = {
            .leg_force_min = -10.0f,
            .length_ref_accel_max = 1.0f,
            .roll_height_bias_common_max = 150.0f,
            .roll_height_bias_diff_max = 40.0f,
            .support_force = {25.544f * 9.81f * 0.5f, 25.544f * 9.81f * 0.5f},
        }, /* 四态轴向/高度控制；N、m/s² */
        /* 原PD：左右腿长度输出N，roll差动力N，Kd原换算口径不变 */
        .pd = {
            .leg_len = {
            { .kp = 2200.0f, .ki = 0.0f, .kd = 25000.0f, .max_output = 5000.0f, .integral_limit = 0.0f },
            { .kp = 2200.0f, .ki = 0.0f, .kd = 25000.0f, .max_output = 5000.0f, .integral_limit = 0.0f },
        },
            .roll = { .kp = 600.0f, .ki = 0.0f, .kd = 100.0f, .max_output = 5000.0f, .integral_limit = 0.0f },
        }, /* 原腿长/roll PD；参数口径保持 */
        /* 十态轮/腿摆矩输出开关 */
        .output = {
            .wheel_enable = 1u,
            .leg_swing_enable = 1u,
        }, /* 十态输出通道选择 */
    }, /* lqr */
    /* RL观测、动作、恢复及新鲜度 */
    .rl = {
        .motor_sign = {1, 1, -1, -1, 1, -1},
        .motor_zero = {0.0f, 0.0f, 0.0f, 0.0f},
        .nominal_pos = {-0.487548558f, 0.427590504f, 0.487548557f, -0.427590505f},
        .position_limit_center = {0.0f, 0.0f, 0.0f, 0.0f},
        .observation = {
            .gyro_scale = 0.25f, .height_scale = 5.0f, .joint_vel_scale = 0.05f,
            .obs_clip = 100.0f, .velocity_command_scale = 2.0f,
            .pitch_target_deg = 0.0f,
            .velocity_command_limit = 2.0f,
            .yaw_rate_command_limit = 1.0f,
            .height_command_min = 0.24f,
            .height_command_max = 0.28f,
        },
        .torque = {
            .pos_scale = 0.5f,
            .wheel_vel_scale = 10.0f,
            .p_gains = {30.0f, 30.0f, 30.0f, 30.0f},
            .d_gains = {2.0f, 2.0f, 2.0f, 2.0f},
            .wheel_gain = {0.1f, 0.1f},
            .position_limit = 3.14f,
            .wheel_speed_limit = 58.4f,
            .leg_torque_limit = 40.0f,
            .wheel_torque_limit = 3.9f,
        },
        /* 8000行走终止判据；不使用高度代理或旧趴地恢复。 */
        .recovery = {
            .terminal_gravity_z = -0.1f,
            .terminal_ms = 1010u,
        }, /* 公共起立/恢复过程 */
        /* RL动作新鲜度/就绪期限，ms */
        .timing = {
            .action_timeout_ms = 100u,
            .ready_timeout_ms = 100u,
        }, /* RL动作新鲜度期限，ms */
    }, /* rl */
    /* 轮驱动：型号、传动、限矩Nm及实机标定 */
    .wheel = {
        .dji_gear_ratio = 15.3333333f,
        .dji_trq_clamp = (0.30f * 20.0f) * (15.3333333f / 19.2f),
        .wheel_r = 0.0525f,
        .dji_sign = {{-1, -1}, {1, 1}},
        .dji_bus = 3,
    }, /* 轮驱动：型号、传动、限矩、总线和标定 */
    /* 髋驱动：MIT刻度和限矩分开，左前/左后/右前/右后 */
    .hip = {
        .dm_pos_max = 3.14159f,
        .dm_vel_max = 45.0f,
        .dm_trq_max = 54.0f,
        .dm_trq_clamp = 40.0f,
        .dm_sign = {{1, 1}, {1, 1}, {-1, -1}, {-1, -1}},
        .dm_bus = {1, 1, 1, 1},
        .dm_zero = {0.4611f, 2.0451f, 0.4611f, 2.0451f},
    }, /* 髋驱动：MIT刻度、限矩、总线和标定；不改物理值 */
    /* 机构：杆长/工作范围m，角偏置rad */
    .leg = {
        .leg_lu = 0.21f,
        .leg_lg = 0.25f,
        .leg_len_min = MACHINE_BIG_LEG_LEN_MIN,
        .leg_len_max = MACHINE_BIG_LEG_LEN_MAX,
        .leg_off_phi0 = {-0.0f, -0.0f},
    }, /* 机构几何及机械工作范围 */
    /* 公共弹簧/腿自重物理补偿 */
    .compensation = {
        .spring = &machine_spring_leg3,
        .gravity = &gravity_big,
    }, /* 公共物理补偿模型 */
    /* 8000行走终止判据；不使用高度代理或旧趴地恢复。 */
    .recovery = {
        .fallen_support_angle_range = 0.6f,
    }, /* 公共起立/恢复过程 */
};
const machine_cfg_t *const machine = &machine_big;
