/**
 * @file    app_config.h
 * @brief   全工程集中配置：通信协议常量、模式档位取值、时间阈值、舵机 ID、动作时间与限速参数。
 * @owner   电控B（"底盘"分区由电控A 维护）
 *
 * 修改原则：
 * 1) 只放"有配置意义"的值，不放纯粹的局部临时数字；
 * 2) 改这里可能影响多个模块，改完必须重新编译并通知协作者；
 * 3) 帧头/类型/键位/档位取值改动等于改协议，必须同步视觉C、手柄固件与硬件；
 * 4) 本文件被 application 与 components 共同引用（组内约定：协议常量集中于此）。
 */

#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include "bsp_log.h"    /* app -> bsp：应用层用日志函数，bsp 层不反向依赖 */

/* ===================== 〇、构建开关（比赛前按注释改） ===================== */
#define APP_LOG_ENABLE          1       ///< 日志总开关：1=开(开发) / 0=关(比赛)
#define APP_SELFTEST_ENABLE     1       ///< 上电自检：1=开(开发) / 0=关(比赛)
#define APP_SERIAL_CMD_ENABLE   1       ///< 串口调试命令：1=开(开发) / 0=关(比赛)
/* 比赛固件：三个都改成 0 */

/* ---- 日志宏：APP_LOG_ENABLE=0 时整段调用在编译期消失 ---- */
#if (APP_LOG_ENABLE != 0)
#define LOG(...)                BSP_Log_PrintFormat(__VA_ARGS__)
#else
#define LOG(...)                ((void)0)
#endif

/* ===================== 一、通用帧结构（owner：电控B） ===================== */
#define APP_FRAME_HEAD0                 0xAAU   ///< 帧头第 1 字节
#define APP_FRAME_HEAD1                 0x55U   ///< 帧头第 2 字节
#define APP_PROTOCOL_VER                0x01U   ///< 视觉协议版本（V1.0）
#define APP_PROTOCOL_VER_RC             0x03U   ///< 遥控协议版本（帧协议 V2.0 起）

/* 帧类型 */
#define APP_FRAME_TYPE_VISION_ROUTE     0x10U   ///< 视觉：号码牌选路
#define APP_FRAME_TYPE_VISION_LIGHT      0x11U   ///< 视觉：信号灯颜色
#define APP_FRAME_TYPE_VISION_HB        0x12U   ///< 视觉：心跳
#define APP_FRAME_TYPE_REMOTE           0x20U   ///< 遥控帧

/* 整帧长度（字节） */
#define APP_FRAME_LEN_VISION_ROUTE      10U     ///< 选路帧
#define APP_FRAME_LEN_VISION_LIGHT       10U     ///< 灯色帧
#define APP_FRAME_LEN_VISION_HB         8U      ///< 心跳帧（AA 55 01 12 02 state fps CRC）
#define APP_FRAME_LEN_REMOTE            16U     ///< 遥控帧（V2.0：16 字节，删 load、加右杆两轴）
#define APP_FRAME_LEN_REMOTE_DATA       10U     ///< 数据段：vx/vy/vx2/vy2/btn_low/btn_high/mode/terrain/slot/seq
#define APP_FRAME_RC_CRC_SPAN           13U     ///< 遥控 CRC 覆盖偏移 2~14 共 13 字节（V2.0）

/* 视觉数据字段取值 */
#define VISION_ROUTE_INVALID            0U      ///< route = 0 表示没看见
#define VISION_LIGHT_UNKNOWN             0U      ///< color = 0 表示没看见
#define VISION_LIGHT_RED                 1U      ///< 红灯
#define VISION_LIGHT_GREEN               2U      ///< 绿灯
#define VISION_LIGHT_YELLOW              3U      ///< 黄灯

/* ===================== 二、视觉消息参数（owner：电控B） ===================== */
#define VISION_CONF_MIN                 75U     ///< 数字和绿灯的最低置信度
#define VISION_STOP_LIGHT_CONF_MIN      55U     ///< 红灯、黄灯的最低置信度
#define VISION_GREEN_CONFIRM_FRAMES     1U      ///< 连续有效绿灯消息数
#define VISION_MSG_TTL_MS               200U    ///< 消息有效期（ms）
#define VISION_HB_TIMEOUT_MS            3000U   ///< 心跳超时（ms）

/* 心跳 state 位（视觉 V2.0 起启用高位，帧长仍是 2 字节） */
#define VISION_STATE_ONLINE             0x01U   ///< bit0：视觉在跑
#define VISION_STATE_FPS_VALID          0x02U   ///< bit1：fps 字段有效
#define VISION_STATE_VERSION_SHIFT      2U      ///< bit2..4：软件主版本号
#define VISION_STATE_VERSION_MASK       0x1CU   ///< 取版本用的掩码
#define VISION_ERROR_FRAME_MAX          10U     ///< 连续错误帧上限，超过判链路异常

/* ===================== 三、遥控参数（owner：电控B） ===================== */
#define RC_FRAME_RATE_HZ                30U     ///< 手柄发送频率（协议 V1.3 约定）
#define RC_JOY_DEADZONE                 8       ///< 摇杆死区（百分比，±8）
#define RC_AXIS_MAX                     100     ///< 摇杆输出上限（百分比满速）
#define RC_SNAP_RANGE_PCT               15      ///< 修正档吸附范围（%）：偏小的轴 <=15 才吸附到主轴
#define RC_ROT_FAST_PCT                 100     ///< 快速旋转输出（百分比）
#define RC_ROT_SLOW_PCT                 40      ///< 精细旋转输出（百分比，数值待定）
#define RC_RX_WARN_MS                   150U    ///< 丢帧告警阈值（ms）
#define RC_RX_LOST_MS                   3000U   ///< 判定链路丢失（ms）；30Hz 下 300ms 太容易误判
#define RC_SEQ_MISS_WARN                5U      ///< 单次 seq 跳变超过该值即记一次链路抖动
#define RC_BTN_DEBOUNCE_MS              20U     ///< 按键消抖时间（ms）
#define RC_STOP_RAMP_MS                 200U    ///< 摇杆归零/停车斜坡（ms）

/* btn_low：动作键 + 旋转键（位定义） */
#define RC_BTN_ARM_PREPARE              0x01U   ///< 夹取预备：任意态->安全位 → 伸臂态
#define RC_BTN_ARM_STOW                 0x02U   ///< 收纳：任意态 → 收纳位
#define RC_BTN_ARM_SAFE                 0x04U   ///< 安全位：任意态 → 垂直安全位
#define RC_BTN_ARM_SLOT                 0x08U   ///< 槽位：移到位
#define RC_BTN_ROT_FAST_LEFT            0x10U   ///< 快速左旋（按住）；调试模式：选关节 1（底座）
#define RC_BTN_ROT_FAST_RIGHT           0x20U   ///< 快速右旋（按住）；调试模式：选关节 2（下臂）
#define RC_BTN_ROT_SLOW_LEFT            0x40U   ///< 精细左旋（按住）；调试模式：选关节 3（上臂）
#define RC_BTN_ROT_SLOW_RIGHT           0x80U   ///< 精细右旋（按住）；调试模式：选关节 4（夹爪）

/* btn_high：功能键 + 单控选择
 *   bit0 精细 / bit1 急停 / bit2~4 单控 1~3 号 / bit5 退出单控
 *   bit6 选下一个槽位 / bit7 快速松爪
 *   4 号（夹爪）不单列：默认模式下由右杆左右控制 */
#define RC_BTN_FINE_MODE                0x01U   ///< 精细/修正切换（即时生效）；调试模式：粗调/细调
#define RC_BTN_ESTOP                    0x02U   ///< 急停（软件备份，硬件急停独立）
#define RC_BTN_SINGLE_J1                0x04U   ///< 单控 1 号（底座）
#define RC_BTN_SINGLE_J2                0x08U   ///< 单控 2 号（下臂）
#define RC_BTN_SINGLE_J3                0x10U   ///< 单控 3 号（上臂）
#define RC_BTN_SINGLE_EXIT              0x20U   ///< 退出单控，回到默认（高度 + 夹爪）
#define RC_BTN_SLOT_NEXT                0x40U   ///< 选下一个槽位（只切换，不动作）
#define RC_BTN_GRIP_OPEN                0x80U   ///< 快速松爪（夹具开到全开位）

/* ===================== 自动流程（owner：电控B） ===================== */
#define APP_AUTO_LAP_ENABLE             1       ///< 自动阶段是否绕圈：1=绕 / 0=不绕

/* ===================== 四、模式与档位取值（owner：电控B，与协议 V1.3 字段一致） ===================== */
#define APP_MODE_INIT_V                 0U      ///< 初始 / 待命
#define APP_MODE_COMP_AUTO_V            1U      ///< 比赛-自动
#define APP_MODE_COMP_MANUAL_V          2U      ///< 比赛-手动
#define APP_MODE_ARM_DEBUG_V            3U      ///< 机械臂调试
#define APP_MODE_CHASSIS_DEBUG_V        4U      ///< 底盘调试

#define TERRAIN_ROAD_V                  0U      ///< 平路
#define TERRAIN_BUMP_V                  1U      ///< 颠簸

/* ---- 数量：仅用于数组长度与边界检查，不对应任何取值 ---- */
#define APP_MODE_NUM                    5U      ///< 模式数量
#define TERRAIN_NUM                     2U      ///< 地形档数量（平路/颠簸；隧道=平地，不再单列）

/* ===================== 五、舵机（owner：电控B，数值待机械B 标定） ===================== */
#define SERVO_ID_BASE                   1U      ///< 底座旋转（单轴，机械B 串联顺序 1）
#define SERVO_ID_ARM1                   2U      ///< 下臂（双轴，底座与下臂连接）
#define SERVO_ID_ARM2                   3U      ///< 上臂（单轴，下臂与上臂连接）
#define SERVO_ID_GRIP                   4U      ///< 夹具（双轴，上臂与夹具连接）
#define SERVO_ACTION_TIMEOUT_PCT        140U    ///< 动作超时 = 规划时间 × 140%

/* ===================== 六、动作规划时间（owner：电控B，ms；数值待机械B 实测） ===================== */
#define ACT_TIME_READY_MS               900U    ///< A 伸臂准备（回收纳位 600 + 伸出 300）
#define ACT_TIME_PICK_MS                1200U   ///< B 夹紧+抬起
#define ACT_TIME_PLACE_MS               900U    ///< C 下降+松开+后撤（含退出接触）
#define ACT_TIME_HOME_MS                600U    ///< D 收回

/* ===================== 七、互锁限速（owner：电控B 起草，电控A 确认；百分比） ===================== */
/* ---- 舵机上电行为（掉电保存在舵机里，每次开机由 App_Arm_Init 写入） ----
 * 1 = 上电锁定到初始值（PCSR）：机械臂自动回到 1500，主控记账与实际一致，
 *     便于标定；但机构不在 1500 时会硬顶堵转。
 * 0 = 上电释力（PCSM）：上电后机械臂是松的，收到指令才动；但记账可能与实际不符。
 */
#define ARM_BOOT_TORQUE_ENABLE          1

/* 上电回中位：APP 启动时主动让四个关节慢慢转到 1500（仅 ARM_BOOT_TORQUE_ENABLE=1 时执行）
 * 目的：让主控记账的 1500 与舵机实际位置一致，便于标定。
 * 单位 ms，越大越慢越安全。 */
#define ARM_BOOT_MOVE_MS                2500U

/* 上电初始化时每条舵机指令之间的间隔（ms）。众灵总线建议 ≥100，这里取 60 折中启动速度。 */
#define ARM_BOOT_GAP_MS                 100U

/* 主控比舵机启动快得多：上电后先等舵机自检完成，再发舵机指令。
 * 舵机上电自检约 200~500 ms，等太短会丢指令（表现为"上电/复位不初始化"）。 */
#define ARM_BOOT_SETTLE_MS              600U

#define ARM_SLOT_AMOUNT                 2U      ///< 槽位数量（TODO：机械确定后改这里）；slot 取值 0 ~ ARM_SLOT_AMOUNT-1

#define CHASSIS_LIMIT_STOW_PCT          100U    ///< 收纳位行驶
#define CHASSIS_LIMIT_SAFE_PCT          70U     ///< 垂直安全位行驶（重心高，防侧倾）
#define CHASSIS_LIMIT_EXTENDED_PCT      80U     ///< 伸臂态行驶（已知姿态，实测安全）
#define CHASSIS_LIMIT_UNKNOWN_PCT       50U     ///< 姿态不明（上电中位 / 停在半路）
#define CHASSIS_LIMIT_ACTION_PCT        0U      ///< 动作进行中：禁止行驶（当前由 drive_ok 关断）

/* ===================== 八、调度与任务（owner：电控B） ===================== */
#define APP_ROBOT_PERIOD_MS             10U     ///< 状态机/仲裁主环周期
#define APP_ROBOT_TASK_STACK_WORDS      256U    ///< 主任务栈（word）
#define APP_ROBOT_TASK_PRIORITY         3U      ///< 主任务优先级

// 底盘控制任务周期，初始采用10ms，需上板验证。
#define CHASSIS_CONTROL_PERIOD_MS   10U

// 底盘控制参数，由电控A维护。
// 0表示尚未确认，不是可直接运行的调试参数。
#define CHASSIS_WHEEL_RADIUS_M       0.026f  // 实测直径52mm，半径26mm，单位m。
#define CHASSIS_HALF_LENGTH_M        0.0800f // 新底盘前后轮中心距160mm的一半，单位m。
#define CHASSIS_HALF_WIDTH_M         0.1122f // 新底盘左右轮中心距224.4mm的一半，单位m。

// 2026-11-30 本地遥控试车初值：以下7项未实测，不作为正式标定提交。
// 试车后决定保留或恢复；原值均为0.0f，恢复时只改这7项。
#define CHASSIS_MANUAL_LINEAR_ACCEL 0.40f
#define CHASSIS_MANUAL_LINEAR_DECEL 0.60f
#define CHASSIS_MANUAL_ANGULAR_ACCEL 4.10f
#define CHASSIS_MANUAL_ANGULAR_DECEL 4.50f
#define CHASSIS_LINEAR_ACCEL 0.26f  // 平移加速度0.26m/s²：纯平移时对应轮速每秒增加10rad/s。
#define CHASSIS_LINEAR_DECEL 0.40f  // 平移减速度限制，单位m/s²。
#define CHASSIS_ANGULAR_ACCEL 2.74f  // 车身角加速度；纯旋转时约对应轮速每秒增加20rad/s，待实测。
#define CHASSIS_ANGULAR_DECEL 3.00f  // 旋转角减速度限制，单位rad/s²。

// 手动速度上限，由电控A标定，电控B读取并换算摇杆目标。
// 当前非零值仅供低速遥控试车，尚未实测；0表示禁用。
#define CHASSIS_MAX_LINEAR_MPS 0.94f  // 前后、横移单轴满幅速度，单位m/s。
#define CHASSIS_MAX_ANGULAR_RPS 2.16f  // 旋转满幅角速度，单位rad/s，不是圈/s。

#define CHASSIS_MAX_WHEEL_SPEED_RAD_S 100.0f // 四轮目标角速度上限，单位rad/s；不代表电机实测可达速度。
#define CHASSIS_COUNTS_PER_REV       1040U // 输出轮一圈实测计数，已包含倍频及减速机构，不再乘减速比。

// 2026-11-27单轮实测：四轮共用增益，积分各自保存；整车负载下仍需验证。
#define CHASSIS_SPEED_KP             40.0f
#define CHASSIS_SPEED_KI             50.0f // 积分增量为Ki×误差×实际秒数。
#define CHASSIS_SPEED_INTEGRAL_MAX   600.0f // 沿用测试配置，尚非最终落地标定值。

// 补偿前的车身方向PI范围；初始化时还要折算各轮的实际硬件上限。
#define CHASSIS_SPEED_OUTPUT_MIN     (-600.0f)
#define CHASSIS_SPEED_OUTPUT_MAX     600.0f

// 当前接线：M1左前、M2右前、M3左后、M4右后；正轮速均表示推动车身前进。
// 反馈符号只在测速后乘一次；输出符号只在写BSP前乘一次。
#define CHASSIS_ENCODER_SIGN_FL      (-1)
#define CHASSIS_ENCODER_SIGN_FR      1
#define CHASSIS_ENCODER_SIGN_RL      (-1)
#define CHASSIS_ENCODER_SIGN_RR      1
#define CHASSIS_OUTPUT_SIGN_FL       (-1)
#define CHASSIS_OUTPUT_SIGN_FR       1
#define CHASSIS_OUTPUT_SIGN_RL       (-1)
#define CHASSIS_OUTPUT_SIGN_RR       1

// 硬件正向试验补偿；只在应用层输出转换中执行，BSP仅负责PWM互补换算。
#define CHASSIS_POSITIVE_DUTY_SCALE  2.0f
#define CHASSIS_HARDWARE_DUTY_MIN    (-600.0f)
#define CHASSIS_HARDWARE_DUTY_MAX    1000.0f

// 本地遥控循迹试车：1将模式1用于单独循迹；0恢复原比赛自动流程。未实测，不提交上传。
#define CHASSIS_REMOTE_LINE_TEST 1U
// 汇合试车：探头中心沿所选支路越过分叉中心100mm起步，车头沿线摆正；不自动选路。
#define CHASSIS_MERGE_TRIAL_ENABLE 1U
#define CHASSIS_LAP_TRIAL_ENABLE 1U
#ifndef CHASSIS_LAP_OBSERVE_ONLY
#define CHASSIS_LAP_OBSERVE_ONLY 0U // 对照固件设1：圆环只观察，不接管普通循迹。
#endif
#ifndef CHASSIS_TRIAL_BLUE_SIDE
#define CHASSIS_TRIAL_BLUE_SIDE 0U // 红方0；蓝方1，镜像路线方向。
#endif
// 原规则图2500mm标尺估算：中心线直径约350mm、周长约1.10m；均需实车校准。
#define CHASSIS_LAP_APPROACH_MIN_M 0.00f // 入口识别范围下沿，从汇合完成位置开始就允许识别
#define CHASSIS_LAP_APPROACH_MAX_M 0.60f // 入口识别范围上沿，扩大窗口避免漏检
// 车中心轨迹初值：2*pi*sqrt((0.35/2)^2-0.1123^2)约0.84m，编码器测的是车中心。
#define CHASSIS_LAP_BODY_LAP_M 0.85f
#define CHASSIS_LAP_FULL_MIN_RATIO 0.95f // 入圈后约808mm才开放出口选组。
#define CHASSIS_LAP_FULL_MAX_RATIO 1.35f
#define CHASSIS_LAP_TRIAL_SPEED_MPS 0.10f
#define CHASSIS_LAP_FOLLOW_SPEED_SCALE 1.20f // 仅绕圈有线时提高前进速度。
#define CHASSIS_LAP_EXIT_BLACK_MAX_S 1.0f // 出口全黑最多低速通过约100mm。
#define CHASSIS_LAP_TRIAL_TOTAL_S 30.0f
#define CHASSIS_LAP_ENTER_MAX_S 3.0f
#define CHASSIS_LAP_EXIT_CLEAR_M 0.020f // 出口初见到交回普通循迹的车体前进量，初值一条线宽。
#define CHASSIS_LAP_EXIT_MAX_S 3.0f // 连续缺失出口侧与中线的时限。
#define CHASSIS_CURVE_RECOVER_MAX_S 2.5f
#define CHASSIS_MERGE_GROUP_JUMP_MM 20.0f // 线组连续性容差，毫米。
#define CHASSIS_MERGE_GROUP_MEMORY_S 0.08f // 模糊时最多保留80ms历史。
// 红方出口侧偏好，只在等距候选时使用，不是固定转向。
#define CHASSIS_MERGE_ROUTE1_DIRECTION (-1)
#define CHASSIS_MERGE_ROUTE3_DIRECTION 1
// 起点选路。车心到探头的距离需要实测。
#define ROUTE_CLEAR_START_M 0.060f
#define ROUTE_FIND_MAX_M 0.40f
#define ROUTE_SENSOR_LEAD_M 0.045f
#define ROUTE_TURN_MIN_RAD 1.10f
#define ROUTE_TURN_MAX_RAD 2.18f
#define ROUTE_TURN_RPS 1.20f
#define ROUTE_START_SPEED_MPS 0.055f // 检测分叉前慢速循迹。
#define ROUTE_FIND_TIMEOUT_S 8.0f // 出框找线超时
#define ROUTE_MARKER_TIMEOUT_S 12.0f // 等待全黑分叉超时
#define ROUTE_ADVANCE_TIMEOUT_S 3.5f // 路口前移超时
#define ROUTE_STRAIGHT_ADVANCE_M 0.025f // 直行路线前移距离
#define ROUTE_TURN_TIMEOUT_S 3.2f // 分叉转向超时
#define ROUTE_ALIGN_RPS 0.65f // 转过最小角度后的找线角速度
#define ROUTE_ALIGN_TIMEOUT_S 1.2f // 接线超时
#define ROUTE_ALIGN_MIN_S 0.15f // 接线最短时间
#define CHASSIS_MERGE_TRIAL_SPEED_MPS 0.075f
#define CHASSIS_CURVE_MERGE_SPEED_MPS 0.075f // 仅曲线汇合阶段提速；等待与接线共用。
// 从实际全黑分叉起算的沿线距离初值，需用实测记录修正。
#define CHASSIS_MERGE_ROUTE1_M 1.88f
#define CHASSIS_MERGE_ROUTE2_M 1.90f
#define CHASSIS_MERGE_ROUTE3_M 1.60f
#define CHASSIS_MERGE_PREPARE_AHEAD_M 0.25f
#define CHASSIS_MERGE_EARLY_M 0.12f // 轮胎紧固后，曲线/钝角汇合观察累计提前120mm；直角不变。
#define CHASSIS_CURVE_MERGE_DELAY_M 0.09f // 曲线比原观察入口晚90mm。
#define CHASSIS_MERGE_WINDOW_AFTER_M 0.15f
#define CHASSIS_MERGE_PASS_TIMEOUT_S 3.0f
#define CHASSIS_MERGE_PASS_MAX_M 0.20f
#define CHASSIS_MERGE_PASS_MIN_M 0.01f
#define CHASSIS_MERGE_PASS_TURN_RPS 0.50f
#define CHASSIS_MERGE_EXIT_COUNT 5U
#define CHASSIS_MERGE_CANDIDATE_STEP_MM 30.0f // 允许外侧43mm到内侧15mm的相邻过渡。
#define CHASSIS_MERGE_RECOVER_GRACE_S 0.08f // 短时衔接，不刷新可靠历史。
#define CHASSIS_MERGE_RECOVER_MPS 0.03f
#define CHASSIS_MERGE_RECOVER_TURN_RPS 0.50f
#define CHASSIS_MERGE_RECOVER_MAX_S 1.0f // 本次汇合累计恢复时间，包含在3秒总预算中。
// 模式1统一使用同一套循迹算法，不按直角、钝角或锐角切换；三条路线共用此补偿。
#define CHASSIS_REMOTE_LINE_LATERAL_DECEL 2.0f // 循迹时横移目标归零的减速度，单位m/s²。
#define CHASSIS_REMOTE_LINE_PERIOD_S 0.010f // 循迹10ms一次，和轮速PI同步。
#define CHASSIS_REMOTE_LINE_FORWARD_MPS 0.21f // 连续居中确认后的前进速度，单位m/s；偏差大时仍降速。
#define CHASSIS_REMOTE_LINE_SLOW_MPS 0.10f // 偏差较大或尚未确认居中时的前进速度，单位m/s。
#define CHASSIS_REMOTE_LINE_EDGE_MPS 0.0975f // 外侧参与旋转纠偏时前进速度，原0.05乘1.95。
#define CHASSIS_REMOTE_LINE_KP 0.20f // 每毫米偏差对应的转向角速度，单位rad/s/mm。
#define CHASSIS_REMOTE_LINE_KD 0.0f // 毫米偏差的微分增益，本轮关闭。
#define CHASSIS_REMOTE_LINE_OFFSET_FILTER_TAU_S 0.0f // 偏差低通时间常数，0表示关闭，避免额外转向延迟。
#define CHASSIS_REMOTE_LINE_MEMORY_S 0.30f // 全白开始时，最近有效偏差的最大允许年龄。
#define CHASSIS_REMOTE_LINE_MEMORY_MIN_MM 8.0f // 最近偏差达到此值才允许沿历史转向恢复。
#define CHASSIS_REMOTE_LINE_WHITE_GRACE_S 0.26f // 速度提高1.95倍，记忆时间约除以1.95，限制旧动作行程。
#define CHASSIS_REMOTE_LINE_WHITE_GRACE_MPS 0.0585f // 旋转记忆期前进速度，原0.03乘1.95，单位m/s。
#define CHASSIS_REMOTE_LINE_D_FILTER_TAU_S 0.02f // 微分滤波时间常数，秒。
#define CHASSIS_REMOTE_LINE_D_MAX_CONTRIBUTION 0.3f // 启用D时限制数字跳变造成的冲击，rad/s。
#define CHASSIS_REMOTE_LINE_MAX_TURN_RPS 2.925f
#define CHASSIS_REMOTE_LINE_TURN_THRESHOLD_RPS 1.95f // 降速判据与转向需求同步乘1.95。
#define CHASSIS_REMOTE_LINE_STABLE_COUNT 15U // 连续居中15个采样周期后允许高速，10ms采样约150ms。
#define CHASSIS_REMOTE_LINE_CENTER_CONFIDENCE_HOLD_S 0.03f // 01010/10101仅在明确居中后的30ms内沿用置信度。
#define CHASSIS_REMOTE_LINE_SPLIT_HOLD_S 0.08f // 侧偏连续多点或10001建立方向保护，最多80ms；中间线或反侧单点连续3拍解除。
#define CHASSIS_REMOTE_LINE_SEARCH_RPS 1.17f // 普通循迹旋转找线速度，rad/s。
#define CHASSIS_REMOTE_LINE_SEARCH_TIMEOUT_S 4.0f // 连续全白最多找线4秒，包含开头的记忆过渡。
#define CHASSIS_REMOTE_LINE_UNCLEAR_TIMEOUT_S 1.0f // 模糊图案零目标等待上限。
#define CHASSIS_REMOTE_LINE_RECOVERY_TIMEOUT_S 5.0f // 全白和模糊图案交替时最多恢复5秒，检测到有效线路后清零。
#define CHASSIS_REMOTE_LINE_ANGULAR_ACCEL 39.0f // 旋转加速度原20乘1.95，单位rad/s²。
#define CHASSIS_REMOTE_LINE_ANGULAR_DECEL 58.5f // 旋转减速度原30乘1.95，单位rad/s²。
// 本地五路试车不再使用固定左/右动作，按实际偏差方向找线。
// 以下为循迹初始试调值，不代表场地标定完成。
#define CHASSIS_LINE_FORWARD_MPS   0.12f  // 循迹前进速度，单位m/s。
// 特征观察速度，单位m/s；0表示未标定，实测后应低于正常循迹速度。
#define CHASSIS_LINE_OBSERVE_MPS   0.08f

// 最长观察时间，秒；0表示尚未配置，进入观察即报告失败。
#define CHASSIS_LINE_OBSERVE_TIMEOUT_S  3.0f

// 正常循迹允许连续模糊图案的最长时间，秒；0表示尚未配置。
#define CHASSIS_LINE_UNCLEAR_TIMEOUT_S  0.5f
#define CHASSIS_LINE_KP            0.03f  // 转向比例系数，单位(rad/s)/mm。
#define CHASSIS_LINE_MAX_TURN_RPS  0.60f  // 转向角速度绝对值上限，单位rad/s。

// 外侧连续检测到黑色的确认次数，初始值等待实车验证。
#define CHASSIS_LINE_CONFIRM_COUNT  3U

// 大转弯角速度的大小，单位rad/s；0表示尚未标定。
#define CHASSIS_LINE_TURN_RPS        0.60f

// 一次转弯允许的最长时间，单位秒；0表示尚未配置。
#define CHASSIS_LINE_TURN_TIMEOUT_S  5.0f

// 普通丢线恢复参数：0表示尚未标定，不能用于实车找线。
#define CHASSIS_LINE_RECOVER_RPS        0.35f  // 原地找线角速度，rad/s。
#define CHASSIS_LINE_RECOVER_TIMEOUT_S  2.0f  // 最长找线时间，秒。

// 自动流程：遥控进入自动后，等待视觉数字再选路。
#define CHASSIS_AUTO_MOTION_READY       1U  // 自动模式由遥控启动，等待视觉选路。
#define CHASSIS_SECOND_CORNER_RAD 1.308997f // 编码器累计转向约75度后开始确认出弯。
#define CHASSIS_SECOND_STABLE_M 0.030f // 连续居中循迹30mm后允许跨越断线。
#define CHASSIS_SECOND_GAP_MAX_TRAVEL_M 0.200f // 从实际全白起点计，跨线最多200mm。
#define CHASSIS_LIGHT_APPROACH_MPS 0.05f // 圆环出口后低速循迹接近信号灯。
#define CHASSIS_GAP_SPEED_MPS          0.15f // 断线跨越速度，第二段隧道内断线使用
#define CHASSIS_GAP_TIMEOUT_S          3.0f  // 断线跨越及重新见线确认的最长时间

// 到达终点（stage==DONE）后退一点：负 vx = 后退。0 = 不后退。
#define CHASSIS_DONE_BACK_SPEED_MPS    (-0.15f) // 终点位移速度，m/s（实测这个符号才是往后退）
#define CHASSIS_DONE_BACK_TICKS        159U    // 后退持续拍数（10ms/拍）：159 拍 = 1.59 秒
// 本地遥控试车补充，未实测；切模式停车后必须能完成停稳确认。原值均为0.0f。
#define CHASSIS_STOP_WHEEL_RPS         0.20f
#define CHASSIS_STOP_CONFIRM_S         0.10f // 有效四轮反馈连续停稳时间。

#endif /* APP_CONFIG_H */
