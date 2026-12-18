#ifndef TRACK_FSM_H
#define TRACK_FSM_H

/*
 * ============================================================================
 * 文件名称：Track_Fsm.h
 * ============================================================================
 * 模块功能：轻量化巡线状态机（赛段切换 + 曲率直通 + 陀螺角速度环直出差速 PWM）。
 *
 *   控制架构（解耦双环，零冗余）：
 *     1. 纵向（Task_Fsm）：单路平均速度环 PI（0.5*(speed_L + speed_R)）-> pwm_base；
 *     2. 横向（本模块）：纯跟踪曲率硬限幅直通 -> 期望角速度 ω_ref = v·κ
 *        -> 陀螺 Z 轴角速度环（运动学前馈 + 比例 + 轻积分 + 测量微分阻尼）
 *        -> 直接输出差速 turn_pwm（左减右加），绕过编码器速度环滞后；
 *     3. 已彻底删除：三档曲率滤波（80/40/20 ms + 变化率限幅）、主动弯道/元素减速、
 *        旧轮速域偏航率外环。
 * ============================================================================
 */

#include <stdint.h>

#include "Pid.h"
#include "Proto_Vision.h"

/* ---------------------------------------------------------------------------
 * 赛场几何（实车标定，单位：米）
 * ------------------------------------------------------------------------- */
#define TRACK_RADIUS_M                  0.0325f  /* 驱动轮半径，米 */
#define TRACK_WIDTH_M                   0.173f   /* 左右轮中心距（轮距），米 */
#define TRACK_LAP_M                     55.061f  /* 单圈赛道长度，米 */
#define TRACK_GAP_ENTRY_M               0.0f     /* 断路入口里程；0=完全由视觉判定 */
#define TRACK_GAP_LENGTH_M              1.60f    /* 物理断路总长，米（V1.1/H21 右下角直道 160 cm） */
#define TRACK_GAP_REJOIN_EDGE_MIN_M     0.75f    /* 端面入态(以物理断口起点计s)：前半段硬锁陀螺0.75m，后半段留~0.85m提前扫角点矫正车身过双锥桶 */
#define TRACK_GAP_REJOIN_BLIND_MIN_M    0.55f    /* 纯蓝入态(已进蓝区~0.25m起计s)：前半段硬锁陀螺0.55m，后半段留~0.80m提前扫角点矫正车身过双锥桶 */
#define TRACK_GAP_EXIT_CONFIRM_FRAMES   2U       /* 断路后半段过保护里程后退出陀螺交回视觉所需连续实测帧数 */
#define TRACK_GAP_CONFIRM_FRAMES        3U       /* 断路连续确认帧数，防单帧/转弯丢线误触发 */
#define TRACK_GAP_CONFIRM_TIMEOUT_MS    250U     /* 断路确认窗口超时，毫秒 */
#define TRACK_GAP_MIN_STRAIGHT_M        0.18f    /* 视觉断路入口前必须先稳走直道长度，米（适配出90°弯后短直道接断路） */
#define TRACK_GAP_STRAIGHT_CURVE_MAX    0.85f    /* 判定为直道的最大实测曲率，1/m（弯道不累加直道里程） */
#define TRACK_GAP_MAX_ENTRY_CURVE       0.90f    /* 触发断路时允许的最大当前曲率，1/m */
#define TRACK_GAP_MAX_ENTRY_GYRO        0.85f    /* 触发断路时允许的最大陀螺角速度，rad/s */
#define TRACK_GAP_ROAD_HEADING_MAX      0.85f    /* 直道帧可建立道路轴向的最大车-路夹角（斜入断路也能量到轴向），rad（约49°） */
#define TRACK_GAP_EDGE_AXIS_MAX_RAD     1.15f    /* 单帧高置信端面轴向可接受的最大车头偏角，rad（约66°）；斜入时不再丢弃真实轴向 */
#define TRACK_GAP_HEADING_KP            4.8f     /* GAP 段/入口无路时的直接航向误差角速度增益，1/s */
#define TRACK_GAP_AXIS_STIFFEN          3.0f     /* gap_line_drive 在几何路径项之外叠加的航向刚度，rad/s/rad */
#define TRACK_GAP_OMEGA_MAX             4.0f     /* GAP 回正角速度上限，rad/s（高于原 2.8 保证带偏角进断路也能回正） */
#define TRACK_GAP_EARLY_REJOIN_ERR_RAD  0.12f    /* 出断前引导航向误差超过该值时提前允许角点实测曲率参与 */
#define TRACK_GAP_EARLY_REJOIN_MIN_M    0.20f    /* 大偏角时提前接回视觉的最小断路内里程，m */
#define TRACK_GAP_AXIS_HOLD_MS          600U     /* 入断路口后道路轴向保持时间，毫秒 */
#define TRACK_GAP_EDGE_AXIS_AGE_MS      350U     /* 单帧断路端面轴向可用于摆正进断路的最大年龄，毫秒 */
#define TRACK_GAP_ALIGN_ENTER_RAD       0.10f    /* 认为已摆正的最大航向误差，rad（约 5.7°） */
#define TRACK_GAP_ALIGN_SPEED_MPS       0.70f    /* 未摆正且未设专用 gap_rpm 时的断路目标速度上限，m/s */
#define TRACK_GAP_SPEED_MPS             0.0f     /* 断路限速上限，m/s；0=不减速，按当前圈巡航转速直行 */
#define TRACK_GAP_DEFAULT_RPM           0U       /* 断路目标转速，rpm；0=随当前圈巡航转速，20..900=按设定转速过断路（屏幕可调，Flash v7 保存） */
#define TRACK_GAP_FIRST_STEP_RPM        200U     /* 菜单从 0(随圈速) 按 UP 首步起调转速，rpm */
/* 断路出口后恢复目标车速的加速上限（仅 GAP→TRACK 后的短保持段生效，不影响其它赛段/黄障绕行/减速）：
 * 参数 gap_out_accel（菜单“出断加速”）范围 0.20..2.00 m/s²，步进 0.10，默认 0.60；Flash v15 保存。
 * 保持到出断后 1.00 m 或 2 s 先到者，期间只把加速斜率限制为 min(普通加速, 该参数)；进入 BYPASS/RED/GAP 立即清除。 */
#define TRACK_GAP_OUT_ACCEL_DEFAULT_X100 60U     /* 默认出断加速上限 ×100，0.60 m/s² */
#define TRACK_GAP_OUT_ACCEL_MIN_X100     20U     /* 下限 0.20 m/s² */
#define TRACK_GAP_OUT_ACCEL_MAX_X100     200U    /* 上限 2.00 m/s² */
#define TRACK_GAP_OUT_ACCEL_STEP_X100    10U     /* 单按步进 0.10 m/s² */
#define TRACK_GAP_OUT_ACCEL_REPEAT_X100  50U     /* 长按连发步进 0.50 m/s² */
#define TRACK_GAP_OUT_HOLD_M             1.00f   /* 出断后加速限制保持里程，m */
#define TRACK_GAP_OUT_HOLD_MS            2000U   /* 出断后加速限制最长时间，ms */
/* 环岛出环后恢复目标车速的加速上限（仅离开环岛/ring_active 清除后的短保持段生效，
 * 不影响环岛内、黄障绕行、红障或普通巡线；进入其它赛段立即清除）。
 * 参数 ring_out_accel（菜单“出环加速”）范围 0.20..2.00 m/s²，步进 0.10，默认 0.60；Flash v16 保存。 */
#define TRACK_RING_OUT_ACCEL_DEFAULT_X100 60U    /* 默认出环加速上限 ×100，0.60 m/s² */
#define TRACK_RING_OUT_ACCEL_MIN_X100     20U    /* 下限 0.20 m/s² */
#define TRACK_RING_OUT_ACCEL_MAX_X100     200U   /* 上限 2.00 m/s² */
#define TRACK_RING_OUT_ACCEL_STEP_X100    10U    /* 单按步进 0.10 m/s² */
#define TRACK_RING_OUT_ACCEL_REPEAT_X100  50U    /* 长按连发步进 0.50 m/s² */
#define TRACK_RING_OUT_HOLD_M             1.00f  /* 出环后加速限制保持里程，m */
#define TRACK_RING_OUT_HOLD_MS            2000U  /* 出环后加速限制最长时间，ms */
#define TRACK_RING_DEFAULT_RPM          450U     /* 第一圈环岛 RUNNING->OUT 默认目标转速，rpm */
#define TRACK_RING_LAP2_DEFAULT_RPM     420U     /* 第二圈环岛 RUNNING->OUT 默认目标转速，rpm */
#define TRACK_RING_HOLD_MS              220U     /* 环岛标志短时丢帧保持时间，毫秒 */
#define TRACK_OBS_FRESH_MAX_MS          260U     /* 视觉包采集/接收时效硬门槛（与预测续行预算解耦），毫秒 */
#define TRACK_RING_FS_EST_MAX_MS        1450U    /* 环岛连续非实测估计总时长上限（防与盲区时间倒挂），毫秒 */
#define TRACK_RING_FS_EST_MAX_M         1.00f    /* 环岛连续估计里程上限，米 */
#define TRACK_RING_FS_BLIND_MAX_MS      1250U    /* 环岛盲区陀螺前瞻续行时间上限（覆盖 0.65~0.80 m 盲弧），毫秒 */
#define TRACK_RING_FS_BLIND_MAX_M       0.80f    /* 环岛盲区陀螺前瞻续行里程上限，米 */
#define TRACK_RING_FS_BRAKE_LEAD_MS     140U     /* 预算耗尽前提前降速留出制动余量，毫秒 */
#define TRACK_RING_FS_RECOVERY_FRAMES   2U       /* 环岛保护解除所需连续实测新帧数（加速双边回正恢复） */
#define TRACK_RING_FS_DECEL_MPS2        5.0f     /* 环岛失效保护主动制动减速度，m/s² */
#define TRACK_RING_FS_SETTLE_MS         350U     /* 环岛失效刹停后静止确认窗，毫秒（超时且链路新鲜时启动受控回正自救） */
#define TRACK_RING_FS_CREEP_V_MPS       0.24f    /* 视觉引导回正脱困低速爬行线速度（远大于 0.12 保饱满陀螺力矩），m/s */
#define TRACK_RING_FS_CREEP_OMEGA_MAX   3.2f     /* 视觉引导回正脱困转向角速度上限，rad/s */
#define TRACK_RING_FS_CREEP_MAX_M       0.65f    /* 视觉引导回正脱困最大爬行距离上限，米 */
#define TRACK_RING_FS_CREEP_MAX_MS      2800U    /* 视觉引导回正脱困最长时间上限，毫秒 */
#define TRACK_RING_FS_HINT_MAX_AGE_MS   260U     /* 视觉回正引导曲率有效期，毫秒 */
#define TRACK_RING_FS_SWEEP_OMEGA       2.10f    /* 零前速原地陀螺找线角速度（足够克服底盘静摩擦），rad/s */
#define TRACK_RING_FS_SWEEP_FIRST_RAD   0.78f    /* 原地找线首段（沿末次环岛同向修正欠转）扫摆上限（约 45°），rad */
#define TRACK_RING_FS_SWEEP_SECOND_RAD  0.96f    /* 原地找线二段（反向修正过转）扫摆上限（约 55°），rad */
#define TRACK_RING_FS_SWEEP_MAX_MS      2800U    /* 原地找线最长保护时间（超限暂停待命，见线或引导立即唤醒），毫秒 */
#define TRACK_ENTRY_FAST_MPS            1.25f
#define TRACK_ENTRY_RECOVER_MPS         1.55f    /* 高速入环响应偏慢时的保护托底线速（约 455 rpm，消除旧 0.90 m/s 急刹顿挫） */
#define TRACK_ENTRY_RESPONSE_M          0.10f    /* 入环首段死区无响应监测起点，米 */
#define TRACK_ENTRY_MAX_M               0.40f
#define TRACK_ENTRY_MIN_YAW_RAD         0.10472f  /* 约 6°，只确认转向有响应 */
#define TRACK_ENTRY_MAX_YAW_RAD         0.34907f  /* 约 20°，故障判定所需转角上限（防尖峰曲率误判） */
#define TRACK_LOOKAHEAD_MIN_PX          1U       /* 屏幕可调预瞄点下限（去掉 50px 人为下限），鸟瞰像素 */
#define TRACK_LOOKAHEAD_MAX_PX          500U     /* 屏幕可调预瞄点上限（去掉 220px 限幅，覆盖整幅 480px 鸟瞰画布），鸟瞰像素 */
#define TRACK_RING_LOOKAHEAD_MAX_PX     500U     /* 环岛预瞄点上限（去掉 200px 限幅），鸟瞰像素 */
#define TRACK_LOOKAHEAD_STEP_FINE       5U       /* 单按 UP/DOWN 预瞄步进，px */
#define TRACK_LOOKAHEAD_STEP_COARSE     10U      /* 长按连发预瞄步进，px */
#define TRACK_LAP1_LOOKAHEAD_DEFAULT_PX 200U     /* 第一圈普通赛道默认预瞄点，px（≈0.47 m，实车值） */
#define TRACK_LAP2_LOOKAHEAD_DEFAULT_PX 120U     /* 第二圈普通赛道默认预瞄点，px（≈0.28 m，实车值） */
#define TRACK_LAP1_RING_LOOKAHEAD_PX    105U     /* 第一圈环岛默认预瞄点，px（仍小于易弦割的 135） */
#define TRACK_LAP2_RING_LOOKAHEAD_PX    100U     /* 第二圈环岛默认预瞄点，px */
#define TRACK_SUDOKU_LOOKAHEAD_PX       100U     /* 第二圈数独区默认预瞄点，px */
#define TRACK_FINISH_M                  (2.0f * TRACK_LAP_M) /* 终点里程：两圈 */
#define TRACK_START_LAP                 1U       /* 默认起步圈数：1=正常两圈；2=直接调试第二圈 */

/* ---------------------------------------------------------------------------
 * 黄/红路障识别、预减速、三段式惯导绕障与红障停 5 s 参数
 * 说明（对齐校赛规则：黄/红薄件半径 5 cm 摆路中，车外宽 20 cm）：
 *   - 绕障偏移默认 0.23 m = 路障半径 0.05 + 车半宽 0.10 + 安全余量 0.08，
 *     现为独立菜单参数“黄障偏移”（15..35 cm，步进 1 cm，Flash 持久化）；
 *   - 黄障/红障均不强依赖双边实测曲率（单边补线/遮挡边线时照常识别）；
 *   - 支持有距离标定（VISION_DISTANCE_VALID）与无距离纯元素两种视觉输入；
 *   - 黄障采用基于道路系 (s, l(s)) 的五次 C2 光滑 S 型偏移轨迹绕障：
 *       从触发点立即开始外切（五次多项式 0 -> -offset），平行清尾后五次多项式
 *       平滑回切到道路中线；轨迹每拍按陀螺航向 + 里程 + 视觉 bit5 道路曲率
 *       投影到真实道路中线法向上，配合 LQR 横向/航向闭环，弯道上也跟随道路
 *       曲率，不再因“屏蔽视觉锁死直行航向”冲出弯道；
 *   - 第二圈红障采用“多帧防抖 -> 接近预减速 -> 到点刹停 5 s -> 冷却重布防”。
 * ------------------------------------------------------------------------- */
#define TRACK_BYPASS_SIDE               (-1.0f)  /* 绕障方向：-1 写死右绕（远离左侧 16cm 紧邻环岛）、+1 左绕 */
/* 黄障右绕横向偏移：由菜单“黄障偏移”(与黄障轮速同页)在线可调并随 Flash v14 掉电保存。
 * 几何意义：偏移 = 黄障半径 0.05 m + 车半宽 0.10 m + 安全余量；
 * 默认 23 cm 对应约 8 cm 标称余量；范围 15..35 cm（15 cm 为刚好不碰的几何下限），步进 1 cm。 */
#define TRACK_YELLOW_OFFSET_DEFAULT_CM  23U      /* 默认右绕横向偏移，cm */
#define TRACK_YELLOW_HALF_CLEARANCE_CM  15U      /* 几何下限 = 5cm 黄障半径 + 10cm 车半宽，cm */
#define TRACK_YELLOW_OFFSET_MIN_CM      15U      /* 可调下限，cm（= 5cm 黄障 + 10cm 车半宽） */
#define TRACK_YELLOW_OFFSET_MAX_CM      35U      /* 可调上限，cm */
#define TRACK_YELLOW_OFFSET_STEP_CM     1U       /* 单按步进，cm */
#define TRACK_YELLOW_OFFSET_REPEAT_CM   5U       /* 长按连发步进，cm */
#define TRACK_BYPASS_OFFSET_M           ((float)TRACK_YELLOW_OFFSET_DEFAULT_CM * 0.01f) /* 兼容旧引用的默认值，米 */
#define TRACK_BYPASS_AFTER_M            0.68f    /* 越过路障中心后到回正目标的纵向总距离，米（留足回正距离再进后方急弯） */
#define TRACK_BYPASS_CLEAR_FRONT_M      0.08f    /* 障碍中心前 8 cm 到达最大外偏（提前让开整车） */
#define TRACK_BYPASS_CLEAR_M            0.15f    /* 平行段越过路障中心后的清尾距离，米 */
#define TRACK_BYPASS_SPEED_MPS          0.0f     /* 兼容保留宏（实际绕障/接近/出障缓冲均使用屏幕可调 yellow_rpm） */
#define TRACK_YELLOW_DEFAULT_RPM        160U     /* 黄障接近+绕障+回正缓冲默认目标转速，rpm（菜单“黄障轮速”可调，掉电保存） */
#define TRACK_YELLOW_DECEL_MPS2         5.0f     /* 识别到黄障后的主动刹车减速度下限，m/s²（保证切出前稳稳降到目标转速） */
#define TRACK_BYPASS_POST_HOLD_M        0.35f    /* 绕障回正后继续保持黄障转速的缓冲里程，米（防刚回正就猛加速冲出后方急弯） */
#define TRACK_BYPASS_POST_HOLD_MS       1000U    /* 绕障回正后保持黄障转速的最长时间，毫秒 */
#define TRACK_BYPASS_OUT_ANGLE_RAD      0.60f    /* 兼容保留宏（旧固定角度外切，轨迹已改为 C2 五次 S 曲线） */
#define TRACK_BYPASS_RET_ANGLE_RAD      0.60f    /* 兼容保留宏（旧固定角度回切，轨迹已改为 C2 五次 S 曲线） */
#define TRACK_BYPASS_ALIGN_OFFSET_M     0.055f   /* 兼容保留宏（旧回正阻尼区横向门限） */
#define TRACK_BYPASS_REJOIN_HEADING_RAD 0.085f   /* 允许交回视觉巡线的最大残余偏航角（<4.9°，确保车身彻底拉直进急弯），rad */
#define TRACK_BYPASS_MAX_ENTRY_CURVE    1.25f    /* 兼容保留宏（弯道黄障不再拒绝触发） */
#define TRACK_BYPASS_MAX_ENTRY_GYRO     1.00f    /* 兼容保留宏（弯道黄障不再拒绝触发） */
#define TRACK_BYPASS_TIMEOUT_MS         8000U    /* 绕障保护超时（超时平滑回巡线，绝不锁故障停车），毫秒 */
/* 控制端黄障绕障总开关：
 *   1 = F407 200Hz 主动降速至 yellow_rpm + 道路系 C2 S 曲线偏移轨迹 + LQR 闭环回正 + 急弯口缓冲；
 *   0 = 关闭 F407 绕障，退回图像端绕障。
 * 可用编译期 -DTRACK_YELLOW_BYPASS_ENABLE=0 覆盖。 */
#ifndef TRACK_YELLOW_BYPASS_ENABLE
#define TRACK_YELLOW_BYPASS_ENABLE      1U
#endif
#define TRACK_YELLOW_CONFIRM_FRAMES     2U       /* 黄障连续确认帧数（视觉端已 3 帧稳定，控制端 2 帧防漏检碾压） */
#define TRACK_YELLOW_APPROACH_DIST_M    1.50f    /* 黄障提前跟踪并启动预减速距离上限，米 */
#define TRACK_YELLOW_TRIGGER_DIST_M     1.05f    /* 黄障触发绕障距离上限，米（提前切出，留足 S 曲线外切段） */
#define TRACK_YELLOW_DEFAULT_DIST_M     0.55f    /* 无距离位时黄障默认触发距离，米 */
#define TRACK_YELLOW_APPROACH_SPEED_MPS 0.0f     /* 兼容保留宏（实际使用 profile.yellow_rpm） */
#define TRACK_RED_CONFIRM_FRAMES        3U       /* 红障多帧防抖确认数，防单帧误停 5 s */
#define TRACK_RED_APPROACH_DIST_M       0.95f    /* 第二圈红障预减速距离上限，米 */
#define TRACK_RED_STOP_DIST_M           0.28f    /* 第二圈红障刹停距离上限，米 */
#define TRACK_RED_APPROACH_SPEED_MPS    0.24f    /* 第二圈红障接近预减速目标线速度，m/s */
#define TRACK_RED_DWELL_MS              5000U    /* 红障静止停留时间，毫秒 */
#define TRACK_RED_TIMEOUT_MS            12000U   /* 红障停留超时上限（超时放行回巡线，不锁故障） */
#define TRACK_OBS_MIN_CONF              0.35f    /* 有距离位时黄/红路障最低置信度（反光黄盘稳触发） */
#define TRACK_OBS_NODIST_MIN_CONF       0.45f    /* 无距离位时黄/红路障最低置信度 */
#define TRACK_OBS_APPROACH_FRAMES       2U       /* 进入黄/红预减速所需连续帧数 */
#define TRACK_OBS_REARM_DIST_M          1.50f    /* 普通路障离开后重新布防最小里程，米 */
#define TRACK_RED_REARM_DIST_M          1.20f    /* 红障 5 s 起步后防二次误触最小里程，米 */

/* ---------------------------------------------------------------------------
 * 斑马线视觉信号确认与纯斑马线计圈/完赛（已彻底删除里程计圈、里程完赛与斑马线减速）
 * 说明：
 *   - 兼容 VISION_ELEMENT_ZEBRA (9) 与 VISION_ELEMENT_FINISH (7)；
 *   - 采用漏桶多帧防抖，压线干扰边线时不受 measured_road 限制；
 *   - 识别到斑马线全程绝不减速（TRACK_ZEBRA_SLOW_ENABLE = 0U）；
 *   - 第 1/2/3 次过斑马线完全按“车尾越过斑马线最前端”触发（无里程门槛与里程兜底）。
 * ------------------------------------------------------------------------- */
#define TRACK_ZEBRA_CONFIRM_FRAMES      2U       /* 斑马线确认帧数（漏桶计数） */
#define TRACK_ZEBRA_CONFIRM_TIMEOUT_MS  400U     /* 斑马线确认窗口超时，毫秒 */
#define TRACK_ZEBRA_MIN_CONF            0.40f    /* 斑马线最低置信度 */
#define TRACK_ZEBRA_TRIGGER_DIST_M      2.20f    /* 有距离位时的最大接受距离，米（视觉发远边，即斑马线最前端） */
#define TRACK_ZEBRA_DEFAULT_FAR_M       0.65f    /* 无距离位时的斑马线最前端默认距离兜底，米 */
#define TRACK_ZEBRA_REFINE_MIN_M        0.32f    /* 中距精修下限：近于该值说明斑马线已贴近下沿裁切，锁定首次测距不覆盖 */
#define TRACK_ZEBRA_REFINE_MAX_M        1.35f    /* 中距精修上限：处于标定最准区间时可平滑融合微调 */
#define TRACK_ZEBRA_SPEED_RATIO         0.50f    /* 保留兼容宏（斑马线全程不减速） */
#define TRACK_ZEBRA_MIN_SPEED_MPS       0.28f    /* 保留兼容宏 */
#define TRACK_ZEBRA_MAX_SPEED_MPS       0.45f    /* 保留兼容宏 */
#define TRACK_ZEBRA_DECEL_MPS2          5.0f     /* 红障接近减速斜率下限，m/s² */
#define TRACK_ZEBRA_HOLD_DIST_M         1.20f    /* 斑马线防断路误触发保护里程，米 */
#define TRACK_ZEBRA_HOLD_MS             3500U    /* 斑马线防断路误触发保护时间，毫秒 */
#define TRACK_ZEBRA_LAP_MIN_M           (0.65f * TRACK_LAP_M) /* 保留兼容宏，不再参与里程计圈 */
#define TRACK_ZEBRA_LATCH_LAP2          0U       /* 保留兼容宏 */
#define TRACK_ZEBRA_SLOW_ENABLE         0U       /* 固定 0：识别到斑马线绝不减速 */

/* ---------------------------------------------------------------------------
 * 纯斑马线计圈与完赛判定（已彻底删除里程计圈与里程完赛！）：
 *   1) 摄像头刚识别并确认斑马线时，立即记录车体参考点到“斑马线最前端（远边）”
 *      的距离（扣除视觉延迟回退到拍照时刻里程），并锁存目标过线里程：
 *        target_odom = zebra_far_edge_odom + TRACK_ZEBRA_REAR_M + TRACK_ZEBRA_CROSS_MARGIN_M
 *   2) 识别到斑马线期间全程不减速；
 *   3) 第 1 次车尾过斑马线最前端（起跑线）：保持第 1 圈速度与预瞄；
 *   4) 第 2 次车尾过斑马线最前端：恰好切入第 2 圈，立即进入 5 s 低速寻数独窗口
 *      （转速为屏幕可调的数独轮速 sudoku_rpm），5 s 内识别到数独即进入数独状态；
 *   5) 第 3 次车尾过斑马线最前端：该拍立即判定完赛（TRACK_SEGMENT_FINISHED）停车。
 * ------------------------------------------------------------------------- */
#define TRACK_ZEBRA_REAR_M              0.20f    /* 参考点到车尾最外沿，米（现场用卷尺标定） */
#define TRACK_ZEBRA_CROSS_MARGIN_M      0.05f    /* 车尾越过斑马线最前端余量，米 */
#define TRACK_ZEBRA_BAND_DEPTH_M        0.30f    /* 斑马线沿行驶方向带宽（视觉 bandDepthMm=300），用于远边推近边 */
#define TRACK_ZEBRA_FRONT_M             0.20f    /* 参考点到车头最前端，米（第二圈切换按车头到近边） */
#define TRACK_ZEBRA_CROSS_COOLDOWN_M    3.0f     /* 两次斑马线过线最小冷却里程，米（仅防同一条斑马线重复计数） */
#define TRACK_ZEBRA_LAP2_COUNT          2U       /* 第 2 次过斑马线最前端切入第 2 圈 */
#define TRACK_ZEBRA_FINISH_COUNT        3U       /* 第 3 次过斑马线最前端判定完赛停车 */
#define TRACK_LAP_EVENT_ENABLE          1U       /* 1=启用斑马线完全过线计圈与完赛 */
#define TRACK_START_LINE_OFFSET_M       0.0f     /* 保留兼容宏 */
#define TRACK_LAP2_FALLBACK_M           (TRACK_LAP_M + TRACK_START_LINE_OFFSET_M + 1.0f) /* 保留兼容宏，已停用里程兜底 */

/* ---------------------------------------------------------------------------
 * 第二圈数独状态机（乱序任意块入态 + 不先倒车低速顺扫 + 丢板走满 0.5 m 再倒退 +
 * 短停 0.6 s 抓帧 + 4 块必须唯一解算通过，无解则双端清空并低速倒回物理第 1 块重扫）：
 *   1) 第 2 次斑马线车尾越过远边计入第 2 圈后，以屏幕可调低速（sudoku_rpm）前行 5 s 寻板；
 *   2) 运行过程中只要识别到任意数独 Tag (0..7) 或任意子块（无论 4 块摆放顺序），立即进入
 *      数独低速前进状态（TRACK_SUDOKU_FWD），绝不因“没先看到 Tag 0/1”而乱倒车；
 *   3) 全程用编码器绝对坐标 board_near = distance + tag_dist 持续记录物理最靠前一块数独的
 *      真实位置（sudoku_first_board_odom，完全不依赖 Tag 0/1 编号）；
 *   4) 前进期间一旦前方识别不到数独且未收齐 4 块，继续低速前进并用编码器计距：
 *      - 若 0.50 m 内再次见到数独，清零计距继续前进；
 *      - 若连续无板前进超过 0.50 m 仍未满 4 块，才切入低速倒退（TRACK_SUDOKU_REVERSE，
 *        陀螺仪锁直 + 双边线温和纠偏），漏块进清晰区时短停 0.6 s 零模糊抓帧；
 *   5) 4 块收齐后保持低速等待唯一解校验（Sudoku_SolveDetailed）：
 *      - 唯一解算成功（TRACK_SUDOKU_SOLVE_OK）才切入 TRACK_SUDOKU_DONE 退出数独恢复二圈速度；
 *      - 算不出来（TRACK_SUDOKU_SOLVE_FAILED）则双端清空，低速倒回物理第 1 块正前方起扫点
 *        （TRACK_SUDOKU_REWIND），再从物理第 1 块正面重新顺扫，不设次数上限直至唯一解出！
 * ------------------------------------------------------------------------- */
#define TRACK_SUDOKU_ZONE_ENABLE        1U       /* 1=启用二圈低速寻数独与必识 4 块求解闭环 */
#define TRACK_SUDOKU_LAP_MIN            2U       /* 只在第二圈及以后生效 */
#define TRACK_SUDOKU_TRIGGER_DIST_M     2.50f    /* Tag 距离小于该值时立即进入数独状态，米 */
#define TRACK_SUDOKU_SPEED_RPM          100U     /* 第二圈过斑马线 5 s 低速与数独区默认转速，rpm（发车控制/数独菜单均可单独调） */
#define TRACK_SUDOKU_SPEED_MPS          TRACK_RPM_TO_MPS(TRACK_SUDOKU_SPEED_RPM) /* 精确对应 100 rpm (≈0.340 m/s) */
#define TRACK_SUDOKU_HOLD_DIST_M        1.00f    /* 兼容保留宏 */
#define TRACK_SUDOKU_HOLD_MS            6000U    /* 兼容保留宏 */
#define TRACK_SUDOKU_DECEL_MPS2         4.0f     /* 数独区刹车减速度下限，m/s² */
#define TRACK_SUDOKU_SEARCH_MS          5000U    /* 过第 2 条斑马线车尾入二圈后的低速寻数独窗口，毫秒 */
#define TRACK_SUDOKU_CREEP_SPEED_RPM    65U      /* 数独复扫慢速前进上限，rpm */
/* 第一次进入数独区域时的初始后退距离（菜单「数独初退距离」可调，0=不后退；0..100 cm，步进 5 cm）。
 * 后退速度与后述漏块/无解倒车一样采用菜单数独限速 sudoku_rpm。 */
#define TRACK_SUDOKU_ENTRY_BACK_MIN_CM     0U
#define TRACK_SUDOKU_ENTRY_BACK_MAX_CM     100U
#define TRACK_SUDOKU_ENTRY_BACK_STEP_CM    5U
#define TRACK_SUDOKU_ENTRY_BACK_REPEAT_CM  25U
#define TRACK_SUDOKU_ENTRY_BACK_DEFAULT_CM 30U
#define TRACK_SUDOKU_DWELL_MS           600U     /* 倒车回扫见到未确认块最佳区时短停 0.6 s 零模糊抓帧时间，毫秒（保留兼容） */
#define TRACK_SUDOKU_DWELL_COOLDOWN_MS  600U     /* 两次短停最小冷却间隔，毫秒（保留兼容） */
#define TRACK_SUDOKU_FAR_TAG_MIN_M      0.42f    /* 顶角偶数 Tag(0/2/4/6) 最佳停拍下限（保证底角奇数 Tag 在画内），米 */
#define TRACK_SUDOKU_FAR_TAG_MAX_M      1.15f    /* 顶角偶数 Tag(0/2/4/6) 最佳停拍上限，米 */
#define TRACK_SUDOKU_FAR_TAG_TOO_CLOSE_M 0.36f   /* 顶角偶数 Tag 近于该距说明底角已出画，需先倒退入画 */
#define TRACK_SUDOKU_NEAR_TAG_MIN_M     0.16f    /* 底角奇数 Tag(1/3/5/7) 最佳停拍下限，米 */
#define TRACK_SUDOKU_NEAR_TAG_MAX_M     0.85f    /* 底角奇数 Tag(1/3/5/7) 最佳停拍上限，米 */
#define TRACK_SUDOKU_NEAR_TAG_TOO_CLOSE_M 0.12f  /* 底角奇数 Tag 过近倒退下限，米 */
#define TRACK_SUDOKU_CLEAR_AHEAD_M      0.50f    /* 前进连续无任何数独 Tag 达 0.50 m 且未满 4 块，才开始低速倒退，米 */
#define TRACK_SUDOKU_CLEAR_AHEAD_MS     0U       /* 纯按 0.50 m 编码器里程判无板，不再额外拖延时间 */
#define TRACK_SUDOKU_DEFAULT_TAG_DIST_M 0.65f    /* 无距离位时估算板子前缘的默认前向距离，米 */
#define TRACK_SUDOKU_BOARD_SPAN_M       0.28f    /* 单块 30 cm 数独板远端偶数 Tag 到近缘的纵向偏移，米 */
#define TRACK_SUDOKU_RESCAN_LEAD_M      0.65f    /* 无解重扫倒回物理第 1 块前缘之前的起扫预留距离，米 */
#define TRACK_SUDOKU_TAG_PASS_MS        400U     /* 保留兼容宏 */
#define TRACK_SUDOKU_TAG_PASS_M         0.25f    /* 保留兼容宏 */
#define TRACK_SUDOKU_NO_SEE_REVERSE_M   TRACK_SUDOKU_CLEAR_AHEAD_M /* 兼容宏映射到前方无板判距 */
#define TRACK_SUDOKU_REV_MAX_M          6.00f    /* 漏块/无解倒车最大允许退回距离（视觉看到斑马线为主条件，此为防跑飞兜底），米 */
#define TRACK_SUDOKU_REV_MAX_MS         20000U   /* 漏块/无解倒车最长时间上限（防跑飞兜底），毫秒 */
#define TRACK_SUDOKU_FLOOR_MARGIN_M     0.85f    /* 允许倒车退回二圈起点后的余量（确保紧贴斑马线的第 1 块也能完整退回入画），米 */
#define TRACK_SUDOKU_MAX_RETRIES        3U       /* 保留兼容宏（严格 4/4 模式下不跳过未识块） */
#define TRACK_SUDOKU_TOTAL_TIMEOUT_MS   30000U   /* 保留兼容宏（严格 4/4 模式下未识完 4 块绝不退出数独状态） */
#define TRACK_SUDOKU_REV_YAW_KP         3.5f     /* 倒车陀螺航向锁比例增益，(rad/s)/rad */
#define TRACK_SUDOKU_REV_OMEGA_MAX      1.8f     /* 倒车转向角速度上限，rad/s */
/* 数独区专用角速度环 PID 默认值（菜单“数独区”可独立调节，不影响一圈/二圈与环岛 PID）。 */
#define TRACK_SUDOKU_YAW_KP_DEFAULT_X100    600U   /* 6.00 */
#define TRACK_SUDOKU_YAW_KI_DEFAULT_X100    250U   /* 2.50 */
#define TRACK_SUDOKU_GYRO_KD_DEFAULT_X100   1000U  /* 10.00 */
#define TRACK_SUDOKU_REV_LAT_GAIN       1.2f     /* 倒车双边横向纠偏航向偏置斜率，rad/m */
#define TRACK_SUDOKU_REV_LAT_MAX_RAD    0.14f    /* 倒车双边横向纠偏航向偏置上限（±8°），rad */

/* ---------------------------------------------------------------------------
 * 比赛巡航转速（单位换算与菜单步进）
 * ------------------------------------------------------------------------- */
#define TRACK_DEFAULT_RPM           300U     /* 第一圈默认巡航转速，rpm */
#define TRACK_DEFAULT_LAP2_RPM      300U     /* 第二圈默认巡航转速，rpm（菜单可独立调节） */
#define TRACK_MIN_RPM               20U      /* 菜单可设最低转速，rpm */
#define TRACK_MAX_RPM               900U     /* 菜单可设最高转速，rpm */
#define TRACK_RPM_STEP_FINE         5U       /* 单按 UP/DOWN 步进，rpm */
#define TRACK_RPM_STEP_COARSE       20U      /* 长按连发步进，rpm */
#define TRACK_RPM_TO_MPS(rpm)       ((float)(rpm) * (6.2831853f * TRACK_RADIUS_M / 60.0f))
#define TRACK_MPS_TO_RPM(mps)       ((float)(mps) * (60.0f / (6.2831853f * TRACK_RADIUS_M)))

/* ---------------------------------------------------------------------------
 * 视觉丢失策略 + 200 Hz 陀螺仪/里程计前瞻轨迹预测
 * ------------------------------------------------------------------------- */
#define TRACK_HOLD_SPEED_MPS            0.30f    /* 预测预算耗尽且静止台架时的兜底速度，m/s（实车行驶超限时主动刹停） */
#define TRACK_HOLD_SLOW_MS              120U     /* 无实测曲率持续该时间后开始限速，毫秒 */
#define TRACK_EST_SPEED_MPS             0.44f    /* 视觉估计帧（GYRO_PREDICT/DRIFT_RECOVER/单边估计）安全限速，m/s */
#define TRACK_EST_FAILSAFE_MS           1000U    /* 实车连续估计帧（bit4）最长续行时间，超限主动刹停并安全找线，毫秒 */
#define TRACK_EST_FAILSAFE_M            0.70f    /* 实车连续估计帧（bit4）最长续行里程，米 */
#define TRACK_LINK_LOST_STOP_MS         500U     /* 香橙派断流（o==NULL）超过该时长且车在行驶时主动刹停防横冲直撞，毫秒 */
#define TRACK_VISION_LOST_STOP_MS       0U       /* 0=不因丢线锁故障停车；超限时受控刹停并安全待命/找线 */
#define TRACK_PRED_ENGAGE_MS            100U     /* o==NULL 断流持续该时间切入前瞻预测（与延迟航向锁无缝衔接） */
#define TRACK_PRED_MAX_MS               1400U    /* 普通弯道/S弯无视觉前瞻续行时间上限（按 0.40 m/s 覆盖 0.72 m 盲弯），毫秒 */
#define TRACK_PRED_MAX_M                0.72f    /* 普通弯道/S弯无视觉前瞻续行最大里程，米 */
#define TRACK_PRED_SPEED_MPS            0.48f    /* 直/缓弯前瞻续行安全巡航速度，m/s */
#define TRACK_PRED_CURVE_SPEED_MPS      0.44f    /* 急弯/S弯/环岛前瞻续行安全巡航速度，m/s */
#define TRACK_PRED_ARC_HOLD_M           0.42f    /* 急弯盲区等半径圆弧保持里程（避免过早拉直外抛），米 */
#define TRACK_PRED_ARC_DECAY_M          0.70f    /* 超过等弧保持段后的平滑回正距离常数，米 */
#define TRACK_PRED_TURN_MAX_RAD         2.00f    /* 非环岛急弯盲区最大累计转角上限（约 115°，防原地死转），rad */
#define TRACK_PRED_SLOPE_DECAY_M        0.25f    /* 兼容保留宏 */
#define TRACK_PRED_SLOPE_MAX_INV_M2     5.5f     /* 曲率里程斜率 dκ/ds 硬限幅，1/m² */
#define TRACK_PRED_KAPPA_MAX_INV_M      4.2f     /* 盲区前瞻预测曲率硬上限（覆盖 R=0.24 m 发卡弯），1/m */
#define TRACK_PRED_RING_UNWIND_START    4.80f    /* 环岛累计陀螺转角起回正角（约 275°），rad */
#define TRACK_PRED_RING_UNWIND_END      6.11f    /* 环岛累计陀螺转角回正至出环切线角（约 350°），rad */
#define TRACK_RECOVER_BOOST_MS          450U     /* 视觉恢复后的低速强转向对齐窗口，毫秒 */
#define TRACK_RECOVER_STEER_V_MIN_MPS   0.34f    /* 恢复窗口计算 ω=v·κ 的最低有效速度，杜绝起步只微摆头，m/s */
#define TRACK_RECOVER_LAUNCH_V_MPS      0.24f    /* 刹停解锁起步初速度下限，直接跨过 0.12 m/s 陀螺闭环死区，m/s */

/* ---------------------------------------------------------------------------
 * 转向安全硬限幅（菜单“转向限幅”页可调，掉电写入 Flash v3）
 * 说明：三档曲率滤波算法已删除，以下旧字段常量仅用于 Flash v1/v2/v3 兼容填充。
 * ------------------------------------------------------------------------- */
#define TRACK_CURVE_TAU_STRAIGHT_MS 80U      /* Flash v3 兼容默认占位，控制环不使用 */
#define TRACK_CURVE_TAU_MEDIUM_MS   40U      /* Flash v3 兼容默认占位，控制环不使用 */
#define TRACK_CURVE_TAU_SHARP_MS    20U      /* Flash v3 兼容默认占位，控制环不使用 */
#define TRACK_CURVE_KAPPA1_MILLI    500U     /* Flash v3 兼容默认占位，控制环不使用 */
#define TRACK_CURVE_KAPPA2_MILLI    1500U    /* Flash v3 兼容默认占位，控制环不使用 */
#define TRACK_CURVE_RATE_MILLI      30000U   /* Flash v3 兼容默认占位，控制环不使用 */

#define TRACK_CURVE_LIMIT_MIN_MILLI 1000U    /* 曲率硬限幅下限 1.0 /m */
#define TRACK_CURVE_LIMIT_MAX_MILLI 25000U   /* 曲率硬限幅上限 25.0 /m */
#define TRACK_CURVE_LIMIT_MILLI     15000U   /* 曲率硬限幅默认 15.0 /m */
#define TRACK_CURVE_LIMIT_INV_M     ((float)TRACK_CURVE_LIMIT_MILLI * 0.001f)

#define TRACK_OMEGA_LIMIT_MIN_MILLI 1000U    /* 总角速度限幅下限 1.0 rad/s */
#define TRACK_OMEGA_LIMIT_MAX_MILLI 25000U   /* 总角速度限幅上限 25.0 rad/s */
#define TRACK_YAW_COMMAND_LIMIT_MILLI 10000U /* 总角速度限幅默认 10.0 rad/s */
#define TRACK_YAW_COMMAND_LIMIT     ((float)TRACK_YAW_COMMAND_LIMIT_MILLI * 0.001f)

/* ---------------------------------------------------------------------------
 * 陀螺 Z 轴角速度环（直出差速 PWM，绕过编码器速度环）
 * 控制律：
 *   turn_pwm = FF·ω_ref + (Kp·SCALE)·(ω_ref - gyro)
 *            + ∫(Ki·SCALE)·(ω_ref - gyro)·dt - Kd_pwm·d(gyro)/dt
 * 物理标定：
 *   FF = 0.5 × TRACK_WIDTH_M × (60 / 2πR) × PID_FF_GAIN_AVG ≈ 278.4 PWM/(rad/s)，
 *   即使陀螺未就绪或旁路，也能凭运动学前馈精确转向；
 *   菜单/蓝牙命令 9 的 Kp∈[0,20]、Ki∈[0,500] 乘以 SCALE=100 映射为 PWM 增益：
 *     默认 Kp=8.0 -> 800 PWM/(rad/s)，Ki=2.5 -> 250 PWM/(rad/s·s)。
 * ------------------------------------------------------------------------- */
#define TRACK_GYRO_FF_PWM           (0.5f * TRACK_WIDTH_M * TRACK_MPS_TO_RPM(1.0f) * PID_FF_GAIN_AVG)
#define TRACK_GYRO_PWM_SCALE        100.0f   /* 菜单/命令 9 增益 -> PWM/(rad/s) 换算系数 */
#define TRACK_YAW_KP                6.0f     /* 默认角速度环比例增益（= 600 PWM/(rad/s)） */
#define TRACK_YAW_KI                2.5f     /* 默认角速度环积分增益（= 250 PWM/(rad/s·s)） */
#define TRACK_GYRO_KD_PWM           10.0f    /* 陀螺实测微分阻尼，PWM/(rad/s²)，抑制甩尾同时减少噪声放大 */
#define TRACK_GYRO_KD_MAX_X100      1000000U /* 陀螺微分阻尼 Kd ×100 上限（10000.00，常态与环岛共用） */
#define TRACK_DIFF_DEFAULT_PCT      100U     /* 默认外轮增速/内轮减速差速系数（100 = 1.00 对称差速） */
#define TRACK_DIFF_MAX_PCT          200U     /* 差速系数上限（200 = 2.00） */
#define TRACK_GYRO_D_TAU_S          0.035f   /* 陀螺微分一阶低通时间常数，秒（35 ms，抑制主循环 I2C 采样台阶毛刺） */
#define TRACK_GYRO_I_LIMIT_PWM      2000.0f  /* 角速度环积分限幅，PWM（±20% 占空比） */
#define TRACK_GYRO_PWM_LIMIT        10000.0f /* 差速 PWM 放开至硬件满量程 10000（±100% 占空比，取消人为 PWM 限幅） */
#define TRACK_YAW_MIN_SPEED_MPS     0.12f    /* 低于该速度仅用运动学前馈，避免静止放大零漂 */

/* ---------------------------------------------------------------------------
 * 预览制动速度包络（参考 vision_track_lab 的 SpeedPlanner）
 * 说明：
 *   - 直道保持圈速；对近端/远端曲率按
 *       v_allow = sqrt(v_corner² + 2·a_brake·max(0, d - reaction))
 *     取最小值，弯前在“制动距离 + 反应距离”处开始平滑降速；
 *   - 曲率-里程历史回查 d_near 前的曲率，得到车轴当前位置的弯速上限，
 *     防止连续弯里前瞻包络允许超速；
 *   - 每帧最大行程限速 v=0.08 m / 实际帧间隔：14.8 FPS 约 1.18 m/s，
 *     30 FPS 约 2.4 m/s。低帧率时直道速度必须受限，否则一帧 12 cm，
 *     任何前瞻/刹车都来不及；想跑快先提高实际 FPS；
 *   - 角速度始终按降速后实际线速度计算（omega_v = v_eff），
 *     不再随急弯降速开关切换，避免入弯时放大等效曲率导致内切。
 * 下面两个旧宏仅保留给主机回归/兼容，当前控制环不再使用该公式。
 * ------------------------------------------------------------------------- */
#define TRACK_CURVE_SLOW_START_INV_M 2.2f    /* 旧公式兼容，控制环未使用，1/m */
#define TRACK_CURVE_SLOW_GAIN        0.45f   /* 旧公式兼容，控制环未使用 */
#define TRACK_CORNER_MIN_OUTER_RPM    500U   /* 已删除外轮窗口；仅作旧 Flash 兼容默认值 */
#define TRACK_CURVE_OMEGA_KEEP_RATIO 0.0f    /* 旧兼容常量：等效曲率保留比例固定 0 */

/* ---------------------------------------------------------------------------
 * 延迟对齐航向锁外环（角度外环 -> 陀螺角速度内环，200 Hz 串级）
 * 原理：
 *   1) 每 5 ms 记录 (yaw, distance) 到 24 拍（120 ms）历史环形队列；
 *   2) 收到新视觉帧时按 processing_age_ms + 固定曝光/串口延迟 回查拍照时刻的
 *      (anchor_yaw, anchor_dist)，把零漂每帧重锚归零，并扣除视觉延迟；
 *   3) 200 Hz 实时比较“沿曲率弧线本应转过的角度 κ·Δs”与“陀螺实际转过的角度 Δyaw”：
 *        heading_err = κ·(distance - anchor_dist) - (yaw - anchor_yaw)
 *        ω_ref       = v·κ + TRACK_HEADING_KP · heading_err
 *      直道（κ=0）自动锁死航向抗万向轮甩尾，弯道任意速度零稳态滞后、实时抑过冲/内切。
 * ------------------------------------------------------------------------- */
#define TRACK_HEADING_LOCK_ENABLE   1U       /* 1=启用延迟对齐航向锁外环，0=回退纯 v·κ */
#define TRACK_YAW_HIST_LEN          24U      /* 历史航向/里程队列深度：24 × 5 ms = 120 ms */
#define TRACK_VISION_FIXED_LAG_MS   15U      /* 相机曝光 + 串口传输固定延迟估计，ms */
#define TRACK_HEADING_KP            7.0f     /* 角度外环比例增益，(rad/s)/rad（更硬航向纠正） */
/* 连续曲率限速（NAV 菜单每圈可调 a_lat_limit=ay_max_x100，2.5..25 m/s²）：
 *   直道/缓弯由巡航速度封顶；弯道按
 *     v_lim(k) = min(v_cruise, sqrt(a_lat_limit / |k_preview|))
 *   连续取速，不再使用缓弯/急弯固定档位。近端/远端曲率各自取限速，提前降速用
 *     v_allow = sqrt(v_lim² + 2·a_brake·max(0, d-reaction))
 *   平滑包络，近端进入 TRACK_PRECORNER_BRAKE_DIST_M 直接压到该曲率限速。
 *   旧 gentle/sharp 字段仅保留 Flash/蓝牙兼容，不参与控制。 */
#define TRACK_VISION_M_PER_PX       0.00234375f /* 鸟瞰像素→米（0.45 m / 192 px） */
#define TRACK_BAND_GENTLE_MIN_INV_M 0.50f      /* 缓弯/直道默认阈值，1/m（兼容旧引用） */
#define TRACK_BAND_SHARP_MIN_INV_M  1.20f      /* 急弯/缓弯默认阈值，1/m（兼容旧引用） */
#define TRACK_BAND_THRESH_MIN_X100  10U        /* 阈值下限 0.10 /m（×100 整数） */
#define TRACK_BAND_THRESH_MAX_X100  300U       /* 阈值上限 3.00 /m（×100 整数） */
#define TRACK_BAND_THRESH_STEP_X100 5U         /* 阈值编码/菜单步进 0.05 /m（×100） */
#define TRACK_BAND_GENTLE_DEFAULT_X100 50U     /* 缓弯阈值默认 0.50 /m */
#define TRACK_BAND_SHARP_DEFAULT_X100  120U    /* 急弯阈值默认 1.20 /m */
#define TRACK_GENTLE_SPEED_DEFAULT_MPS 1.00f   /* 缓弯默认限速，m/s */
#define TRACK_SHARP_SPEED_DEFAULT_MPS  0.70f   /* 急弯默认限速，m/s */
#define TRACK_PREVIEW_BRAKE_MPS2    3.0f       /* 提前降速规划用减速度，m/s² */
#define TRACK_PREVIEW_REACTION_M    0.40f      /* 反应距离（视觉+串口+执行），米 */
#define TRACK_PREVIEW_FAR_MIN_M     0.60f      /* 远端曲率最小前向距离，米（对齐视觉实际 far 采样 ~0.55~0.64 m） */
#define TRACK_PREVIEW_FAR_EXTRA_M   0.20f      /* 远端至少再比近端远多少，米 */
#define TRACK_PRECORNER_BRAKE_DIST_M  0.80f    /* 近端进入该距离直接压到所在档速度，米 */
#define TRACK_CURVE_HIST_LEN        96U        /* 曲率-里程延迟队列：96×5ms=480ms */
/* 每帧最大行程保护上限：底层已有 200 Hz 陀螺仪+里程计惯导插值（每帧间 6~10 拍闭环），
 * 放宽至 0.28 m/帧，彻底解除实车 20~30 FPS 下旧 0.08 m 造成的 ~470-550 rpm 隐形天花板，
 * 仅在相机严重卡顿（<10 FPS）时温和托底限速。 */
#define TRACK_MAX_FRAME_TRAVEL_M    0.28f
#define TRACK_HEADING_ERR_LIMIT_RAD 0.70f    /* 航向偏差限幅（±40°），防异常跳变甩头 */

/* ---------------------------------------------------------------------------
 * Step 2 约束 LTV-MPC 直通执行 + Step 1 零内切 Frenet LQR 自动双模：
 *   - 视觉侧启用 10 步盲区记忆 LTV-MPC（含内岛走廊硬约束）时，TYPE=1 仅下发最优曲率 κ_mpc
 *     （清 bit0|bit1|bit5），F407 自动走 200 Hz 实测车速 × κ_mpc + 延迟对齐航向锁直通执行；
 *   - 若视觉侧传 --no-mpc 或回退发 bit0|bit1|bit5，F407 自动运行 Step 1 闭式 Frenet LQR：
 *       ω_ff = ff_gain * v * k * cos(ψ_e) / max(0.45, 1 - k * e_y)
 *       K1 = TRACK_LQR_K1_GAIN_SCALE * K_y
 *       K2 = sqrt(0.5 * K_psi^2 + 2 * v * K1)
 *       ω_ref = ω_ff - K1 * e_y - K2 * ψ_e
 * ------------------------------------------------------------------------- */
#define TRACK_MPC_STEP2_SUPPORT         1U       /* 1=Step 2 MPC 直通曲率 + 实测车速航向锁对齐 */
#define TRACK_STANLEY_NAV_ENABLE        1U       /* 1=启用零内切 Frenet LQR 复合导航，0=回退纯跟踪+航向锁 */
#define TRACK_LQR_K1_GAIN_SCALE         3.0f     /* 菜单 K_y -> LQR 横向增益 K1 的映射倍率（默认 2.8 -> 8.4 (rad/s)/m） */
#define TRACK_LQR_DENOM_MIN             0.45f    /* 弧长分母 (1 - k * e_y) 安全下限 */
#define TRACK_LQR_COS_MIN               0.25f    /* 前馈 cos(ψ_e) 安全下限 */
#define TRACK_LQR_LAT_LIMIT_M           0.50f    /* 参与 LQR 横向反馈的误差硬限幅，米 */
#define TRACK_PURE_STANLEY_ENABLE       0U       /* 1=纯斯坦利模式（屏蔽视觉曲率，仅用横偏+航向角） */
#define TRACK_PURE_STANLEY_LAT_MAX      0.85f    /* 纯斯坦利横向角限幅（±48.7°），rad */
#define TRACK_PURE_STANLEY_STEER_MAX    1.15f    /* 纯斯坦利虚拟前轮转角限幅（±65.9°，防 tan 发散），rad */
#define TRACK_PURE_STANLEY_REF_V_MPS    0.55f    /* 速度标定基准线速度（与默认 Kpsi=3.2 对应 L_eff≈0.172 m），m/s */
#define TRACK_PURE_STANLEY_MIN_V_SCALE  0.35f    /* 低速运动学缩放下限，保证低速仍有充足纠偏力矩，m/s */
#define TRACK_STANLEY_K_PSI             3.8f     /* 偏航角 + 横向角合成误差增益，(rad/s)/rad（更硬航向） */
#define TRACK_STANLEY_K_Y           3.5f     /* 横向偏差转横向角斜率，(m/s)/m（更硬追中线） */
#define TRACK_STANLEY_V0_MPS        0.25f    /* 低速软化偏置，m/s */
#define TRACK_STANLEY_LAT_ANG_MAX   0.65f    /* 横向角硬限幅（±37°），rad */
#define TRACK_STANLEY_VIS_ALPHA     0.45f    /* 新视觉帧互补融合权重 */
#define TRACK_STANLEY_FF_GAIN       1.0f     /* 赛道本体曲率前馈系数 */
/* 连续曲率限速：v_lim(k) = min(v_cruise, sqrt(a_lat_limit / |k_preview|))。
 * a_lat_limit 存放在兼容字段 ay_max_x100（m/s² ×100，菜单可调 2.50..25.00，
 * 步进 0.50），代替原先的缓弯/急弯固定速度档位。 */
#define TRACK_LAT_ACCEL_MIN_MPS2      2.50f
#define TRACK_LAT_ACCEL_MAX_MPS2     25.00f
#define TRACK_LAT_ACCEL_STEP_MPS2     0.50f
#define TRACK_LAT_ACCEL_DEFAULT_MPS2 4.50f
#define TRACK_MAX_LAT_ACCEL_MPS2     TRACK_LAT_ACCEL_DEFAULT_MPS2 /* 兼容旧引用 */
#define TRACK_ERR_SLOW_PSI_GAIN     1.5f     /* 超出切弯自由带后的航向误差保护降速系数 */
#define TRACK_ERR_SLOW_LAT_GAIN     3.0f     /* 超出切弯自由带后的横向误差保护降速系数 */
#define TRACK_ERR_FREE_LAT_M        0.065f   /* 帅气切弯横向内切免降速自由带（6.5 cm 内 100% 保速） */
#define TRACK_ERR_FREE_PSI_RAD      0.14f    /* 帅气切弯航向迎角免降速自由带（~8° 内 100% 保速） */
#define TRACK_ACCEL_UP_MPS2         4.8f     /* 满血纵向加速斜率（原 2.0 过慢致直道达不到目标转速），m/s² */
#define TRACK_DECEL_DOWN_MPS2       8.5f     /* 干脆晚刹减速斜率（配合高加速实现晚刹快出），m/s² */
#define TRACK_APEX_EXIT_CURVE_RATIO 0.72f    /* 近端前视曲率回落至车轴历史曲率 72% 以下判定过弯心提前开油 */
#define TRACK_APEX_EXIT_NEAR_WEIGHT 0.70f    /* 过弯心出弯时速度包络的前视直道释放权重 */
#define TRACK_RING_ENTRY_FF_MAX_YAW 0.38f    /* 入环首段（<22°）开放前瞻曲率引导切入，帅气入环，rad */
#define TRACK_RING_ENTRY_FF_LEAD    0.65f    /* 入环首段前瞻曲率前馈引导权重 */
#define TRACK_RING_OUT_RELEASE_M    0.18f    /* 出环直道回正稳走满 18 cm 立即解除慢加速锁满血冲刺，m */
#define TRACK_GAP_OUT_RELEASE_M     0.25f    /* 出断路直道回正稳走满 25 cm 立即解除慢加速锁，m */
#define TRACK_GYRO_LOAD_FF_GAIN     0.14f    /* 高速带载过弯轮胎侧偏摩擦速度自适应前馈系数，s/m */
#define TRACK_GYRO_STRAIGHT_REF_RAD 0.45f    /* 直道微扰柔化与弯道满力直通的分界角速度，rad/s */
#define TRACK_GYRO_STRAIGHT_KNEE    0.18f    /* 直道高增益（参数拉满）微振二阶柔化拐点，rad/s */
#define TRACK_GYRO_TURNIN_D_SCALE   0.22f    /* 入弯同向建角阶段微分阻尼衰减比，消除入弯反抽打架 */

/* ---------------------------------------------------------------------------
 * 入弯预瞄前馈
 * 说明：
 *   - 前瞻曲率（视觉 MPC/纯跟踪）比近端曲率更急时，按 LEAD 比例提前给出
 *     转向前馈，解决“入弯太晚、到弯心才猛烈打角”导致的甩尾；
 *   - 只放大同向、更急的前瞻曲率；出弯前瞻先回落时不会提前回正，避免切弯。
 *   - 摩擦椭圆纵向加速限制已删除，弯中加速固定按 TRACK_ACCEL_UP_MPS2。
 * ------------------------------------------------------------------------- */
/* 允许用 -D 覆盖，便于主机闭环仿真批量扫参；固件默认值不变。 */
#ifndef TRACK_PREVIEW_FF_ENABLE
#define TRACK_PREVIEW_FF_ENABLE        1U     /* 1=启用入弯预瞄转向前馈 */
#endif
#ifndef TRACK_PREVIEW_FF_LEAD
#define TRACK_PREVIEW_FF_LEAD          1.00f  /* 前瞻曲率参与前馈的比例（0=仅近端，1=完全用前瞻） */
#endif
#ifndef TRACK_PREVIEW_FF_MIN_INV_M
#define TRACK_PREVIEW_FF_MIN_INV_M     0.25f  /* 前瞻曲率低于该值时视为直道噪声，不提前转向 */
#endif
#ifndef TRACK_PREVIEW_FF_ERR_SUPPRESS_M
#define TRACK_PREVIEW_FF_ERR_SUPPRESS_M 0.02f /* 横偏超过该值且前瞻曲率恰为纠偏方向时抑制前馈，防重复纠偏 */
#endif

/* 渐进贴弯心内切（赛车线偏置）：弯内按曲率比例平滑向内弯心贴靠（上限 4.2 cm），预抵消离心外推并缩短过弯半径提速。 */
#ifndef TRACK_INSIDE_BIAS_ENABLE
#define TRACK_INSIDE_BIAS_ENABLE       1U
#endif
#ifndef TRACK_INSIDE_BIAS_M
#define TRACK_INSIDE_BIAS_M            0.042f
#endif
#ifndef TRACK_INSIDE_BIAS_GAIN_M
#define TRACK_INSIDE_BIAS_GAIN_M       0.016f /* 每 1/m 曲率对应的内切目标偏置，m/(1/m) */
#endif
#ifndef TRACK_INSIDE_BIAS_MIN_INV_M
#define TRACK_INSIDE_BIAS_MIN_INV_M    0.35f  /* 曲率大于该值才启用内切偏置 */
#endif

/* 弯道档位速度与出弯加速（外轮最低/最高轮速窗口已删除）：
 *   - 弯道目标速度只由上面的三档速度（直道/缓弯/急弯）给出，不再叠加外侧
 *     轮轮速上下限；
 *   - 弯中/出弯纵向加速固定按 TRACK_ACCEL_UP_MPS2=2.0，不再按摩擦椭圆折减
 *     （原“出弯加速率”菜单项已删除）。 */
#define TRACK_CURVE_SPEED_MIN_RPM    60U      /* 菜单轮速形式下限，rpm（≈0.20 m/s） */
#define TRACK_CURVE_SPEED_MAX_RPM    880U     /* 菜单轮速形式上限，rpm（≈2.99 m/s） */
#define TRACK_CORNER_MAX_OUTER_RPM   650U     /* 已删除外轮窗口；仅作旧 Flash 兼容默认值 */

/* ---------------------------------------------------------------------------
 * 丢失曲率回传保持策略
 * 说明：
 *   - TRACK_CURVE_LOST_DECAY_MS：0=丢失曲率回传时一直保持上次曲率运行，不衰减回零
 *     （非 0 时，完全丢线超过该毫秒数后按 20 /(m·s) 回零并微降速至 90%）；
 *   - TRACK_ESTIMATED_CURVE_MAX_MS：0=连续单边估计（VISION_CURVATURE_ESTIMATED）
 *     持续跟踪不设超时上限；非 0 时超过该毫秒数后回零；
 *   - TRACK_CURVE_HOLD_ANCHOR_MS：丢失曲率超过 200 ms 后释放旧航向锚点，纯靠
 *     ω_ref=v·κ 与陀螺角速度内环稳定保持上次曲率；收到新有效曲率帧立即重锚。
 * ------------------------------------------------------------------------- */
#define TRACK_CURVE_LOST_DECAY_MS       0U
#define TRACK_ESTIMATED_CURVE_MAX_MS    0U
#define TRACK_CURVE_HOLD_ANCHOR_MS      200U
#define TRACK_CURVE_LOST_DECAY_INV_M_S  20.0f
#define TRACK_CURVE_LOST_SPEED_FACTOR   0.90f

/* 转向限幅参数结构（保持原字段布局，保证 Flash v1/v2/v3 无缝兼容；
 * 仅 curve_limit_milli 与 omega_limit_milli 参与实时控制）。 */
typedef struct {
    uint16_t tau_straight_ms;   /* Flash v3 兼容保留字段 */
    uint16_t tau_medium_ms;     /* Flash v3 兼容保留字段 */
    uint16_t tau_sharp_ms;      /* Flash v3 兼容保留字段 */
    uint16_t kappa1_milli;      /* Flash v3 兼容保留字段 */
    uint16_t kappa2_milli;      /* Flash v3 兼容保留字段 */
    uint16_t rate_milli;        /* Flash v3 兼容保留字段 */
    uint16_t curve_limit_milli; /* 曲率硬限幅，0.001/m */
    uint16_t omega_limit_milli; /* 总角速度限幅，0.001 rad/s */
} TrackCurveParams;

/* 角速度阻尼与复合导航参数（菜单“角速度环 -> Kd”及“闭环 -> 航向与横向环”可调）。 */
typedef struct {
    uint8_t  stanley_enable;      /* 1=启用复合导航，0=回退纯跟踪+航向锁 */
    uint8_t  vision_lag_ms;       /* 视觉固定延迟补偿，ms (0..80) */
    uint8_t  curve_slow_enable;   /* 1=启用曲率阈值档位降速，0=关闭(单环/四环均恒速过弯) */
    uint8_t  err_slow_pct;        /* 跟踪误差降速力度: 0 / 30 / 60 / 100 (%) */
    uint32_t gyro_kd_x100;        /* 陀螺微分阻尼 Kd ×100 (0..1000000 -> 0..10000.00) */
    uint32_t k_psi_x100;          /* 航向合成误差增益 K_psi ×100 (不限上限，>=0) */
    uint32_t heading_kp_x100;     /* 角度环/回退航向锁 Kp ×100 (不限上限，>=0) */
    uint16_t k_y_x100;            /* 横向角斜率 K_y ×100 (0..1500 -> 0..15.00) */
    uint16_t ff_gain_x100;        /* 赛道曲率前馈系数 ×100 (0..200 -> 0..2.00) */
    uint16_t vis_alpha_x100;      /* 视觉互补融合权重 ×100 (5..100 -> 0.05..1.00) */
    uint16_t v0_x100;             /* 低速软化偏置 v0 ×100 (5..100 -> 0.05..1.00) */
    uint16_t ay_max_x100;         /* 侧向加速度上限 a_lat_limit，m/s²×100 (250..2500, 步进50) */
    uint16_t gentle_speed_x100;   /* 缓弯限速 缓弯阈值≤|κ|<急弯阈值，m/s×100 (20..300)，菜单以 rpm 显示 */
    uint16_t sharp_speed_x100;    /* 急弯限速 |κ|≥急弯阈值，m/s×100 (20..300)，菜单以 rpm 显示 */
    uint16_t gentle_thresh_x100;  /* 直道/缓弯曲率阈值，1/m×100 (10..300 -> 0.10..3.00，步进 5) */
    uint16_t sharp_thresh_x100;   /* 缓弯/急弯曲率阈值，1/m×100 (10..300 -> 0.10..3.00，步进 5) */
    uint16_t curve_min_outer_rpm;    /* 已删除外轮限制，兼容 Flash/蓝牙保留 */
    uint16_t curve_max_outer_rpm;    /* 已删除外轮限制，兼容 Flash/蓝牙保留 */
    uint8_t  pure_stanley_enable; /* 1=纯斯坦利模式(屏蔽曲率接收,仅用横偏+航向角) */
    uint8_t  reserved[5];         /* 4 字节对齐保留（44 B 无隐式填充），固定为 0，便于 memcmp 严格比对 */
} TrackNavParams;

/* 环岛专用 PID 与目标转速参数（视觉进入 RUNNING 到出环 OUT 期间自动生效，菜单可在线调节）。 */
typedef struct {
    uint32_t yaw_kp_x100;  /* 环岛角速度环比例 Kp ×100 (不限上限，>=0) */
    uint32_t k_psi_x100;   /* 环岛航向增益 Kpsi ×100 (不限上限，>=0) */
    uint32_t gyro_kd_x100; /* 环岛陀螺微分阻尼 Kd ×100 (0..1000000 -> 0..10000.00) */
    uint16_t rpm;          /* 第一圈环岛目标转速，rpm (TRACK_MIN_RPM..TRACK_MAX_RPM) */
    uint16_t yaw_ki_x100;  /* 环岛角速度环积分 Ki ×100 (0..50000 -> 0..500.00) */
    uint16_t k_y_x100;     /* 环岛横向增益 Ky ×100 (0..1500 -> 0..15.00) */
    uint16_t rpm_lap2;     /* 第二圈环岛目标转速，rpm（0=沿用第二圈默认值） */
} TrackRingParams;

/* 分圈与数独区独立参数（第一圈 / 第二圈 / 数独区状态完全分开，屏幕可调、可掉电保存，
 * 预瞄点通过 STATUS v4 实时同步至香橙派视觉端）。 */
typedef struct {
    uint16_t lap1_rpm;               /* 第一圈巡航转速，rpm */
    uint16_t lap1_lookahead_px;      /* 第一圈普通赛道预瞄点，px */
    uint16_t lap1_ring_rpm;          /* 第一圈环岛目标转速，rpm */
    uint16_t lap1_ring_lookahead_px; /* 第一圈环岛预瞄点，px */
    uint16_t lap2_rpm;               /* 第二圈巡航转速，rpm */
    uint16_t lap2_lookahead_px;      /* 第二圈普通赛道预瞄点，px */
    uint16_t lap2_ring_rpm;          /* 第二圈环岛目标转速，rpm */
    uint16_t lap2_ring_lookahead_px; /* 第二圈环岛预瞄点，px */
    uint16_t sudoku_rpm;             /* 第二圈数独区限速转速（前进与后退倒车均采用），rpm */
    uint16_t sudoku_lookahead_px;    /* 第二圈数独区预瞄点，px */
    uint16_t yellow_rpm;             /* 黄障接近/绕障/回正缓冲目标转速，rpm（屏幕可调，Flash v6 保存） */
    uint16_t gap_rpm;                /* 断路处理目标转速，rpm（0=随当前圈巡航转速，20..900=屏幕设定固定转速，Flash v7 保存） */
    uint16_t diff_out_pct;           /* 转弯外轮增速差速系数 ×100（0..200 -> 0.00..2.00，默认 100） */
    uint16_t diff_in_pct;            /* 转弯内轮减速差速系数 ×100（0..200 -> 0.00..2.00，默认 100） */
    uint16_t yellow_offset_cm;       /* 黄障右绕横向偏移，cm（15..35，默认 23，菜单“黄障偏移”，Flash v14 保存） */
    uint16_t gap_out_accel_x100;     /* 断路出口后恢复目标车速加速上限 ×100（20..200 步进10，默认60，菜单“出断加速”，Flash v15 保存） */
    uint16_t ring_out_accel_x100;    /* 环岛出环后恢复目标车速加速上限 ×100（20..200 步进10，默认60，菜单“出环加速”，Flash v16 保存） */
    uint16_t sudoku_entry_back_cm;   /* 首次进入数独区初始后退距离，cm（0..100 步进5，默认30，Flash v17 保存） */
} TrackLapProfile;

/* 四态独立参数槽：一圈常态 / 一圈环岛 / 二圈常态 / 二圈环岛（速度环/转向限幅按槽独立，掉电保存）。 */
typedef enum {
    TRACK_SLOT_LAP1_NORMAL = 0U,
    TRACK_SLOT_LAP1_RING   = 1U,
    TRACK_SLOT_LAP2_NORMAL = 2U,
    TRACK_SLOT_LAP2_RING   = 3U,
    TRACK_SLOT_COUNT       = 4U
} TrackProfileSlot;

/* 赛段枚举，顺序参与菜单显示与遥测，不可随意改。 */
typedef enum {
    TRACK_SEGMENT_TRACK,     /* 0：正常巡线 */
    TRACK_SEGMENT_GAP,       /* 1：断路盲走 */
    TRACK_SEGMENT_BYPASS,    /* 2：绕障 */
    TRACK_SEGMENT_RED,       /* 3：红灯停车 */
    TRACK_SEGMENT_FINISHED,  /* 4：完赛 */
    TRACK_SEGMENT_FAULT      /* 5：赛段故障 */
} TrackPhase;

/* 赛段故障原因，顺序与菜单“故障 7”显示一致。 */
typedef enum {
    TRACK_FAULT_NONE = 0,       /* 无赛段故障 */
    TRACK_FAULT_PERIOD,         /* 控制周期异常 */
    TRACK_FAULT_VISION,         /* 视觉丢失超时 */
    TRACK_FAULT_GAP,            /* 断路超限 */
    TRACK_FAULT_BYPASS,         /* 绕障超限 */
    TRACK_FAULT_RED,            /* 红障超时 */
    TRACK_FAULT_RING_ENTRY      /* 入环窗口内没有形成有效同向转角 */
} TrackFaultReason;

/* 绕障三段式子状态（外切 -> 平行越障清尾 -> 平滑回切）。 */
typedef enum {
    TRACK_BYPASS_NONE = 0,      /* 非绕障 */
    TRACK_BYPASS_OUT,           /* 1：陀螺角度引导外切变道 */
    TRACK_BYPASS_PASS,          /* 2：平行越障清尾 */
    TRACK_BYPASS_RETURN         /* 3：平滑回切与视觉接管 */
} TrackBypassStage;

/* 路障接近预减速状态（仅用于状态观测与速度规划）。 */
typedef enum {
    TRACK_APPROACH_NONE = 0,    /* 无路障预减速 */
    TRACK_APPROACH_YELLOW,      /* 1：黄障预减速准备绕障 */
    TRACK_APPROACH_RED          /* 2：第二圈红障预减速准备刹停 */
} TrackApproachState;

/* 第二圈数独寻板与无序必识+求解重扫子状态（过第 2 条斑马线车尾后激活）。 */
typedef enum {
    TRACK_SUDOKU_OFF = 0,       /* 0：非数独状态 */
    TRACK_SUDOKU_SEARCH,        /* 1：过第 2 条斑马线车尾后的 5 s 低速寻数独窗口 */
    TRACK_SUDOKU_FWD,           /* 2：数独状态低速前进识别（无序入态，丢板走满 0.5 m 再倒退） */
    TRACK_SUDOKU_DWELL,         /* 3：倒车补漏块期间见清晰区短停 0.6 s 零模糊抓帧 */
    TRACK_SUDOKU_REVERSE,       /* 4：读完未满 4 块倒车（数独限速+双边线摆正，至看到斑马线转 FWD） */
    TRACK_SUDOKU_REWIND,        /* 5：4 块无解清空后倒车（数独限速+双边线摆正，至看到斑马线转 FWD） */
    TRACK_SUDOKU_DONE,          /* 6：4 块已收齐且唯一解算成功，恢复二圈巡航 */
    TRACK_SUDOKU_ENTRY_BACK     /* 7：首次进入数独区先按可调距离后退，再前进搜索 */
} TrackSudokuStage;

typedef enum {
    TRACK_SUDOKU_SOLVE_PENDING = 0, /* 未满 4 块或主循环正在求解校验中 */
    TRACK_SUDOKU_SOLVE_OK,          /* 4 块唯一解算成功 -> 允许退出数独状态 */
    TRACK_SUDOKU_SOLVE_FAILED       /* 4 块冲突/无解/多解/超限 -> 清空并倒回物理第 1 块重扫 */
} TrackSudokuSolveState;

/* 巡线状态：里程/航向积分、赛段快照与陀螺角速度环内部状态。 */
typedef struct {
    TrackPhase phase;
    TrackFaultReason fault_reason;
    float distance, yaw;
    float lap2_start_m;         /* 进入第 2 圈时的累计里程基准，m */
    float entry, entry_yaw;
    float offset, obstacle_m, goal_m;
    float last_gap, last_action;
    float straight_m;
    float gap_road_yaw;
    uint32_t gap_road_ms;
    uint8_t gap_road_samples;
    /* 原点为断口中点，沿过断路方向为正，车在基准线左侧为正。 */
    float gap_axis_yaw, gap_along_m, gap_left_m;
    uint32_t gap_edge_ms;
    uint8_t gap_edge_samples;
    float gap_guide_yaw;      /* GAP 段当前引导轴向（可由出口横边法向实时刷新；与 gap_axis_yaw 坐标轴分离） */
    uint8_t gap_guide_valid;  /* 1=gap_guide_yaw 有效 */
    float last_curve;           /* 最后一次接受的曲率，1/m（允许单边估计） */
    float last_measured_curve;  /* 最后一次实测曲率，1/m（不含单边估计） */
    float target_rpm;           /* 第一圈巡航转速，rpm；<=0 时回退到 0.55 m/s */
    float target_rpm_lap2;      /* 第二圈巡航转速，rpm；<=0 时沿用 target_rpm */
    uint32_t entered_ms, still_ms, last_road_ms, last_curve_ms;
    uint32_t last_yellow_ms, last_red_ms;
    uint32_t last_zebra_ms, zebra_last_active_ms;
    uint32_t last_ring_ms, last_gap_ms;
    uint16_t last_sequence;
    uint8_t lap, clear_frames, held_element, have_sequence, timing_stop;
    uint8_t yellow_frames, yellow_approach_frames;
    uint8_t red_frames, red_approach_frames;
    uint8_t zebra_frames, zebra_active, zebra_latched;
    uint8_t ring_active, gap_frames;
    uint8_t entry_watch, entry_recover, entry_confirmed;
    float entry_start_yaw, entry_travel_m, entry_k;
    uint8_t entry_braking;
    uint8_t bypass_stage, obs_approach;
    uint8_t degraded, have_curve, have_step_time;
    float yellow_dist_m;        /* 滤波后的黄障距离估计，m */
    float red_dist_m;           /* 滤波后的红障距离估计，m */
    float zebra_last_dist;      /* 最近一次确认斑马线时的里程，m */
    /* 完全过线判定：最后一次可靠远边距离 + 当时的里程，以及过线计数。 */
    float zebra_seen_odom;      /* 最后一次可靠远边观测对应的里程，m */
    float zebra_seen_far_m;     /* 最后一次可靠远边距离，m */
    float zebra_cross_odom;     /* 最近一次完全过线的里程，m */
    uint8_t zebra_seen_valid;   /* 1=有待判定的远边观测 */
    uint8_t zebra_cross_count;  /* 完全过线计数（调试/遥测） */
    /* 第二圈数独区寻板、有序必识 (0->1->2->3) 与陀螺倒车状态。 */
    uint8_t sudoku_zone_active;      /* 1=处于 5 s 低速寻数独或数独状态中（同步 STATUS active_flags） */
    uint8_t sudoku_stage;            /* TrackSudokuStage */
    uint8_t sudoku_tile_mask;        /* 平台层同步的已确认数独块位图 bit0..3 */
    uint8_t sudoku_prev_tile_mask;   /* 上一拍已确认数独块位图，用于识别任意乱序新块确认 */
    uint8_t sudoku_skip_mask;        /* 达到重试上限保护跳过的块位图 bit0..3 */
    uint8_t sudoku_target_tile;      /* 当前目标识别块索引 0..3 */
    uint8_t sudoku_retries;          /* 当前目标块已执行的倒车复扫次数 */
    uint8_t sudoku_target_seen;      /* 1=当前目标块在前进中已见到对应 Tag */
    uint8_t sudoku_road_yaw_valid;   /* 1=已锁存数独区陀螺仪参考航向 */
    uint8_t sudoku_dwell_from_rev;   /* 1=本次短停由倒车触发 */
    uint8_t sudoku_entry_back_done;  /* 1=本次发车首次进入数独区的初始后退已执行/无需执行 */
    float sudoku_zone_entry_odom;    /* 进入数独区时的里程，m */
    float sudoku_zone_until_odom;    /* 兼容保留里程字段，m */
    uint32_t sudoku_zone_entry_ms;   /* 进入数独状态的总起始时间，ms */
    uint32_t sudoku_stage_ms;        /* 当前数独子状态起始时间，ms */
    uint32_t sudoku_target_seen_ms;  /* 最近一次见到当前目标块 Tag 的时间，ms */
    uint32_t sudoku_dwell_end_ms;    /* 上次短停结束时刻，ms */
    float sudoku_road_yaw;           /* 陀螺仪锁存的数独赛道世界航向，rad */
    float sudoku_floor_odom;         /* 允许倒车退回的最小里程下界（不退过第 2 条斑马线），m */
    float sudoku_progress_odom;      /* 最近一次见到任意数独 Tag 或新确认块的里程，m（丢板走满 0.5 m 基准） */
    float sudoku_target_seen_odom;   /* 最近一次见到当前目标块 Tag 的里程，m */
    float sudoku_rev_start_odom;     /* 本次倒车开始时的里程，m */
    float sudoku_entry_back_target_odom; /* 首次进入数独区初始后退的目标里程，m */
    uint8_t sudoku_solve_state;      /* TrackSudokuSolveState：唯一解算校验状态 */
    uint8_t sudoku_clear_req;        /* 1=请求平台层清空视觉 4 块缓存并递增 sudoku_epoch 通知香橙派重扫 */
    uint8_t sudoku_first_board_valid;/* 1=已锁定物理排最前的第 1 块数独地面坐标（与 Tag 0/1 编号无关） */
    uint8_t sudoku_first_tile_id;    /* 物理第 1 块实际对应的 tile 索引 0..3（0xFF=未知） */
    float sudoku_first_board_odom;   /* 物理第 1 块数独近缘在赛道上的绝对里程坐标，m */
    float sudoku_rewind_target_odom; /* 无解重扫需要倒回的起扫目标里程（物理第 1 块前 0.65 m），m */
    /* 黄障回正后的急弯入口缓冲限速状态。 */
    uint8_t yellow_post_active; /* 1=刚出黄障，保持黄障转速稳进后方急弯 */
    float yellow_post_until_odom; /* 缓冲结束里程，m */
    uint32_t yellow_post_entry_ms; /* 进入缓冲时刻，ms */
    /* 断路出口后恢复目标车速的加速上限保持状态（仅 GAP→TRACK 生效，进入其它赛段立即清除）。 */
    uint8_t gap_out_hold_active; /* 1=正在执行出断后的小加速度恢复 */
    float gap_out_hold_until_odom; /* 出断加速限制结束里程，m */
    uint32_t gap_out_hold_entry_ms; /* 出断加速限制起始时刻，ms */
    /* 环岛出环后恢复目标车速的加速上限保持状态（仅 ring_active 清除后的短保持段生效）。 */
    uint8_t ring_out_hold_active; /* 1=正在执行出环后的小加速度恢复 */
    float ring_out_hold_until_odom; /* 出环加速限制结束里程，m */
    uint32_t ring_out_hold_entry_ms; /* 出环加速限制起始时刻，ms */
    /* 黄障道路系 C2 S 曲线绕障状态（相对真实道路中线，左正）。 */
    float bypass_s_m;           /* 进入绕障后的行驶弧长，m */
    float bypass_lat_m;         /* 相对道路中线的横向偏移估计，m（左正，右绕为负） */
    float bypass_hdg_rad;       /* 相对道路切线方向的航向误差，rad（逆时针正） */
    float bypass_road_yaw;      /* 积分得到的道路切线世界航向，rad */

    /* 转向限幅与陀螺角速度直出差速 PWM 状态 */
    TrackCurveParams curve;     /* 槽 0（一圈常态）转向限幅（兼容旧口径） */
    TrackCurveParams curve_slot[TRACK_SLOT_COUNT]; /* 四态独立转向限幅 */
    TrackNavParams nav;         /* 一圈常态：陀螺阻尼 Kd + 航向与横向环全部 15 项 */
    TrackNavParams nav_lap2;    /* 二圈常态：独立陀螺阻尼 Kd + 航向与横向环全部 15 项 */
    TrackRingParams ring;       /* 一圈环岛 RUNNING->OUT 专用 PID 与目标转速参数 */
    TrackRingParams ring_lap2;  /* 二圈环岛 RUNNING->OUT 专用独立 PID 与目标转速参数 */
    TrackLapProfile profile;    /* 第一圈 / 第二圈 / 数独区 / 黄障独立转速与预瞄配置 */
    float curve_pp;             /* 视觉纯跟踪曲率原值，1/m（遥测） */
    float curve_target;         /* 硬限幅后的直通曲率，1/m */
    float curve_cmd;            /* 与 curve_target 一致（无滤波延迟） */
    float curve_track;          /* 近端预瞄点道路几何曲率，1/m（右/左约定同 bit2；速度降档+LQR 回查车轴） */
    float curve_far;            /* 远端预瞄曲率，1/m：仅用于入弯前提前降速，不参与转向几何 */
    uint8_t far_curve_valid;    /* 1=远端预瞄曲率有效（TYPE=1 v3 bit6） */
    float speed_cmd;            /* 本拍巡航线速度 v，m/s */
    float omega_ref;            /* 期望角速度 ω_ref，rad/s */
    float omega_gyro;           /* 本拍实测陀螺角速度，rad/s */
    float omega_cmd;            /* 等效转向角速度（turn_pwm / FF），rad/s（A8 遥测） */
    float turn_pwm;             /* 陀螺角速度环直出差速 PWM（左减右加） */
    float yaw_integral;         /* 陀螺角速度环积分项，PWM */
    float gyro_last;            /* 上一拍陀螺角速度，rad/s */
    float gyro_deriv;           /* 低通滤波后的角加速度 d(gyro)/dt，rad/s² */
    float yaw_kp, yaw_ki;       /* 一圈常态陀螺角速度环增益（命令 9/菜单标度） */
    float yaw_kp_lap2, yaw_ki_lap2; /* 二圈常态陀螺角速度环独立增益 */
    uint32_t sudoku_yaw_kp_x100;    /* 数独区独立角速度环 Kp ×100 */
    uint16_t sudoku_yaw_ki_x100;    /* 数独区独立角速度环 Ki ×100 */
    uint32_t sudoku_gyro_kd_x100;   /* 数独区独立陀螺微分阻尼 Kd ×100 */
    uint8_t sudoku_pid_valid;       /* 1=数独区独立 PID 已配置，进入数独区时替代二圈常态 PID */
    uint8_t yaw_enable;         /* 一圈常态：1=启用陀螺角速度闭环，0=仅用运动学前馈 */
    uint8_t yaw_enable_lap2;    /* 二圈常态：1=启用陀螺角速度闭环，0=仅用运动学前馈 */
    uint8_t curve_slots_valid;  /* 1=四态转向限幅已单独配置 */
    uint8_t nav_lap2_valid;     /* 1=二圈导航参数已单独配置 */
    uint8_t ring_lap2_valid;    /* 1=二圈环岛 PID 已单独配置 */
    uint8_t yaw_lap2_valid;     /* 1=二圈常态角速度环已单独配置 */
    uint8_t gyro_d_init;        /* 1=已有上一拍陀螺读数 */
    uint8_t curve_estimated;    /* 1=当前 last_curve 来自单边补线估计 */
    uint8_t track_curve_valid;  /* 1=最新帧 bit5 置位 */

    /* 延迟对齐因果航向锁外环状态（200 Hz 历史缓冲 + 拍照/收帧双时刻因果锚点） */
    float yaw_hist[TRACK_YAW_HIST_LEN];
    float dist_hist[TRACK_YAW_HIST_LEN];
    float cmd_yaw_hist[TRACK_YAW_HIST_LEN];
    float road_yaw_hist[TRACK_YAW_HIST_LEN];
    float cmd_yaw;              /* 200 Hz 已下发转向曲率积分航向，rad */
    float road_yaw;             /* 200 Hz 车轴处历史几何道路切线积分航向，rad */
    uint8_t hist_idx;
    uint8_t hist_fill;
    /* 曲率-里程历史：用 d_near 前视觉报告的曲率得到“车现在所在点”的曲率，
     * 在弯内强制 v<=sqrt(a_lat/κ)，避免长前瞻包络在连续弯里允许超速。 */
    float curve_hist[TRACK_CURVE_HIST_LEN];
    float curve_dist_hist[TRACK_CURVE_HIST_LEN];
    uint8_t curve_hist_idx;
    uint8_t curve_hist_fill;
    /* 实际视觉帧间隔（用于每帧行程限速）；由新帧到达时刻低通估计。 */
    uint32_t last_vision_frame_ms;
    float vision_frame_dt;
    uint8_t have_vision_frame;
    float anchor_yaw;           /* 最近有效视觉帧拍照时刻的历史航向，rad */
    float anchor_dist;          /* 最近有效视觉帧拍照时刻的历史里程，m */
    float anchor_cmd_yaw;       /* 拍照时刻的历史指令曲率积分航向，rad */
    float anchor_road_yaw;      /* 拍照时刻的历史车轴道路切线航向，rad */
    float anchor_rx_dist;       /* 新视觉帧到达时刻的里程，m */
    float anchor_rx_cmd_yaw;    /* 新视觉帧到达时刻的指令曲率积分航向，rad */
    float heading_err;          /* 当前因果航向锁偏差 = Δψ_ideal - Δyaw，rad */
    uint8_t anchor_valid;       /* 1=航向锁锚点有效 */

    /* 复合道路系状态（视觉 bit0/bit1 + 200 Hz 惯导增量 + 四维速度斜坡） */
    float est_lateral_m;        /* 200 Hz 融合横向偏差，m，左正 */
    float est_heading_rad;      /* 200 Hz 融合航向误差，rad，CCW 正 */
    float v_meas_mps;           /* 滤波后的实测平均线速度，m/s */
    uint32_t last_pose_ms;      /* 最近一次收到 bit0|bit1 道路位姿帧的时间，ms */
    uint8_t est_pose_valid;     /* 1=已有有效道路系位姿融合状态 */
    uint8_t speed_ramp_init;    /* 1=速度斜坡已初始化 */

    /* 独立环岛失效保护状态（不依赖全局 TRACK_VISION_LOST_STOP_MS，不串入普通断路盲走） */
    uint8_t ring_fs_armed;            /* 1=已进入环岛保护域（220 ms 后 ring_active 清除仍保持直到实测恢复） */
    uint8_t ring_failsafe;            /* 0=正常，1=预降速警告，2=失效制动锁存（清旧转向，车速斜坡刹停；停稳后可受控回正自救） */
    uint8_t ring_fs_recovery_frames;  /* 连续收到实测非估计道路新帧数 */
    uint8_t ring_fs_recover_stage;    /* 0=未启动/刹停静止，1=视觉引导低速回正，2=原地首向找线，3=原地反向找线，4=自救耗尽锁停 */
    uint8_t ring_fs_hint_used;        /* 1=本次失效已执行过估计引导回正或由估计超时触发，禁止估计帧无限重触发爬行 */
    int8_t  ring_last_turn_sign;      /* 末次有效环岛转向符号 (+1左转, -1右转)，决定原地找线首扫方向 */
    uint32_t ring_last_measured_ms;   /* 最后一次实测道路帧采集时刻，ms */
    uint32_t ring_last_valid_cmd_ms;  /* 最后一次有效命令（含受限估计）采集时刻，ms */
    uint32_t ring_fs_stop_ms;         /* 失效完全刹停时刻，ms */
    uint32_t ring_fs_recover_ms;      /* 回正自救启动时刻，ms */
    uint32_t ring_fs_hint_ms;         /* 失效期间最新估计回正引导接收时刻，ms */
    float ring_last_measured_odom;    /* 最后一次实测道路帧里程，m */
    float ring_last_valid_cmd_odom;   /* 最后一次有效命令里程，m */
    float ring_fs_recover_yaw0;       /* 回正自救起始航向，rad */
    float ring_fs_recover_odom0;      /* 回正自救起始里程，m */
    float ring_fs_hint_curve;         /* 失效期间最新估计回正引导曲率（DRIFT_RECOVER/单边），1/m */

    /* 200 Hz 陀螺仪 + 里程计前瞻视觉丢失预测器状态（回旋线 + 环岛出环切线 + 恢复对齐） */
    float pred_k_meas;                /* 近期实测道路曲率低通估计，1/m */
    float pred_k_gyro;                /* 实测陀螺物理曲率 ω_gyro / v_meas 低通值，1/m */
    float pred_dk_ds;                 /* 近期曲率沿程斜率 dκ/ds（回旋线项），1/m² */
    float pred_k_ring;                /* 环岛内实测/陀螺融合圆弧曲率估计，1/m */
    float ring_entry_yaw;             /* 进入本次环岛保护域时的起始陀螺航向，rad */
    float ring_accum_yaw;             /* 本次环岛内沿环岛同向累计转角，rad */
    uint8_t pred_k_init;              /* 1=已完成首次实测曲率初始化 */
    uint8_t ring_yaw_valid;           /* 1=已锁存本次环岛起始航向 */
    uint8_t vis_pred_active;          /* 1=当前处于陀螺+回旋线前瞻预测续行 */
    uint8_t vis_pred_mode;            /* 0=关闭，1=直/缓弯航向锁，2=急弯/S弯回旋线，3=环岛圆弧/出环切线 */
    uint32_t vis_pred_start_ms;       /* 本次视觉丢失前瞻预测起始时刻，ms */
    float vis_pred_start_dist;        /* 本次视觉丢失前瞻预测起始里程，m */
    float vis_pred_k0;                /* 预测起始融合曲率 κ0，1/m */
    float vis_pred_dk_ds;             /* 预测起始曲率斜率 dκ/ds，1/m² */
    float vis_pred_ref_yaw;           /* 200 Hz 积分得到的预测目标航向 ψ_ref，rad */
    float vis_pred_kappa;             /* 当前拍预测输出曲率 κ_pred，1/m */
    float vis_pred_turn_accum;        /* 非环岛弯道预测期间累计同向转角，rad */
    uint32_t recover_boost_until_ms;  /* 视觉恢复后的低速强转向对齐窗口截止时刻，ms */

    /* 全局视觉丢失/断联安全制动与原地找线自救状态（覆盖普通弯道/直道与香橙派断流，彻底杜绝横冲直撞） */
    float last_measured_odom;         /* 最近一次实测道路帧对应的累计里程，m */
    uint32_t last_rx_ms;              /* 最近一次收到香橙派任意有效帧 (o!=NULL) 的时刻，ms */
    uint8_t vis_fs_state;             /* 0=正常/预测中，1=预降速，2=主动刹停与安全原地找线/待命 */
    uint8_t vis_fs_recover_stage;     /* 0=刹停/静止，1=视觉引导低速回正，2=原地首向找线，3=原地反向找线，4=停稳待命 */
    uint8_t vis_fs_recovery_frames;   /* 连续收到实测道路新帧计数（满 2 帧平滑恢复巡航） */
    uint8_t vis_fs_hint_used;         /* 1=本次失效已用过估计引导或由估计超时触发，防止估计帧无限循环前爬 */
    int8_t  vis_last_turn_sign;       /* 失明前最近确认弯道方向 (+1左, -1右, 0直) */
    uint32_t vis_fs_stop_ms;          /* 完全刹停时刻，ms */
    uint32_t vis_fs_recover_ms;       /* 原地找线启动时刻，ms */
    uint32_t vis_fs_hint_ms;          /* 最新估计回正引导时刻，ms */
    float vis_fs_recover_yaw0;        /* 原地找线起始航向，rad */
    float vis_fs_recover_odom0;       /* 原地找线起始里程，m */
    float vis_fs_hint_curve;          /* 最新估计回正引导曲率，1/m */
} TrackState;

/* 巡线输出：解耦模式（target_rpm + turn_pwm）与运动学等效左右轮 rpm。 */
typedef struct {
    float rpm[2];       /* 运动学等效左右轮目标 rpm（兼容仿真/参考显示） */
    float target_rpm;   /* 解耦纵向：平均速度环目标转速，rpm */
    float turn_pwm;     /* 解耦横向：陀螺角速度环直出差速 PWM（左减右加） */
} TrackDrive;

void Track_Start(TrackState *r);
void Track_StartWithRpm(TrackState *r, float target_rpm);
void Track_StartAtLap(TrackState *r, float target_rpm, uint8_t start_lap);
void Track_SetLapRpms(TrackState *r, float lap1_rpm, float lap2_rpm);

static inline void Track_CurveDefaults(TrackCurveParams *p)
{
    if (!p) return;
    p->tau_straight_ms = TRACK_CURVE_TAU_STRAIGHT_MS;
    p->tau_medium_ms = TRACK_CURVE_TAU_MEDIUM_MS;
    p->tau_sharp_ms = TRACK_CURVE_TAU_SHARP_MS;
    p->kappa1_milli = TRACK_CURVE_KAPPA1_MILLI;
    p->kappa2_milli = TRACK_CURVE_KAPPA2_MILLI;
    p->rate_milli = TRACK_CURVE_RATE_MILLI;
    p->curve_limit_milli = TRACK_CURVE_LIMIT_MILLI;
    p->omega_limit_milli = TRACK_YAW_COMMAND_LIMIT_MILLI;
}

void Track_SetCurveParams(TrackState *r, const TrackCurveParams *p);
void Track_SetCurveSlots(TrackState *r, const TrackCurveParams slots[TRACK_SLOT_COUNT]);

static inline void Track_NavDefaults(TrackNavParams *p)
{
    if (!p) return;
    p->stanley_enable = (uint8_t)(TRACK_STANLEY_NAV_ENABLE ? 1U : 0U);
    p->vision_lag_ms = (uint8_t)TRACK_VISION_FIXED_LAG_MS;
    p->gyro_kd_x100 = (uint32_t)(TRACK_GYRO_KD_PWM * 100.0f + 0.5f);
    p->k_psi_x100 = (uint32_t)(TRACK_STANLEY_K_PSI * 100.0f + 0.5f);
    p->k_y_x100 = (uint16_t)(TRACK_STANLEY_K_Y * 100.0f + 0.5f);
    p->ff_gain_x100 = (uint16_t)(TRACK_STANLEY_FF_GAIN * 100.0f + 0.5f);
    p->vis_alpha_x100 = (uint16_t)(TRACK_STANLEY_VIS_ALPHA * 100.0f + 0.5f);
    p->v0_x100 = (uint16_t)(TRACK_STANLEY_V0_MPS * 100.0f + 0.5f);
    p->ay_max_x100 = (uint16_t)(TRACK_LAT_ACCEL_DEFAULT_MPS2 * 100.0f + 0.5f);
    p->heading_kp_x100 = (uint32_t)(TRACK_HEADING_KP * 100.0f + 0.5f);
    p->gentle_speed_x100 = (uint16_t)(TRACK_GENTLE_SPEED_DEFAULT_MPS * 100.0f + 0.5f);
    p->sharp_speed_x100 = (uint16_t)(TRACK_SHARP_SPEED_DEFAULT_MPS * 100.0f + 0.5f);
    p->gentle_thresh_x100 = TRACK_BAND_GENTLE_DEFAULT_X100;
    p->sharp_thresh_x100 = TRACK_BAND_SHARP_DEFAULT_X100;
    p->curve_slow_enable = 1U;
    p->err_slow_pct = 100U;
    p->curve_min_outer_rpm = TRACK_CORNER_MIN_OUTER_RPM;
    p->curve_max_outer_rpm = TRACK_CORNER_MAX_OUTER_RPM;
    p->pure_stanley_enable = (uint8_t)(TRACK_PURE_STANLEY_ENABLE ? 1U : 0U);
    p->reserved[0] = 0U;
    p->reserved[1] = 0U;
    p->reserved[2] = 0U;
    p->reserved[3] = 0U;
    p->reserved[4] = 0U;
}

void Track_SetNavParams(TrackState *r, const TrackNavParams *p);
void Track_SetNavParamsLap2(TrackState *r, const TrackNavParams *p);
void Track_SetYawLap2(TrackState *r, uint8_t enable, float kp, float ki);

static inline void Track_RingDefaults(TrackRingParams *p)
{
    if (!p) return;
    p->rpm = TRACK_RING_DEFAULT_RPM;
    p->yaw_kp_x100 = (uint32_t)(TRACK_YAW_KP * 100.0f + 0.5f);
    p->yaw_ki_x100 = (uint16_t)(TRACK_YAW_KI * 100.0f + 0.5f);
    p->gyro_kd_x100 = (uint32_t)(TRACK_GYRO_KD_PWM * 100.0f + 0.5f);
    p->k_psi_x100 = (uint32_t)(TRACK_STANLEY_K_PSI * 100.0f + 0.5f);
    p->k_y_x100 = (uint16_t)(TRACK_STANLEY_K_Y * 100.0f + 0.5f);
    p->rpm_lap2 = TRACK_RING_LAP2_DEFAULT_RPM;
}

static inline void Track_LapDefaults(TrackLapProfile *p)
{
    if (!p) return;
    p->lap1_rpm = TRACK_DEFAULT_RPM;
    p->lap1_lookahead_px = TRACK_LAP1_LOOKAHEAD_DEFAULT_PX;
    p->lap1_ring_rpm = TRACK_RING_DEFAULT_RPM;
    p->lap1_ring_lookahead_px = TRACK_LAP1_RING_LOOKAHEAD_PX;
    p->lap2_rpm = TRACK_DEFAULT_LAP2_RPM;
    p->lap2_lookahead_px = TRACK_LAP2_LOOKAHEAD_DEFAULT_PX;
    p->lap2_ring_rpm = TRACK_RING_LAP2_DEFAULT_RPM;
    p->lap2_ring_lookahead_px = TRACK_LAP2_RING_LOOKAHEAD_PX;
    p->sudoku_rpm = TRACK_SUDOKU_SPEED_RPM;
    p->sudoku_lookahead_px = TRACK_SUDOKU_LOOKAHEAD_PX;
    p->sudoku_entry_back_cm = TRACK_SUDOKU_ENTRY_BACK_DEFAULT_CM;
    p->yellow_rpm = TRACK_YELLOW_DEFAULT_RPM;
    p->yellow_offset_cm = TRACK_YELLOW_OFFSET_DEFAULT_CM;
    p->gap_rpm = TRACK_GAP_DEFAULT_RPM;
    p->gap_out_accel_x100 = TRACK_GAP_OUT_ACCEL_DEFAULT_X100;
    p->ring_out_accel_x100 = TRACK_RING_OUT_ACCEL_DEFAULT_X100;
    p->diff_out_pct = TRACK_DIFF_DEFAULT_PCT;
    p->diff_in_pct = TRACK_DIFF_DEFAULT_PCT;
}

/* 黄障偏移越界（含旧记录/未初始化 0）时回退默认 23 cm；菜单编辑请另行夹紧到上下限。 */
static inline uint16_t Track_ClampYellowOffsetCm(uint16_t cm)
{
    if (cm < TRACK_YELLOW_OFFSET_MIN_CM || cm > TRACK_YELLOW_OFFSET_MAX_CM)
        return (uint16_t)TRACK_YELLOW_OFFSET_DEFAULT_CM;
    return cm;
}

/* 出断加速上限越界/未按 0.10 步进（含旧记录/未初始化 0）时回退默认 0.60 m/s²；菜单编辑另行夹紧。 */
static inline uint16_t Track_ClampGapOutAccelX100(uint16_t acc)
{
    if (acc < TRACK_GAP_OUT_ACCEL_MIN_X100 || acc > TRACK_GAP_OUT_ACCEL_MAX_X100 ||
        (acc % TRACK_GAP_OUT_ACCEL_STEP_X100) != 0U)
        return (uint16_t)TRACK_GAP_OUT_ACCEL_DEFAULT_X100;
    return acc;
}

/* 出环加速上限越界/未按 0.10 步进（含旧记录/未初始化 0）时回退默认 0.60 m/s²；菜单编辑另行夹紧。 */
static inline uint16_t Track_ClampRingOutAccelX100(uint16_t acc)
{
    if (acc < TRACK_RING_OUT_ACCEL_MIN_X100 || acc > TRACK_RING_OUT_ACCEL_MAX_X100 ||
        (acc % TRACK_RING_OUT_ACCEL_STEP_X100) != 0U)
        return (uint16_t)TRACK_RING_OUT_ACCEL_DEFAULT_X100;
    return acc;
}

/* 首次进入数独区初始后退距离夹紧到 0..100 cm、5 cm 步进（0 合法表示不后退）。 */
static inline uint16_t Track_ClampSudokuEntryBackCm(uint16_t cm)
{
    if (cm > TRACK_SUDOKU_ENTRY_BACK_MAX_CM) cm = (uint16_t)TRACK_SUDOKU_ENTRY_BACK_MAX_CM;
    return (uint16_t)((cm / TRACK_SUDOKU_ENTRY_BACK_STEP_CM) * TRACK_SUDOKU_ENTRY_BACK_STEP_CM);
}

void Track_SetRingParams(TrackState *r, const TrackRingParams *p);
void Track_SetRingParamsLap2(TrackState *r, const TrackRingParams *p);
void Track_SetSudokuPid(TrackState *r, uint32_t yaw_kp_x100, uint16_t yaw_ki_x100, uint32_t gyro_kd_x100);
void Track_SetLapProfile(TrackState *r, const TrackLapProfile *p);
void Track_SetSudokuTiles(TrackState *r, uint8_t tile_mask);
void Track_SetSudokuSolveState(TrackState *r, uint8_t solve_state);
uint8_t Track_ActiveSlot(const TrackState *r);
uint8_t Track_ActiveYawEnable(const TrackState *r);
uint16_t Track_ClampLookaheadPx(uint16_t px, uint16_t max_px);
float Track_ClampRpm(float target_rpm);

TrackDrive Track_Step(TrackState *r, const CarVisionObservation *o, float left_m, float right_m, float dt, float gyro, uint8_t gyro_ok, uint8_t stationary, uint32_t now_ms);
TrackDrive Track_BenchStep(TrackState *r, float v, float curvature, float gyro, uint8_t gyro_ok, float dt);

#endif
