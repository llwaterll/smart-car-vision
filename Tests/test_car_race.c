#include "Track_Fsm.h"
#include "Sudoku.h"
#include "Proto_Bluetooth.h"
#include "Task_Fsm.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

/* 曲率滤波已删除：曲率零延迟硬限幅直通，仅保留 200 ms 长期失线安全衰减。 */
static void set_floor_low(TrackState *r)
{
    TrackNavParams n;
    Track_NavDefaults(&n);
    n.curve_min_outer_rpm = 100U;
    Track_SetNavParams(r, &n);
}

static void curve_direct_and_lost_decay(void)
{
    TrackState r;
    CarVisionObservation o = {0};
    TrackDrive cmd;
    unsigned i;

    o.valid_mask = VISION_CURVATURE_VALID;
    o.confidence = 0.9f;
    o.element = VISION_ELEMENT_NONE;

    /* 首帧与跳变均零延迟直通，不再有 80 ms 低通拖滞。 */
    Track_Start(&r);
    set_floor_low(&r);
    o.curvature_inv_m = 0.0f; o.sequence = 1;
    (void)Track_Step(&r, &o, 0, 0, 0.005f, 0, 0, 1, 0);
    assert(fabsf(r.curve_cmd) < 1e-6f);

    o.curvature_inv_m = 2.5f; ++o.sequence;
    (void)Track_Step(&r, &o, 0, 0, 0.005f, 0, 0, 1, 5);
    assert(fabsf(r.curve_cmd - 2.5f) < 1e-6f);

    o.curvature_inv_m = -3.0f; ++o.sequence;
    (void)Track_Step(&r, &o, 0, 0, 0.005f, 0, 0, 1, 10);
    assert(fabsf(r.curve_cmd + 3.0f) < 1e-6f);

    /* 超限曲率按 curve_limit_inv_m 硬限幅。 */
    o.curvature_inv_m = 50.0f; ++o.sequence;
    (void)Track_Step(&r, &o, 0, 0, 0.005f, 0, 0, 1, 15);
    assert(fabsf(r.curve_cmd - TRACK_CURVE_LIMIT_INV_M) < 1e-5f);

    /* 丢失曲率回传（o=NULL）：保持原有曲率；超过 120 ms 降到保底爬行速度；
     * 超 200 ms 释放旧航向锚点，来新有效帧立即恢复。 */
    Track_Start(&r);
    set_floor_low(&r);
    o.valid_mask = VISION_CURVATURE_VALID;
    o.confidence = 1.0f;
    o.curvature_inv_m = 3.0f; ++o.sequence;
    (void)Track_Step(&r, &o, 0, 0, 0.005f, 0, 0, 1, 0);
    assert(r.anchor_valid == 1U && fabsf(r.curve_cmd - 3.0f) < 1e-4f);
    for (i = 0; i < 39U; i++) (void)Track_Step(&r, NULL, 0, 0, 0.005f, 0, 0, 1, 5U + i * 5U);
    assert(fabsf(r.curve_cmd - 3.0f) < 1e-4f && r.anchor_valid == 1U && r.degraded == 1U);
    for (; i < 400U; i++) cmd = Track_Step(&r, NULL, 0, 0, 0.005f, 0, 0, 1, 5U + i * 5U);
    assert(fabsf(r.curve_cmd - 3.0f) < 1e-4f && r.degraded == 1U && r.anchor_valid == 0U);
    {
        float curved_v = 0.55f / (1.0f + TRACK_CURVE_SLOW_GAIN * (3.0f - TRACK_CURVE_SLOW_START_INV_M));
        float expected_v = fminf(curved_v, TRACK_HOLD_SPEED_MPS);
        assert(fabsf(r.speed_cmd - expected_v) < 0.01f);
        assert(fabsf(cmd.target_rpm - TRACK_MPS_TO_RPM(expected_v)) < 0.5f);
    }
    o.curvature_inv_m = -2.0f; ++o.sequence;
    (void)Track_Step(&r, &o, 0, 0, 0.005f, 0, 0, 1, 2005U);
    assert(fabsf(r.curve_cmd + 2.0f) < 1e-4f && r.anchor_valid == 1U && r.degraded == 0U);

    /* 收到有效帧但曲率有效位被清零（valid_mask=0）：保持原有曲率不变。 */
    o.valid_mask = 0U; o.curvature_inv_m = 0.0f;
    for (i = 0; i < 100U; i++)
    {
        ++o.sequence;
        (void)Track_Step(&r, &o, 0, 0, 0.005f, 0, 0, 1, 2010U + i * 5U);
    }
    assert(fabsf(r.curve_cmd + 2.0f) < 1e-4f && r.degraded == 1U);

    /* 持续仅收到单边估计（bit4）：7000 ms 内持续跟踪且不回零，不刷新 last_road_ms，随后丢帧仍保持。 */
    Track_Start(&r);
    set_floor_low(&r);
    o.valid_mask = VISION_CURVATURE_VALID;
    o.curvature_inv_m = 0.0f; ++o.sequence;
    (void)Track_Step(&r, &o, 0, 0, 0.005f, 0, 0, 1, 1000);
    o.valid_mask = VISION_CURVATURE_VALID | VISION_CURVATURE_ESTIMATED;
    o.curvature_inv_m = 4.0f;
    for (i = 0; i < 1000U; i++)
    {
        ++o.sequence;
        (void)Track_Step(&r, &o, 0, 0, 0.005f, 0, 0, 1, 1005U + i * 5U);
    }
    assert(fabsf(r.last_curve - 4.0f) < 1e-4f && fabsf(r.curve_cmd - 4.0f) < 1e-4f);
    assert(r.last_road_ms == 1000U);
    o.curvature_inv_m = -2.5f;
    for (; i < 1400U; i++)
    {
        ++o.sequence;
        (void)Track_Step(&r, &o, 0, 0, 0.005f, 0, 0, 1, 1005U + i * 5U);
    }
    assert(fabsf(r.last_curve + 2.5f) < 1e-4f && fabsf(r.curve_cmd + 2.5f) < 1e-4f);
    for (i = 0; i < 120U; i++)
    {
        (void)Track_Step(&r, NULL, 0, 0, 0.005f, 0, 0, 1, 8005U + i * 5U);
    }
    assert(fabsf(r.last_curve + 2.5f) < 1e-4f && fabsf(r.curve_cmd + 2.5f) < 1e-4f);

    /* 上电延迟后首帧仅单边估计：正常接收，不误清零。 */
    Track_Start(&r);
    set_floor_low(&r);
    o.valid_mask = VISION_CURVATURE_VALID | VISION_CURVATURE_ESTIMATED;
    o.curvature_inv_m = 2.0f; ++o.sequence;
    (void)Track_Step(&r, &o, 0, 0, 0.005f, 0, 0, 1, 5000);
    assert(r.last_road_ms == 5000U && fabsf(r.last_curve - 2.0f) < 1e-4f);
}

/* 陀螺角速度环直出差速 PWM：运动学前馈、符号、限幅/抗饱和、S 弯清积分、微分阻尼、低速旁路。 */
static void gyro_direct_pwm_loop(void)
{
    TrackState r;
    CarVisionObservation o = {0};
    TrackDrive cmd;
    float pwm_steady, pwm_spike;
    unsigned i;

    o.valid_mask = VISION_CURVATURE_VALID;
    o.confidence = 1.0f;
    o.element = VISION_ELEMENT_NONE;

    /* 陀螺失效：完全回退到运动学前馈 FF·ω_ref，积分清零。 */
    Track_Start(&r);
    o.curvature_inv_m = 2.0f; o.sequence = 1;
    cmd = Track_Step(&r, &o, 0, 0, 0.005f, 3.0f, 0, 1, 0);
    assert(fabsf(cmd.turn_pwm - TRACK_GYRO_FF_PWM * r.omega_ref) < 0.1f);
    assert(fabsf(r.omega_cmd - r.omega_ref) < 1e-4f);
    assert(r.yaw_integral == 0.0f);

    /* 符号：期望 0、陀螺 +1 rad/s（逆时针扰动）-> 负差速 PWM 立即纠偏。 */
    Track_Start(&r);
    o.curvature_inv_m = 0.0f; ++o.sequence;
    cmd = Track_Step(&r, &o, 0, 0, 0.005f, 1.0f, 1, 1, 0);
    assert(cmd.turn_pwm < -100.0f && r.omega_cmd < 0.0f && r.omega_gyro > 0.999f);

    /* 持续正误差（模拟 25 Hz 持续收到有效曲率）：差速 PWM 大于纯前馈且受限幅约束。 */
    Track_Start(&r);
    o.curvature_inv_m = 2.0f; ++o.sequence;
    cmd = Track_Step(&r, &o, 0, 0, 0.005f, 0.0f, 1, 1, 0);
    for (i = 0; i < 200U; i++)
    {
        if (i % 8U == 0U) ++o.sequence;
        cmd = Track_Step(&r, &o, 0, 0, 0.005f, 0.0f, 1, 1, 5U + i * 5U);
    }
    assert(cmd.turn_pwm > TRACK_GYRO_FF_PWM * r.omega_ref);
    assert(cmd.turn_pwm <= TRACK_GYRO_PWM_LIMIT + 1e-3f);
    assert(fabsf(r.yaw_integral) <= TRACK_GYRO_I_LIMIT_PWM + 1e-3f);

    /* S 弯换向清积分：左弯累积正积分后立刻切右弯，旧正积分清零不拖尾。 */
    assert(r.yaw_integral > 50.0f);
    o.curvature_inv_m = -2.0f; ++o.sequence;
    cmd = Track_Step(&r, &o, 0, 0, 0.005f, 0.0f, 1, 1, 1050);
    assert(r.yaw_integral <= 0.0f && cmd.turn_pwm < 0.0f);

    /* 陀螺测量微分阻尼：突然正向甩尾（0 -> 2 rad/s）比稳态 2 rad/s 产生更强反向阻尼。 */
    Track_Start(&r);
    o.curvature_inv_m = 0.0f; ++o.sequence;
    (void)Track_Step(&r, &o, 0, 0, 0.005f, 2.0f, 1, 1, 0);
    cmd = Track_Step(&r, &o, 0, 0, 0.005f, 2.0f, 1, 1, 5);
    pwm_steady = cmd.turn_pwm;

    Track_Start(&r);
    (void)Track_Step(&r, &o, 0, 0, 0.005f, 0.0f, 1, 1, 0);
    cmd = Track_Step(&r, &o, 0, 0, 0.005f, 2.0f, 1, 1, 5);
    pwm_spike = cmd.turn_pwm;
    assert(pwm_spike < pwm_steady - 50.0f);

    /* 低速旁路：20 rpm ≈ 0.068 m/s < 0.12 m/s，仅用运动学前馈，积分清零。 */
    Track_StartWithRpm(&r, (float)TRACK_MIN_RPM);
    o.curvature_inv_m = 5.0f; ++o.sequence;
    cmd = Track_Step(&r, &o, 0, 0, 0.005f, 1.0f, 1, 1, 0);
    assert(fabsf(cmd.turn_pwm - TRACK_GYRO_FF_PWM * r.omega_ref) < 0.1f);
    assert(r.yaw_integral == 0.0f);
}

/* 角速度台架：手动曲率直出差速 PWM，限幅菜单生效。 */
static void gyro_bench_step(void)
{
    TrackState r;
    TrackDrive cmd;

    Track_Start(&r);
    r.yaw_kp = 4.5f;
    r.yaw_ki = 1.5f;
    r.yaw_enable = 1U;

    cmd = Track_BenchStep(&r, 0.5f, 1.0f, 0.0f, 1, 0.005f);
    assert(fabsf(r.curve_cmd - 1.0f) < 1e-6f);
    assert(fabsf(r.omega_ref - 0.5f) < 1e-5f);
    assert(cmd.turn_pwm > TRACK_GYRO_FF_PWM * 0.5f);
    assert(r.omega_cmd > r.omega_ref);
    assert(cmd.rpm[0] > 0.0f && cmd.rpm[1] > cmd.rpm[0]);

    /* 陀螺失效：回退前馈，积分清零。 */
    cmd = Track_BenchStep(&r, 0.5f, 1.0f, 1.0f, 0, 0.005f);
    assert(fabsf(r.omega_cmd - r.omega_ref) < 1e-4f && r.yaw_integral == 0.0f);

    /* 曲率硬限幅默认 15 /m。 */
    cmd = Track_BenchStep(&r, 0.5f, 50.0f, 0.0f, 0, 0.005f);
    assert(fabsf(r.curve_cmd - 15.0f) < 1e-6f);

    /* 菜单限幅生效：曲率 5 /m、总角速度 2 rad/s。 */
    Track_Start(&r);
    r.curve.curve_limit_milli = 5000U;
    r.curve.omega_limit_milli = 2000U;
    cmd = Track_BenchStep(&r, 0.5f, 50.0f, 0.0f, 0, 0.005f);
    assert(fabsf(r.curve_cmd - 5.0f) < 1e-6f);
    assert(fabsf(r.omega_ref - 2.0f) < 1e-6f);

    /* 非法限幅回退默认。 */
    {
        TrackCurveParams p;
        Track_CurveDefaults(&p);
        p.curve_limit_milli = 999U;
        Track_SetCurveParams(&r, &p);
        assert(r.curve.curve_limit_milli == TRACK_CURVE_LIMIT_MILLI);
        assert(r.curve.omega_limit_milli == TRACK_YAW_COMMAND_LIMIT_MILLI);
    }
}

/* 延迟对齐航向锁外环：直道抗万向轮甩尾、高速稳态圆弯零滞后、弯道防内切过冲、历史队列延迟对齐。 */
static void heading_lock_delay_compensation(void)
{
    TrackState r;
    CarVisionObservation o = {0};
    TrackDrive cmd;
    unsigned i;

    o.valid_mask = VISION_CURVATURE_VALID;
    o.confidence = 1.0f;
    o.element = VISION_ELEMENT_NONE;

    /* 1. 直道帧间万向轮甩尾（κ=0）：即使无新视觉帧，陀螺偏出后 200 Hz 外环立刻反向拉回。 */
    Track_StartWithRpm(&r, 300.0f);
    o.curvature_inv_m = 0.0f;
    o.processing_age_ms = 0U;
    o.sequence = 1U;
    (void)Track_Step(&r, &o, 0.005f, 0.005f, 0.005f, 0.0f, 1, 0, 0);
    assert(r.anchor_valid && fabsf(r.heading_err) < 1e-4f);

    /* 连续 5 拍无新帧且陀螺左甩 +4 rad/s（共左偏 ~0.10 rad）-> heading_err < 0 且 ω_ref < 0。 */
    for (i = 0; i < 5U; i++)
    {
        cmd = Track_Step(&r, NULL, 0.005f, 0.005f, 0.005f, 4.0f, 1, 0, 5U + i * 5U);
    }
    assert(r.heading_err < -0.05f);
    assert(r.omega_ref < -0.20f);
    assert(cmd.turn_pwm < -200.0f);

    /* 2. 高速稳态圆弯（450 RPM, κ=2.0 /m）：沿理想圆弧行驶时 Δyaw == κ·Δs，航向锁零稳态滞后。 */
    Track_StartWithRpm(&r, 450.0f);
    {
        TrackNavParams np;
        float v = TRACK_RPM_TO_MPS(450.0f);
        float k = 2.0f;
        float omega = v * k;
        float dl = (v - 0.5f * TRACK_WIDTH_M * omega) * 0.005f;
        float dr = (v + 0.5f * TRACK_WIDTH_M * omega) * 0.005f;

        /* 本节只验证航向锁；关闭曲率降速，避免抓地上限改变 450 rpm 稳态工况。 */
        Track_NavDefaults(&np);
        np.curve_slow_enable = 0U;
        Track_SetNavParams(&r, &np);

        o.curvature_inv_m = k;
        o.processing_age_ms = 15U; /* 15 ms 处理 + 15 ms 固定 = 30 ms（6 拍） */
        for (i = 0; i < 40U; i++)
        {
            const CarVisionObservation *frame = NULL;
            if (i % 8U == 0U) { ++o.sequence; frame = &o; }
            (void)Track_Step(&r, frame, dl, dr, 0.005f, omega, 1, 0, i * 5U);
        }
        assert(r.anchor_valid);
        assert(fabsf(r.heading_err) < 0.02f);
        assert(fabsf(r.omega_ref - omega) < 0.10f);

        /* 3. 弯中突发内切过冲（实际角速度跳到 2×omega）：外环立刻给出负修正抑制内切。 */
        for (i = 0; i < 4U; i++)
        {
            (void)Track_Step(&r, NULL, dl, dr, 0.005f, 2.0f * omega, 1, 0, 200U + i * 5U);
        }
        assert(r.heading_err < -0.02f);
        assert(r.omega_ref < omega - 0.08f);
    }

    /* 4. 延迟队列回查验证：age_ms=15 (+15=30 ms=6 拍) 时，anchor_yaw 显著早于当前 yaw。 */
    Track_StartWithRpm(&r, 300.0f);
    for (i = 0; i < 12U; i++)
    {
        (void)Track_Step(&r, NULL, 0.005f, 0.005f, 0.005f, 2.0f, 1, 0, i * 5U);
    }
    o.curvature_inv_m = 0.0f;
    o.processing_age_ms = 15U;
    ++o.sequence;
    (void)Track_Step(&r, &o, 0.005f, 0.005f, 0.005f, 2.0f, 1, 0, 60U);
    /* 6 拍 × 5 ms × 2 rad/s × 0.85 ≈ 0.051 rad，anchor_yaw 必须比当前 yaw 小 ~0.05 rad。 */
    assert(r.yaw - r.anchor_yaw > 0.04f && r.yaw - r.anchor_yaw < 0.07f);
}

/* 连续曲率限速，弯内角速度与速度之比仍等于几何曲率。 */
static void sharp_curve_adaptive_braking(void)
{
    TrackState r;
    CarVisionObservation o = {0};
    unsigned i;
    float straight_v, k4_v;

    Track_StartWithRpm(&r, 600.0f);
    set_floor_low(&r);
    o.valid_mask = VISION_CURVATURE_VALID | VISION_TRACK_CURVATURE_VALID;
    o.confidence = 1.0f;
    o.element = VISION_ELEMENT_NONE;
    o.curvature_inv_m = 0.0f;
    o.track_curvature_inv_m = 0.0f;
    o.sequence = 1;
    (void)Track_Step(&r, &o, 0, 0, 0.005f, 0, 0, 0, 0);
    straight_v = r.speed_cmd;
    assert(straight_v > 2.0f && straight_v < 2.05f);

    /* 默认侧向加速度 4.50 m/s²，κ=1.0 时允许 2.12 m/s，保持 600 rpm。 */
    o.curvature_inv_m = o.track_curvature_inv_m = 1.0f;
    r.vision_frame_dt = 0.02f; r.have_vision_frame = 1U; r.last_vision_frame_ms = 195U;
    for (i = 0U; i < 30U; ++i)
    {
        ++o.sequence;
        (void)Track_Step(&r, &o, 0, 0, 0.005f, 0, 0, 0, 200U + i * 5U);
    }
    assert(fabsf(r.speed_cmd - straight_v) < 0.01f);

    /* κ=4.0 时限速 sqrt(4.5/4)=1.061 m/s。 */
    r.vision_frame_dt = 0.02f; r.have_vision_frame = 1U; r.last_vision_frame_ms = 395U;
    o.curvature_inv_m = o.track_curvature_inv_m = 4.0f;
    for (i = 0U; i < 80U; ++i)
    {
        ++o.sequence;
        (void)Track_Step(&r, &o, 0, 0, 0.005f, 0, 0, 0, 400U + i * 5U);
    }
    k4_v = r.speed_cmd;
    assert(k4_v > 1.05f && k4_v < 1.07f && k4_v < straight_v);
    assert(fabsf((r.omega_ref / k4_v) - 4.0f) < 0.10f);
}


/* MPC 直通模式（只有 bit2 曲率，没有 bit0/bit1/bit5）按三档限速提前降速：
 * 直道 |κ|<0.50 用圈速；缓弯 0.50≤|κ|<1.20 用 gentle_speed；急弯 ≥1.20 用 sharp_speed。
 * 近端进入 0.80 m 窗口直接压到所在档速度；远端只提前降速，不提前打角。 */
static void mpc_curvature_only_corner_slowdown(void)
{
    TrackState r;
    TrackNavParams np;
    CarVisionObservation o = {0};
    unsigned i;

    Track_StartWithRpm(&r, 520.0f);
    Track_NavDefaults(&np);
    np.curve_min_outer_rpm = 500U;
    np.curve_max_outer_rpm = 650U;
    np.ay_max_x100 = 1000U; /* a_lat_limit=10.0 m/s² */
    Track_SetNavParams(&r, &np);
    r.vision_frame_dt = 0.02f; r.have_vision_frame = 1U; r.last_vision_frame_ms = 95U;

    o.valid_mask = VISION_CURVATURE_VALID;   /* MPC：有意不发位姿/赛道曲率 */
    o.confidence = 1.0f;
    o.element = VISION_ELEMENT_NONE;
    o.curvature_inv_m = 0.0f;
    o.sequence = 1U;
    for (i = 0U; i < 8U; ++i)
    {
        o.received_ms = 5U + i * 5U;
        ++o.sequence;
        (void)Track_Step(&r, &o, 0.0f, 0.0f, 0.005f, 0.0f, 1U, 0U, 5U + i * 5U);
    }

    /* 前方 κ=4.0：连续限速 sqrt(10/4)=1.581 m/s，近端窗口直接压到限速。 */
    o.curvature_inv_m = 4.0f;
    for (i = 0U; i < 60U; ++i)
    {
        o.received_ms = 100U + i * 5U;
        ++o.sequence;
        (void)Track_Step(&r, &o, 0.0f, 0.0f, 0.005f, 0.0f, 1U, 0U, 100U + i * 5U);
    }
    assert(r.speed_cmd > 1.57f && r.speed_cmd < 1.59f);

    /* 车实际走过前瞻距离后，延迟曲率回查到车轴：仍保持该限速。 */
    for (i = 0U; i < 180U; ++i)
    {
        const float ds = r.speed_cmd * 0.005f;
        o.received_ms = 500U + i * 5U;
        ++o.sequence;
        (void)Track_Step(&r, &o, ds, ds, 0.005f, 0.0f, 1U, 0U, 500U + i * 5U);
    }
    assert(r.speed_cmd > 1.57f && r.speed_cmd < 1.59f);

    /* κ=8.0：目标压到 sqrt(10/8)=1.118 m/s。 */
    o.curvature_inv_m = 8.0f;
    for (i = 0U; i < 60U; ++i)
    {
        o.received_ms = 1500U + i * 5U;
        ++o.sequence;
        (void)Track_Step(&r, &o, 0.0f, 0.0f, 0.005f, 0.0f, 1U, 0U, 1500U + i * 5U);
    }
    for (i = 0U; i < 200U; ++i)
    {
        const float ds = r.speed_cmd * 0.005f;
        o.received_ms = 1800U + i * 5U;
        ++o.sequence;
        (void)Track_Step(&r, &o, ds, ds, 0.005f, 0.0f, 1U, 0U, 1800U + i * 5U);
    }
    assert(r.speed_cmd > 1.10f && r.speed_cmd < 1.13f);

    /* 近端直道 + 远端 κ=10.0：远端只参与速度包络，不参与转向（omega≈0）。
     * d_far≈0.67 m，进入直接制动窗口，v_lim=sqrt(10/10)=1.0。 */
    Track_StartWithRpm(&r, 520.0f);
    Track_SetNavParams(&r, &np);
    o.valid_mask = VISION_CURVATURE_VALID;
    o.curvature_inv_m = 0.0f;
    for (i = 0U; i < 20U; ++i)
    {
        o.received_ms = 3000U + i * 5U;
        ++o.sequence;
        (void)Track_Step(&r, &o, 0.0f, 0.0f, 0.005f, 0.0f, 1U, 0U, 3000U + i * 5U);
    }
    o.valid_mask = VISION_CURVATURE_VALID | VISION_FAR_CURVATURE_VALID;
    o.far_curvature_inv_m = 10.0f;
    ++o.sequence;
    for (i = 0U; i < 80U; ++i)
    {
        o.received_ms = 3100U + i * 5U;
        (void)Track_Step(&r, &o, 0.0f, 0.0f, 0.005f, 0.0f, 1U, 0U, 3100U + i * 5U);
    }
    assert(r.speed_cmd > 0.99f && r.speed_cmd < 1.01f);
    assert(fabsf(r.omega_ref) < 0.05f);
}

/* 斑马线第 2 次过线（切入第二圈）：必须保证车尾完全越过斑马线远边
 * （far + rear + margin）才恰好计入第二圈，并立即进入 5 s 低速寻数独窗口。 */
static void lap2_switches_at_zebra_rear_edge_and_starts_5s_search(void)
{
    TrackState r;
    TrackLapProfile lp;
    CarVisionObservation o = {0};
    TrackDrive cmd;
    unsigned i;
    uint32_t now_ms;
    float seen_odom;

    Track_StartWithRpm(&r, 300.0f);
    Track_LapDefaults(&lp);
    lp.lap1_rpm = 300U;
    lp.lap2_rpm = 260U;
    lp.sudoku_rpm = 130U; /* 验证低速可单独调 */
    lp.sudoku_entry_back_cm = 0U; /* 本节只验证 5 s 寻板窗口，初始后退由独立用例覆盖 */
    Track_SetLapProfile(&r, &lp);
    r.v_meas_mps = 0.0f;
    r.zebra_cross_count = 1U;       /* 起跑线第 1 次过线已发生 */
    r.zebra_cross_odom = -100.0f;   /* 远离 3 m 冷却 */
    o.confidence = 0.9f;
    o.element = VISION_ELEMENT_ZEBRA;
    o.valid_mask = VISION_DISTANCE_VALID | VISION_CURVATURE_VALID;
    o.distance_m = 1.50f;
    o.processing_age_ms = 0U;
    o.received_ms = 0U;
    for (i = 1U; i <= 2U; ++i)
    {
        ++o.sequence;
        (void)Track_Step(&r, &o, 0.0f, 0.0f, 0.005f, 0.0f, 1U, 0U, i * 5U);
    }
    assert(r.zebra_seen_valid);
    seen_odom = r.zebra_seen_odom;

    o.element = VISION_ELEMENT_NONE;
    o.valid_mask = VISION_CURVATURE_VALID;
    o.distance_m = 0.0f;
    /* 车尾过远边 = far(1.50) + rear(0.20) + margin(0.05) = 1.75 m；走 1.70 m 前绝不提前切圈！ */
    now_ms = 10U;
    while ((r.distance - seen_odom) < 1.70f)
    {
        ++o.sequence;
        now_ms += 5U;
        o.received_ms = now_ms;
        (void)Track_Step(&r, &o, 0.01f, 0.01f, 0.005f, 0.0f, 1U, 0U, now_ms);
        assert(r.lap == 1U && r.zebra_cross_count == 1U && r.sudoku_stage == TRACK_SUDOKU_OFF);
    }
    while ((r.distance - seen_odom) < 1.78f)
    {
        ++o.sequence;
        now_ms += 5U;
        o.received_ms = now_ms;
        cmd = Track_Step(&r, &o, 0.002f, 0.002f, 0.005f, 0.0f, 1U, 0U, now_ms);
    }
    assert(r.lap == 2U && r.zebra_cross_count == 2U);
    assert(fabsf(r.lap2_start_m - (seen_odom + 1.75f)) < 0.02f);
    assert(r.sudoku_stage == TRACK_SUDOKU_SEARCH && r.sudoku_zone_active == 1U);

    /* 进入二圈后 5 s 内维持单独设定的低速 130 rpm；若 5 s 内没看到数独，到期后恢复 260 rpm。 */
    for (i = 0U; i < 400U; ++i) /* 2.0 s */
    {
        ++o.sequence;
        now_ms += 5U;
        o.received_ms = now_ms;
        cmd = Track_Step(&r, &o, 0.002f, 0.002f, 0.005f, 0.0f, 1U, 0U, now_ms);
    }
    assert(r.sudoku_stage == TRACK_SUDOKU_SEARCH && r.sudoku_zone_active == 1U);
    assert(fabsf(cmd.target_rpm - 130.0f) < 2.0f);

    for (i = 0U; i < 700U; ++i) /* 再走 3.5 s（总计 5.5 s > 5 s） */
    {
        ++o.sequence;
        now_ms += 5U;
        o.received_ms = now_ms;
        cmd = Track_Step(&r, &o, 0.004f, 0.004f, 0.005f, 0.0f, 1U, 0U, now_ms);
    }
    assert(r.sudoku_stage == TRACK_SUDOKU_OFF && r.sudoku_zone_active == 0U);
    assert(fabsf(cmd.target_rpm - 260.0f) < 2.0f);
}

/* 回退分支刹车进弯时必须用实测车速算 ω=v·κ：a_lat=5、κ=10 时指令速度先降到
 * sqrt(5/10)=0.707 m/s，但车实际还在 1.0 m/s；旧逻辑用 speed_cmd 会少转。 */
static void fallback_uses_measured_speed_while_braking(void)
{
    TrackState r;
    TrackNavParams np;
    CarVisionObservation o = {0};

    Track_StartWithRpm(&r, 520.0f);
    Track_NavDefaults(&np);
    np.heading_kp_x100 = 0U; /* 隔离航向锁，只看 v_eff */
    np.ay_max_x100 = 500U;
    Track_SetNavParams(&r, &np);
    o.valid_mask = VISION_CURVATURE_VALID;
    o.confidence = 1.0f;
    o.element = VISION_ELEMENT_NONE;
    o.curvature_inv_m = 10.0f;
    for (unsigned i = 0U; i < 60U; ++i)
    {
        o.received_ms = i * 5U;
        o.sequence = (uint16_t)(i + 1U);
        /* 实际 1.0 m/s（0.005 m/拍），高于预览包络目标约 0.84 m/s。 */
        (void)Track_Step(&r, &o, 0.005f, 0.005f, 0.005f, 0.0f, 1U, 0U, i * 5U);
    }
    assert(r.speed_cmd < 0.72f && r.speed_cmd > 0.69f);
    assert(r.v_meas_mps > 0.95f);
    assert(fabsf(r.omega_ref - 10.0f) < 0.5f);
}

/* 连续曲率限速：v_lim = min(巡航, sqrt(a_lat_limit / |κ|))。 */
static void curve_bands_thresholds_and_speeds(void)
{
    static const struct { float k; float lo; float hi; } cases[] = {
        {0.00f, 2.70f, 2.74f},  /* 直道：保持 800 rpm ≈2.72 m/s */
        {1.00f, 2.70f, 2.74f},  /* sqrt(10/1)=3.16 > 巡航，不限速 */
        {2.00f, 2.21f, 2.26f},  /* sqrt(10/2)=2.236 */
        {4.00f, 1.57f, 1.59f},  /* sqrt(10/4)=1.581 */
        {10.00f, 0.99f, 1.01f}, /* sqrt(10/10)=1.000 */
    };
    unsigned c, i;
    for (c = 0U; c < sizeof(cases) / sizeof(cases[0]); ++c)
    {
        TrackState r;
        TrackNavParams np;
        CarVisionObservation o = {0};
        Track_StartWithRpm(&r, 800.0f);
        Track_NavDefaults(&np);
        np.ay_max_x100 = 1000U;
        Track_SetNavParams(&r, &np);
        o.valid_mask = VISION_CURVATURE_VALID;
        o.confidence = 1.0f;
        o.element = VISION_ELEMENT_NONE;
        o.curvature_inv_m = cases[c].k;
        for (i = 0U; i < 100U; ++i)
        {
            o.received_ms = i * 5U;
            ++o.sequence;
            (void)Track_Step(&r, &o, 0.0f, 0.0f, 0.005f, 0.0f, 1U, 0U, i * 5U);
        }
        assert(r.speed_cmd > cases[c].lo && r.speed_cmd < cases[c].hi);
    }
}

/* 侧向加速度上限可逐圈调整（2.5..25 m/s²，步进 0.5）：κ=2 时三种 a_lat 得到不同限速。 */
static void curve_thresholds_adjustable(void)
{
    static const struct { uint16_t a_x100; float k; float lo; float hi; } cases[] = {
        { 500U, 2.0f, 1.57f, 1.59f},  /* sqrt(5/2)=1.581 */
        {1000U, 2.0f, 2.21f, 2.26f},  /* sqrt(10/2)=2.236 */
        {2000U, 2.0f, 2.70f, 2.74f},  /* sqrt(20/2)=3.16 被巡航 2.72 封顶 */
        {2500U, 5.0f, 2.21f, 2.26f},  /* sqrt(25/5)=2.236 */
    };
    unsigned c, i;
    for (c = 0U; c < sizeof(cases) / sizeof(cases[0]); ++c)
    {
        TrackState r;
        TrackNavParams np;
        CarVisionObservation o = {0};
        Track_StartWithRpm(&r, 800.0f);
        Track_NavDefaults(&np);
        np.ay_max_x100 = cases[c].a_x100;
        Track_SetNavParams(&r, &np);
        o.valid_mask = VISION_CURVATURE_VALID;
        o.confidence = 1.0f;
        o.element = VISION_ELEMENT_NONE;
        o.curvature_inv_m = cases[c].k;
        for (i = 0U; i < 100U; ++i)
        {
            o.received_ms = i * 5U;
            ++o.sequence;
            (void)Track_Step(&r, &o, 0.0f, 0.0f, 0.005f, 0.0f, 1U, 0U, i * 5U);
        }
        assert(r.speed_cmd > cases[c].lo && r.speed_cmd < cases[c].hi);
    }
}

/* 跟踪误差降速由“降速惩罚倍率”独立控制，不受急弯降速开关约束。 */
static void error_slowdown_independent_of_curve_switch(void)
{
    TrackState r;
    TrackNavParams np;
    CarVisionObservation o = {0};
    unsigned i;

    Track_StartWithRpm(&r, 520.0f);
    Track_NavDefaults(&np);
    np.curve_slow_enable = 0U;
    np.err_slow_pct = 100U;
    Track_SetNavParams(&r, &np);
    o.valid_mask = VISION_CURVATURE_VALID | VISION_LATERAL_VALID |
                   VISION_HEADING_VALID | VISION_TRACK_CURVATURE_VALID;
    o.confidence = 1.0f;
    o.element = VISION_ELEMENT_NONE;
    o.curvature_inv_m = 0.0f;
    o.track_curvature_inv_m = 0.0f;
    o.lateral_m = 0.20f;
    o.heading_rad = 0.25f;
    for (i = 0U; i < 80U; ++i)
    {
        o.received_ms = i * 5U;
        ++o.sequence;
        (void)Track_Step(&r, &o, 0.0f, 0.0f, 0.005f, 0.0f, 1U, 0U, i * 5U);
    }
    assert(r.speed_cmd < 1.50f); /* 误差降速仍生效，不因急弯降速开关关闭而旁路 */
}

/* 贴边纠偏：视觉转向曲率（含横向纠偏）很大，但 bit5 道路几何曲率仍为直道时，
 * 曲率降速不得被转向指令触发；真实道路曲率进入急弯时仍按连续限速降速。 */
static void edge_correction_curvature_not_braking(void)
{
    TrackState r;
    TrackNavParams np;
    CarVisionObservation o = {0};
    unsigned i;
    const float cruise = TRACK_RPM_TO_MPS(520.0f);

    Track_StartWithRpm(&r, 520.0f);
    Track_NavDefaults(&np);
    np.gentle_speed_x100 = 100U;
    np.sharp_speed_x100 = 70U;
    Track_SetNavParams(&r, &np);
    o.valid_mask = VISION_CURVATURE_VALID | VISION_TRACK_CURVATURE_VALID;
    o.confidence = 1.0f;
    o.element = VISION_ELEMENT_NONE;
    o.curvature_inv_m = 2.0f;       /* MPC/纯跟踪纠偏转向指令 */
    o.track_curvature_inv_m = 0.0f; /* 真实道路几何曲率=直道 */
    for (i = 0U; i < 80U; ++i)
    {
        o.received_ms = i * 5U;
        ++o.sequence;
        (void)Track_Step(&r, &o, 0.005f, 0.005f, 0.005f, 0.0f, 1U, 0U, i * 5U);
    }
    assert(r.speed_cmd > cruise - 0.05f);
    assert(fabsf(r.omega_ref) > 0.05f); /* 转向仍执行纠偏指令 */

    o.curvature_inv_m = 0.1f;
    o.track_curvature_inv_m = 10.0f; /* sqrt(4.5/10)=0.671 m/s */
    for (i = 0U; i < 80U; ++i)
    {
        const uint32_t t = 1000U + i * 5U;
        o.received_ms = t;
        ++o.sequence;
        (void)Track_Step(&r, &o, 0.005f, 0.005f, 0.005f, 0.0f, 1U, 0U, t);
    }
    assert(r.speed_cmd > 0.66f && r.speed_cmd < 0.68f);
}

/* 斜入断路（偏角 >26°）：单帧高置信端面轴向不能再被旧 0.45rad 门限丢弃；
 * GAP 首段直接航向回正角速度要足够，且出口角点发布的 HeadingValid 可实时刷新引导轴向；
 * 大偏角时允许在更小断路里程就接回连续实测出口曲率，而不是等走完 0.55/0.75 m。 */
static void gap_skewed_entry_axis_and_guide(void)
{
    TrackState r;
    CarVisionObservation o = {0};
    TrackDrive cmd;
    uint32_t now = 0U;

    Track_StartWithRpm(&r, 300.0f);
    {   /* 复合导航开关固定关闭：GAP 入口/回正不得依赖 stanley_enable 分支。 */
        TrackNavParams np;
        Track_NavDefaults(&np);
        np.stanley_enable = 0U;
        np.pure_stanley_enable = 0U;
        Track_SetNavParams(&r, &np);
    }
    o.confidence = 0.9f;
    o.valid_mask = VISION_CURVATURE_VALID;
    o.curvature_inv_m = 0.0f;
    for (unsigned i = 1U; i <= 6U; ++i)
    {
        ++o.sequence;
        (void)Track_Step(&r, &o, 0.05f, 0.05f, 0.005f, 0.0f, 1, 0, now += 20U);
    }
    assert(r.straight_m >= TRACK_GAP_MIN_STRAIGHT_M);
    o.element = VISION_ELEMENT_GAP;
    o.valid_mask = 0U;
    for (unsigned i = 1U; i <= 2U; ++i)
    {
        ++o.sequence;
        (void)Track_Step(&r, &o, 0.01f, 0.01f, 0.005f, 0.0f, 1, 0, now += 20U);
    }
    assert(r.phase == TRACK_SEGMENT_TRACK && r.gap_frames == 2U);
    /* 单帧端面姿态：车头相对道路向左歪 0.70 rad (40°)，超过旧 0.45 门限。 */
    o.valid_mask = VISION_HEADING_VALID | VISION_LATERAL_VALID | VISION_DISTANCE_VALID;
    o.heading_rad = -0.70f;
    o.lateral_m = 0.04f;
    o.distance_m = 0.30f;
    ++o.sequence;
    cmd = Track_Step(&r, &o, 0.01f, 0.01f, 0.005f, 0.0f, 1, 0, now += 5U);
    assert(r.phase == TRACK_SEGMENT_GAP);
    assert(fabsf(r.entry_yaw - (r.yaw + 0.70f)) < 0.03f);
    assert(r.omega_ref > 3.0f); /* 旧上限 2.8 rad/s 且轴被拒时为 0 */
    assert(cmd.turn_pwm > 1000.0f);

    /* 出口角点扫线帧：实测曲率 + 出口横边航向位，更新 GAP 引导轴（不依赖复合导航开关）。 */
    o.element = VISION_ELEMENT_NONE;
    o.valid_mask = VISION_CURVATURE_VALID | VISION_HEADING_VALID;
    o.curvature_inv_m = 0.0f;
    o.heading_rad = 0.20f;
    o.confidence = 0.95f;
    o.processing_age_ms = 0U;
    ++o.sequence;
    (void)Track_Step(&r, &o, 0.0f, 0.0f, 0.005f, 0.0f, 1, 0, now += 5U);
    assert(r.gap_guide_valid == 1U);
    assert(fabsf(r.gap_guide_yaw - r.gap_axis_yaw) > 0.40f);

    /* 大偏角下提前允许连续实测曲率：走 ~0.25 m（仍 < 旧 0.55 m 门槛）连续 2 帧即退出 GAP。 */
    for (unsigned i = 0U; i < TRACK_GAP_EXIT_CONFIRM_FRAMES; ++i)
    {
        ++o.sequence;
        cmd = Track_Step(&r, &o, (i == 0U) ? 0.25f : 0.0f, (i == 0U) ? 0.25f : 0.0f,
                         0.005f, 0.0f, 1, 0, now += 5U);
        assert(r.phase == (i + 1U < TRACK_GAP_EXIT_CONFIRM_FRAMES ? TRACK_SEGMENT_GAP : TRACK_SEGMENT_TRACK));
    }
    assert(r.gap_edge_samples == 0U);

    /* 第二段：复合导航关闭下，弯后斜短直道以 0.70 rad(40°) 车-路夹角发布 HeadingValid，
     * F407 也必须建立 gap_road_yaw 并在进入 GAP 时直接使用该真实轴向回正。 */
    {
        TrackState r2;
        CarVisionObservation o2 = {0};
        TrackNavParams np;
        Track_StartWithRpm(&r2, 300.0f);
        Track_NavDefaults(&np);
        np.stanley_enable = 0U;
        np.pure_stanley_enable = 0U;
        Track_SetNavParams(&r2, &np);
        o2.confidence = 0.95f;
        o2.valid_mask = VISION_CURVATURE_VALID | VISION_HEADING_VALID;
        o2.curvature_inv_m = 0.0f;
        o2.heading_rad = 0.70f;
        for (unsigned i = 1U; i <= 6U; ++i)
        {
            ++o2.sequence;
            (void)Track_Step(&r2, &o2, 0.05f, 0.05f, 0.005f, 0.0f, 1, 0, now += 20U);
        }
        assert(r2.gap_road_samples >= 2U);
        o2.valid_mask = 0U;
        o2.element = VISION_ELEMENT_GAP;
        for (unsigned i = 1U; i <= 3U; ++i)
        {
            ++o2.sequence;
            (void)Track_Step(&r2, &o2, 0.01f, 0.01f, 0.005f, 0.0f, 1, 0, now += 20U);
        }
        assert(r2.phase == TRACK_SEGMENT_GAP);
        assert(fabsf(r2.entry_yaw - (r2.yaw - 0.70f)) < 0.03f);
        assert(fabsf(r2.omega_ref) > 3.0f);
    }
}

/* 出断加速参数：仅 GAP→TRACK 后的短保持段限制加速，首拍不跳变；进入黄障绕行立即清除；
 * 普通加速/减速/黄障绕障使用原斜率不受该参数影响。 */
static void gap_out_accel_limit_scoped_to_gap_exit(void)
{
    TrackState r;
    CarVisionObservation o = {0};
    TrackDrive cmd;
    uint32_t now = 0U;
    const float gap_v = TRACK_RPM_TO_MPS(120.0f);
    const float target_v = TRACK_RPM_TO_MPS(500.0f);

    Track_StartWithRpm(&r, 500.0f);
    r.profile.gap_rpm = 120U;
    r.profile.gap_out_accel_x100 = 30U; /* 0.30 m/s² */
    assert(r.profile.gap_out_accel_x100 == 30U);

    /* 先走一段直道建立 straight_m，再连续 3 帧 GAP 进入断路。 */
    o.confidence = 0.9f;
    o.valid_mask = VISION_CURVATURE_VALID;
    o.curvature_inv_m = 0.0f;
    o.sequence = 1U;
    (void)Track_Step(&r, &o, 0.30f, 0.30f, 0.005f, 0.0f, 1, 0, now += 5U);
    assert(r.straight_m >= TRACK_GAP_MIN_STRAIGHT_M);
    o.element = VISION_ELEMENT_GAP;
    o.valid_mask = 0U;
    for (unsigned i = 0U; i < TRACK_GAP_CONFIRM_FRAMES; ++i)
    {
        ++o.sequence;
        (void)Track_Step(&r, &o, 0.0f, 0.0f, 0.005f, 0.0f, 1, 0, now += 20U);
    }
    assert(r.phase == TRACK_SEGMENT_GAP);
    cmd = Track_Step(&r, &o, 0.40f, 0.40f, 0.005f, 0.0f, 1, 0, now += 5U);
    assert(r.phase == TRACK_SEGMENT_GAP);
    assert(fabsf(cmd.target_rpm - 120.0f) < 1.5f);
    assert(fabsf(r.speed_cmd - gap_v) < 0.02f);

    o.element = VISION_ELEMENT_NONE;
    o.valid_mask = VISION_CURVATURE_VALID;
    o.curvature_inv_m = 0.0f;
    /* 走满后半段保护里程，连续 2 帧实测道路退出 GAP。 */
    for (unsigned i = 0U; i < 2U; ++i)
    {
        ++o.sequence;
        (void)Track_Step(&r, &o, 0.10f, 0.10f, 0.005f, 0.0f, 1, 0, now += 5U);
    }
    assert(r.phase == TRACK_SEGMENT_GAP && r.clear_frames == 1U);
    ++o.sequence;
    cmd = Track_Step(&r, &o, 0.0f, 0.0f, 0.005f, 0.0f, 1, 0, now += 5U);
    assert(r.phase == TRACK_SEGMENT_TRACK && r.gap_out_hold_active == 1U);
    /* 出断首拍保持断路速度，不允许 speed_ramp_init=0 直接跳到目标车速。 */
    assert(fabsf(cmd.target_rpm - 120.0f) < 1.5f);
    assert(fabsf(r.speed_cmd - gap_v) < 0.02f);

    /* 普通 TRACK 下按 0.30 m/s² 斜坡加速（dt=5 ms -> 每拍最多 +0.0015 m/s）。 */
    {
        float before = r.speed_cmd;
        ++o.sequence;
        cmd = Track_Step(&r, &o, 0.0f, 0.0f, 0.005f, 0.0f, 1, 0, now += 5U);
        float dv = r.speed_cmd - before;
        assert(dv > 0.0f && dv <= 0.30f * 0.005f + 1e-4f);
        assert(r.speed_cmd < target_v - 0.05f);
    }

    /* 过程中出现黄障：确认进入 BYPASS 时立即清除出断加速保持，不把该参数带入绕障。 */
    {
        CarVisionObservation y = {0};
        y.valid_mask = VISION_DISTANCE_VALID;
        y.element = VISION_ELEMENT_YELLOW;
        y.confidence = 0.95f;
        y.distance_m = 0.50f;
        y.sequence = o.sequence + 1U;
        for (unsigned i = 0U; i < TRACK_YELLOW_CONFIRM_FRAMES + 1U; ++i)
        {
            ++y.sequence;
            y.curvature_inv_m = 0.0f;
            y.valid_mask = VISION_DISTANCE_VALID | VISION_CURVATURE_VALID;
            cmd = Track_Step(&r, &y, 0.0f, 0.0f, 0.005f, 0.0f, 1, 0, now += 20U);
            if (r.phase == TRACK_SEGMENT_BYPASS) break;
        }
        assert(r.phase == TRACK_SEGMENT_BYPASS);
        assert(r.gap_out_hold_active == 0U);
    }

    /* 参数越界/未按步进回退默认 0.60 m/s²；有效值被原样保存到 profile。 */
    {
        TrackState q;
        TrackLapProfile lp;
        Track_Start(&q);
        Track_LapDefaults(&lp);
        lp.gap_out_accel_x100 = 0U;
        Track_SetLapProfile(&q, &lp);
        assert(q.profile.gap_out_accel_x100 == TRACK_GAP_OUT_ACCEL_DEFAULT_X100);
        lp.gap_out_accel_x100 = 15U;
        Track_SetLapProfile(&q, &lp);
        assert(q.profile.gap_out_accel_x100 == TRACK_GAP_OUT_ACCEL_DEFAULT_X100);
        lp.gap_out_accel_x100 = 35U;
        Track_SetLapProfile(&q, &lp);
        assert(q.profile.gap_out_accel_x100 == TRACK_GAP_OUT_ACCEL_DEFAULT_X100);
        lp.gap_out_accel_x100 = 130U;
        Track_SetLapProfile(&q, &lp);
        assert(q.profile.gap_out_accel_x100 == 130U);
    }
}

/* 环岛出环加速参数：环内/普通巡线不生效，仅 ring_active 清除（出环）后 1 m/2 s 内限制加速；
 * 重新进入环岛（收到 Element::Ring）立即清除；减速与复合导航关闭场景不受影响。 */
static void ring_out_accel_limit_scoped_to_ring_exit(void)
{
    TrackState r;
    CarVisionObservation o = {0};
    TrackDrive cmd;
    uint32_t now = 0U;
    const float ring_v = TRACK_RPM_TO_MPS(120.0f);

    Track_StartWithRpm(&r, 500.0f);
    {
        TrackNavParams np;
        Track_NavDefaults(&np);
        np.stanley_enable = 0U;
        np.pure_stanley_enable = 0U;
        Track_SetNavParams(&r, &np);
    }
    r.ring.rpm = 120U;
    r.profile.ring_out_accel_x100 = 30U; /* 0.30 m/s² */

    /* 进入环岛：环内目标速度降到 120 rpm，出环加速保持不生效。 */
    o.confidence = 0.92f;
    o.valid_mask = VISION_CURVATURE_VALID;
    o.curvature_inv_m = 0.0f;
    o.element = VISION_ELEMENT_NONE;
    ++o.sequence;
    (void)Track_Step(&r, &o, 0.05f, 0.05f, 0.005f, 0.0f, 1, 0, now += 5U);
    assert(r.ring_out_hold_active == 0U);

    o.element = VISION_ELEMENT_RING;
    for (unsigned i = 0U; i < 300U; ++i)
    {
        ++o.sequence;
        cmd = Track_Step(&r, &o, 0.0f, 0.0f, 0.005f, 0.0f, 1, 0, now += 5U);
        assert(r.ring_out_hold_active == 0U);
        assert(r.ring_active == 1U);
        if (fabsf(r.speed_cmd - ring_v) < 0.02f) break;
    }
    assert(fabsf(r.speed_cmd - ring_v) < 0.02f);

    /* 出环：停止 Element::Ring，超过 220 ms 保持后 ring_active 清除并启动出环加速保持。 */
    o.element = VISION_ELEMENT_NONE;
    float before_exit = r.speed_cmd;
    int exited = 0;
    for (unsigned i = 0U; i < 60U && !exited; ++i)
    {
        ++o.sequence;
        cmd = Track_Step(&r, &o, 0.0f, 0.0f, 0.005f, 0.0f, 1, 0, now += 5U);
        if (!r.ring_active)
        {
            exited = 1;
            assert(r.ring_out_hold_active == 1U);
            float dv = r.speed_cmd - before_exit;
            assert(dv >= 0.0f && dv <= 0.30f * 0.005f + 1e-4f); /* 出环首拍不得跳速 */
        }
        before_exit = r.speed_cmd;
    }
    assert(exited);
    (void)cmd;

    /* 出环保持段内按 0.30 m/s² 缓慢恢复目标车速。 */
    {
        float before = r.speed_cmd;
        ++o.sequence;
        (void)Track_Step(&r, &o, 0.0f, 0.0f, 0.005f, 0.0f, 1, 0, now += 5U);
        float dv = r.speed_cmd - before;
        assert(r.ring_out_hold_active == 1U);
        assert(dv >= 0.0f && dv <= 0.30f * 0.005f + 1e-4f);
        assert(r.speed_cmd < TRACK_RPM_TO_MPS(500.0f) - 0.05f);
    }

    /* 出环恢复途中再次进入环岛/其它赛段：立即清除出环加速保持。 */
    {
        o.element = VISION_ELEMENT_RING;
        ++o.sequence;
        (void)Track_Step(&r, &o, 0.0f, 0.0f, 0.005f, 0.0f, 1, 0, now += 5U);
        assert(r.ring_active == 1U && r.ring_out_hold_active == 0U);
        o.element = VISION_ELEMENT_NONE;
        ++o.sequence;
        (void)Track_Step(&r, &o, 0.0f, 0.0f, 0.005f, 0.0f, 1, 0, now += 5U);
        assert(r.ring_out_hold_active == 0U);
    }

    /* 参数越界/未按步进回退默认 0.60；有效值写入 profile。 */
    {
        TrackState q;
        TrackLapProfile lp;
        Track_Start(&q);
        Track_LapDefaults(&lp);
        lp.ring_out_accel_x100 = 0U;
        Track_SetLapProfile(&q, &lp);
        assert(q.profile.ring_out_accel_x100 == TRACK_RING_OUT_ACCEL_DEFAULT_X100);
        lp.ring_out_accel_x100 = 15U;
        Track_SetLapProfile(&q, &lp);
        assert(q.profile.ring_out_accel_x100 == TRACK_RING_OUT_ACCEL_DEFAULT_X100);
        lp.ring_out_accel_x100 = 35U;
        Track_SetLapProfile(&q, &lp);
        assert(q.profile.ring_out_accel_x100 == TRACK_RING_OUT_ACCEL_DEFAULT_X100);
        lp.ring_out_accel_x100 = 130U;
        Track_SetLapProfile(&q, &lp);
        assert(q.profile.ring_out_accel_x100 == 130U);
    }
}

/* 斜入断路：只收到一帧高置信端面姿态时，也要用它的轴向作为 GAP 参考航向，
 * 不要锁死入弯瞬间的歪车头；GAP 段应立刻向道路轴向修正。 */
static void gap_single_edge_axis_straightens_diagonal_entry(void)
{
    TrackState r;
    CarVisionObservation o = {0};
    Track_StartWithRpm(&r, 300.0f);
    o.confidence = 0.9f;
    o.valid_mask = VISION_CURVATURE_VALID;
    o.curvature_inv_m = 0.0f;
    for (unsigned i = 1U; i <= 6U; ++i)
    {
        ++o.sequence;
        (void)Track_Step(&r, &o, 0.05f, 0.05f, 0.005f, 0.0f, 1, 0, i * 20U);
    }
    assert(r.straight_m >= TRACK_GAP_MIN_STRAIGHT_M);
    /* 前两帧只有 GAP 元素、没有端面姿态。 */
    o.element = VISION_ELEMENT_GAP;
    o.valid_mask = 0U;
    for (unsigned i = 1U; i <= 2U; ++i)
    {
        ++o.sequence;
        (void)Track_Step(&r, &o, 0.01f, 0.01f, 0.005f, 0.0f, 1, 0, 150U + i * 20U);
    }
    assert(r.phase == TRACK_SEGMENT_TRACK && r.gap_frames == 2U);
    /* 第 3 帧：单帧端面姿态，heading=-0.35（车头相对道路向左歪），
     * 世界道路轴向 = 当前 yaw - (-0.35) = yaw + 0.35。 */
    o.valid_mask = VISION_HEADING_VALID | VISION_LATERAL_VALID | VISION_DISTANCE_VALID;
    o.heading_rad = -0.35f;
    o.lateral_m = 0.04f;
    o.distance_m = 0.30f;
    ++o.sequence;
    (void)Track_Step(&r, &o, 0.01f, 0.01f, 0.005f, 0.0f, 1, 0, 200U);
    assert(r.phase == TRACK_SEGMENT_GAP);
    assert(fabsf(r.entry_yaw - (r.yaw + 0.35f)) < 0.02f);
    assert(r.omega_ref > 0.5f); /* 向左修正回道路轴向 */
}

/* A 200 Hz differential-drive plant with 25 Hz independent camera updates. */
static void two_laps(void)
{
    TrackState r;
    CarVisionObservation o = {0};
    TrackDrive wheels = {{0, 0}, 0, 0};
    unsigned ticks, gaps = 0, stops = 0, bypasses = 0;
    unsigned stop_ms = 0;
    float dl = 0, dr = 0, clearance = 0;

    Track_Start(&r);
    for (ticks = 0; ticks < 160000 && r.phase != TRACK_SEGMENT_FINISHED; ++ticks)
    {
        float position = fmodf(r.distance, TRACK_LAP_M);
        TrackPhase before = r.phase;
        if (ticks % 8 == 0)
        {
            ++o.sequence;
            o.received_ms = ticks * 5U;
            o.confidence = 0.9f;
            o.element = VISION_ELEMENT_NONE;
            o.valid_mask = VISION_CURVATURE_VALID;
            o.curvature_inv_m = 0;
            /* 3 次斑马线（起跑线 0.8 m / 第一圈末 55.86 m / 第二圈末 110.92 m）：
             * 仅由第 2 次车尾过线进第二圈、第 3 次车尾过线完赛停车（不再用里程判定）。 */
            if (position >= 0.05f && position < 0.75f)
            {
                o.element = VISION_ELEMENT_FINISH;
                o.distance_m = 0.80f - position;
                o.valid_mask |= VISION_DISTANCE_VALID;
            }
            if (position >= 5 && position < 6.60f) { o.valid_mask = 0; o.element = VISION_ELEMENT_GAP; }
            if (position >= 12 && position < 12.6f)
            {
                o.element = VISION_ELEMENT_YELLOW; o.distance_m = 12.6f - position;
                o.valid_mask |= VISION_DISTANCE_VALID;
            }
            if (position >= 20 && position < 20.5f)
            {
                o.element = VISION_ELEMENT_RED; o.distance_m = 20.5f - position;
                o.valid_mask |= VISION_DISTANCE_VALID;
            }
            if (position >= 30 && position < 31) o.element = VISION_ELEMENT_GREEN;
        }
        wheels = Track_Step(&r, &o, dl, dr, 0.005f, 0, 0, dl == 0 && dr == 0, ticks * 5);
        assert(r.phase != TRACK_SEGMENT_FAULT);
        if (r.phase != before && r.phase == TRACK_SEGMENT_GAP) ++gaps;
        if (r.phase != before && r.phase == TRACK_SEGMENT_BYPASS) ++bypasses;
        if (r.phase == TRACK_SEGMENT_BYPASS && fabsf(r.goal_m - TRACK_BYPASS_AFTER_M) < 0.01f) clearance = fabsf(r.offset);
        if (r.phase != before && r.phase == TRACK_SEGMENT_RED) { ++stops; stop_ms = ticks * 5; }
        if (before == TRACK_SEGMENT_RED && r.phase != before) assert(ticks * 5 - stop_ms >= 5000);
        dl = wheels.rpm[0] * 0.005f * 6.2831853f * TRACK_RADIUS_M / 60.0f;
        dr = wheels.rpm[1] * 0.005f * 6.2831853f * TRACK_RADIUS_M / 60.0f;
    }
    assert(r.phase == TRACK_SEGMENT_FINISHED && r.zebra_cross_count == 3U && gaps == 2 && bypasses == 2 && stops == 1);
    assert(clearance > 0.12f && wheels.rpm[0] == 0 && wheels.rpm[1] == 0 && wheels.turn_pwm == 0);
}

static void angled_gap_requires_two_consistent_edges(void)
{
    TrackState r;
    CarVisionObservation o = {0};
    Track_StartWithRpm(&r, 500.f);
    o.valid_mask = VISION_HEADING_VALID | VISION_LATERAL_VALID | VISION_DISTANCE_VALID;
    o.element = VISION_ELEMENT_GAP;
    o.confidence = 0.9f;
    o.distance_m = 0.30f;
    o.lateral_m = 0.045f;
    o.heading_rad = -0.45f;
    ++o.sequence;
    Track_Step(&r, &o, 0, 0, .005f, 0, 1, 0, 10U);
    Track_Step(&r, &o, 0, 0, .005f, 0, 1, 0, 15U);
    assert(r.phase == TRACK_SEGMENT_TRACK);
    ++o.sequence;
    o.heading_rad = 0.45f;
    Track_Step(&r, &o, 0, 0, .005f, 0, 1, 0, 65U);
    assert(r.phase == TRACK_SEGMENT_TRACK);
    ++o.sequence;
    Track_Step(&r, &o, 0, 0, .005f, 0, 1, 0, 120U);
    assert(r.phase == TRACK_SEGMENT_GAP && r.omega_ref < 0.f && r.gap_along_m < 0.f);
}

static void gap_keeps_measured_approach_heading(void)
{
    for (int side = -1; side <= 1; side += 2)
    {
        TrackState r;
        CarVisionObservation o = {0};
        Track_StartWithRpm(&r, 300.0f);
        o.confidence = 0.95f;
        o.valid_mask = VISION_CURVATURE_VALID | VISION_HEADING_VALID;
        o.heading_rad = side * 0.35f; /* 斜入：超过旧 0.22 阈值，新逻辑仍可建立道路轴向 */
        for (unsigned i = 1; i <= 6; ++i)
        {
            ++o.sequence;
            Track_Step(&r, &o, 0.05f, 0.05f, 0.005f, 0, 1, 0, i * 20U);
        }
        o.valid_mask = 0U;
        o.element = VISION_ELEMENT_GAP;
        for (unsigned i = 1; i <= 3; ++i)
        {
            ++o.sequence;
            Track_Step(&r, &o, 0.01f, 0.01f, 0.005f, 0, 1, 0, 120U + i * 55U);
            assert(r.omega_ref * side < 0.f);
            if (i < 3U) assert(r.phase == TRACK_SEGMENT_TRACK);
        }
        assert(r.phase == TRACK_SEGMENT_GAP);
        assert(fabsf(r.entry_yaw + side * 0.35f) < 0.001f);
        assert(r.omega_ref * side < 0.f);
        Track_StartWithRpm(&r, 300.0f);
        o.element = VISION_ELEMENT_NONE;
        o.valid_mask = VISION_CURVATURE_VALID | VISION_HEADING_VALID;
        for (unsigned i = 1; i <= 2; ++i)
        {
            ++o.sequence;
            Track_Step(&r, &o, 0.15f, 0.15f, 0.005f, 0, 1, 0, i * 20U);
        }
        o.element = VISION_ELEMENT_GAP;
        o.valid_mask = 0U;
        for (unsigned i = 1; i <= 3; ++i)
        {
            ++o.sequence;
            Track_Step(&r, &o, 0, 0, 0.005f, 0, 1, 0, 800U + i * 55U);
        }
        /* 道路轴向已超过 600 ms 保持期：退回当前车头方向。 */
        assert(r.phase == TRACK_SEGMENT_GAP && fabsf(r.entry_yaw - r.yaw) < 0.001f);
    }
}

static void gap_requires_full_distance_and_consecutive_road_frames(void)
{
    TrackState r;
    CarVisionObservation o = {0};
    TrackDrive cmd;
    uint32_t now = 0U;

    /* 1. 转弯没转过去（大曲率 / 大角速度）即使连续收到 5 帧 GAP 也绝不误判成断路！ */
    Track_StartWithRpm(&r, 300.0f);
    o.confidence = 0.9f;
    o.valid_mask = VISION_CURVATURE_VALID;
    o.curvature_inv_m = 1.8f;
    o.sequence = 1U;
    (void)Track_Step(&r, &o, 0.30f, 0.30f, 0.005f, 1.5f, 1, 0, now += 5U);
    assert(r.straight_m == 0.0f);
    o.element = VISION_ELEMENT_GAP;
    o.valid_mask = 0U;
    for (unsigned i = 0; i < 5U; ++i)
    {
        ++o.sequence;
        (void)Track_Step(&r, &o, 0.005f, 0.005f, 0.005f, 1.5f, 1, 0, now += 20U);
        assert(r.phase == TRACK_SEGMENT_TRACK);
    }

    /* 2. 正常直道跑满 TRACK_GAP_MIN_STRAIGHT_M (0.25 m) 后，需连续 3 帧 GAP 才进入断路，且不减速。 */
    now = 0U;
    Track_StartWithRpm(&r, 300.0f);
    o = (CarVisionObservation){0};
    o.confidence = 0.9f;
    o.valid_mask = VISION_CURVATURE_VALID;
    o.curvature_inv_m = 0.0f;
    o.sequence = 1U;
    (void)Track_Step(&r, &o, 0.30f, 0.30f, 0.005f, 0.0f, 1, 0, now += 5U);
    assert(r.straight_m >= TRACK_GAP_MIN_STRAIGHT_M);

    o.element = VISION_ELEMENT_GAP;
    o.valid_mask = 0U;
    ++o.sequence;
    (void)Track_Step(&r, &o, 0, 0, 0.005f, 0, 1, 0, now += 20U);
    assert(r.phase == TRACK_SEGMENT_TRACK && r.gap_frames == 1U);
    ++o.sequence;
    (void)Track_Step(&r, &o, 0, 0, 0.005f, 0, 1, 0, now += 20U);
    assert(r.phase == TRACK_SEGMENT_TRACK && r.gap_frames == 2U);
    ++o.sequence;
    cmd = Track_Step(&r, &o, 0, 0, 0.005f, 0, 1, 0, now += 20U);
    assert(r.phase == TRACK_SEGMENT_GAP);
    /* 断路不主动降到 0.22 m/s，保持当前圈巡航转速 300 rpm。 */
    assert(fabsf(cmd.target_rpm - 300.0f) < 1.5f);
    assert(Track_Step(&r, &o, 0.4f, 0.42f, 0.005f, 0, 0, 0, now += 5U).turn_pwm < 0.0f);

    o.element = VISION_ELEMENT_NONE;
    o.valid_mask = VISION_CURVATURE_VALID;
    /* 前半段硬锁陀螺仪：纯蓝入态未走满 TRACK_GAP_REJOIN_BLIND_MIN_M (0.55 m) 前，
     * 即使 0.30~0.50 m 处出现实测道路帧也绝不提前退出 GAP，防 0.3 m 误退出乱扫线！ */
    for (unsigned i = 0U; i < 4U; ++i)
    {
        ++o.sequence;
        float step_d = (i == 0U) ? 0.04f : 0.015f; /* 从 0.41 m 走到 ~0.495 m < 0.55 m */
        Track_Step(&r, &o, step_d, step_d, 0.005f, 0, 0, 0, now += 5U);
        assert(r.phase == TRACK_SEGMENT_GAP && r.clear_frames == 0U);
    }

    /* 走满 0.55 m 进入后半段：需连续 2 帧非估计实测道路才交回视觉矫正车身（留足 ~0.80 m 过双锥桶）。 */
    ++o.sequence;
    Track_Step(&r, &o, 0.10f, 0.10f, 0.005f, 0, 0, 0, now += 5U);
    assert(r.phase == TRACK_SEGMENT_GAP && r.clear_frames == 1U);

    ++o.sequence;
    o.valid_mask |= VISION_CURVATURE_ESTIMATED;
    Track_Step(&r, &o, 0, 0, 0.005f, 0, 0, 0, now += 5U);
    assert(r.phase == TRACK_SEGMENT_GAP && r.clear_frames == 0U);

    o.valid_mask = VISION_CURVATURE_VALID;
    for (unsigned i = 0; i < TRACK_GAP_EXIT_CONFIRM_FRAMES; ++i)
    {
        ++o.sequence;
        Track_Step(&r, &o, 0, 0, 0.005f, 0, 0, 0, now += 5U);
        assert(r.phase == (i + 1U < TRACK_GAP_EXIT_CONFIRM_FRAMES ? TRACK_SEGMENT_GAP : TRACK_SEGMENT_TRACK));
    }
    assert(r.gap_edge_samples == 0U);

    /* 2b. 端面入态（gap_edge_samples >= 2）：以物理断口起点计 gap_along_m，
     *     未满 TRACK_GAP_REJOIN_EDGE_MIN_M (0.75 m) 绝不退出，满 0.75 m 后连续 2 帧实测平滑退出。 */
    {
        TrackState re;
        CarVisionObservation oe = {0};
        uint32_t te = 0U;
        Track_StartWithRpm(&re, 300.0f);
        oe.confidence = 0.9f;
        oe.valid_mask = VISION_CURVATURE_VALID;
        oe.sequence = 1U;
        (void)Track_Step(&re, &oe, 0.30f, 0.30f, 0.005f, 0.0f, 1, 0, te += 5U);
        oe.element = VISION_ELEMENT_GAP;
        oe.valid_mask = VISION_HEADING_VALID | VISION_LATERAL_VALID | VISION_DISTANCE_VALID;
        oe.heading_rad = 0.0f;
        oe.lateral_m = 0.0f;
        oe.distance_m = 0.30f;
        ++oe.sequence;
        (void)Track_Step(&re, &oe, 0.0f, 0.0f, 0.005f, 0.0f, 1, 0, te += 20U);
        ++oe.sequence;
        (void)Track_Step(&re, &oe, 0.0f, 0.0f, 0.005f, 0.0f, 1, 0, te += 20U);
        assert(re.phase == TRACK_SEGMENT_GAP && re.gap_edge_samples >= 2U && re.gap_along_m < 0.0f);

        oe.element = VISION_ELEMENT_NONE;
        oe.valid_mask = VISION_CURVATURE_VALID;
        /* 从 -0.30 m 推进到 +0.70 m（仍 < 0.75 m）：连续 5 帧实测道路也不许退出！ */
        (void)Track_Step(&re, &oe, 1.00f, 1.00f, 0.005f, 0.0f, 1, 0, te += 5U);
        for (unsigned i = 0U; i < 4U; ++i)
        {
            ++oe.sequence;
            (void)Track_Step(&re, &oe, 0.0f, 0.0f, 0.005f, 0.0f, 1, 0, te += 5U);
            assert(re.phase == TRACK_SEGMENT_GAP && re.clear_frames == 0U);
        }
        /* 再走 0.10 m 到 +0.80 m (>= 0.75 m)：连续 2 帧实测平滑退出回视觉巡线。 */
        ++oe.sequence;
        (void)Track_Step(&re, &oe, 0.10f, 0.10f, 0.005f, 0.0f, 1, 0, te += 5U);
        assert(re.phase == TRACK_SEGMENT_GAP && re.clear_frames == 1U);
        ++oe.sequence;
        (void)Track_Step(&re, &oe, 0.0f, 0.0f, 0.005f, 0.0f, 1, 0, te += 5U);
        assert(re.phase == TRACK_SEGMENT_TRACK && re.gap_edge_samples == 0U);
    }

    /* 2c. 直直进断路验证：仅 1 帧端面测距后立即切入纯蓝 GAP_BLIND 时，保留单帧端面真实直道轴向
     *     （不被 GAP_BLIND 清零），进入 GAP 自动按真实直道轴向摆正而不是锁死斜入车头角！ */
    {
        TrackState rs;
        CarVisionObservation os = {0};
        uint32_t ts = 0U;
        Track_StartWithRpm(&rs, 300.0f);
        /* 车头相对断路真实直道偏左 +0.20 rad 行驶一段，历史缓冲也记录真实航向 0.20 rad */
        rs.yaw = 0.20f;
        os.confidence = 0.9f;
        os.valid_mask = VISION_CURVATURE_VALID;
        os.sequence = 1U;
        (void)Track_Step(&rs, &os, 0.25f, 0.25f, 0.005f, 0.0f, 1, 0, ts += 5U);
        /* 1 帧端面测距记下真实轴向 gap_axis_yaw = 0.20 - 0.20 = 0.00 rad */
        os.element = VISION_ELEMENT_GAP;
        os.valid_mask = VISION_HEADING_VALID | VISION_LATERAL_VALID | VISION_DISTANCE_VALID;
        os.heading_rad = 0.20f;
        os.lateral_m = 0.0f;
        os.distance_m = 0.25f;
        ++os.sequence;
        (void)Track_Step(&rs, &os, 0.0f, 0.0f, 0.005f, 0.0f, 1, 0, ts += 20U);
        assert(rs.phase == TRACK_SEGMENT_TRACK && rs.gap_edge_samples == 1U);
        /* 紧接着 2 帧纯蓝 GAP_BLIND（不带 pose_bits）触发进 GAP：必须锁住真实轴向 0.00 rad 而非歪车头 0.20 rad！ */
        os.valid_mask = 0U;
        ++os.sequence;
        (void)Track_Step(&rs, &os, 0.0f, 0.0f, 0.005f, 0.0f, 1, 0, ts += 20U);
        ++os.sequence;
        cmd = Track_Step(&rs, &os, 0.0f, 0.0f, 0.005f, 0.0f, 1, 0, ts += 20U);
        assert(rs.phase == TRACK_SEGMENT_GAP);
        assert(fabsf(rs.entry_yaw - 0.0f) < 0.02f); /* 锁住断路真实直道轴向 0 rad，而非 0.20 rad！ */
        assert(rs.omega_ref < -0.5f);               /* 立刻向右果断摆正进断路 */
    }

    /* 3. 屏幕设定断路轮速 gap_rpm = 180 rpm 时，进入断路主动按 180 rpm 控速（不论原圈速 400 rpm）。 */
    {
        TrackLapProfile lp;
        now = 0U;
        Track_StartWithRpm(&r, 400.0f);
        Track_LapDefaults(&lp);
        lp.lap1_rpm = 400U;
        lp.gap_rpm = 180U;
        Track_SetLapProfile(&r, &lp);
        o = (CarVisionObservation){0};
        o.confidence = 0.9f;
        o.valid_mask = VISION_CURVATURE_VALID;
        o.curvature_inv_m = 0.0f;
        o.sequence = 1U;
        (void)Track_Step(&r, &o, 0.30f, 0.30f, 0.005f, 0.0f, 1, 0, now += 5U);
        assert(r.straight_m >= TRACK_GAP_MIN_STRAIGHT_M);
        o.element = VISION_ELEMENT_GAP;
        o.valid_mask = 0U;
        for (unsigned i = 0; i < 3U; ++i)
        {
            ++o.sequence;
            cmd = Track_Step(&r, &o, 0, 0, 0.005f, 0, 1, 0, now += 20U);
        }
        assert(r.phase == TRACK_SEGMENT_GAP);
        assert(fabsf(cmd.target_rpm - 180.0f) < 1.5f);
    }
}

/* 环岛 RUNNING -> OUT 专用 PID 与目标转速：进入环岛后自动切入设定转速与增益，出环超时自动恢复巡航。 */
static void ring_pid_and_rpm_active_during_running_to_out(void)
{
    TrackState r;
    TrackRingParams rp;
    CarVisionObservation o = {0};
    TrackDrive cmd_norm, cmd_ring;
    unsigned i;

    Track_StartWithRpm(&r, 320.0f);
    Track_RingDefaults(&rp);
    rp.rpm = 180U;
    rp.yaw_kp_x100 = 1200U; /* 12.00 vs normal 6.00 */
    rp.k_psi_x100 = 600U;   /* 6.00 vs normal 3.20 */
    rp.k_y_x100 = 500U;     /* 5.00 vs normal 2.80 */
    Track_SetRingParams(&r, &rp);

    o.valid_mask = VISION_CURVATURE_VALID | VISION_LATERAL_VALID |
                   VISION_HEADING_VALID | VISION_TRACK_CURVATURE_VALID;
    o.confidence = 0.95f;
    o.element = VISION_ELEMENT_NONE;
    o.curvature_inv_m = 0.0f;
    o.track_curvature_inv_m = 0.0f;
    o.lateral_m = 0.0f;
    o.heading_rad = 0.0f;
    o.sequence = 1U;
    for (i = 0U; i < 20U; ++i)
    {
        ++o.sequence;
        cmd_norm = Track_Step(&r, &o, 0.005f, 0.005f, 0.005f, 0.0f, 1, 0, i * 5U);
    }
    assert(r.ring_active == 0U && fabsf(cmd_norm.target_rpm - 320.0f) < 2.0f);

    /* 比较相同误差下普通 PID 与环岛 PID 输出：环岛专用增益输出更强纠偏差速 PWM，转速切到 180 rpm。 */
    o.lateral_m = 0.05f;
    o.heading_rad = 0.15f;
    ++o.sequence;
    cmd_norm = Track_Step(&r, &o, 0.005f, 0.005f, 0.005f, 0.0f, 1, 0, 120U);

    o.element = VISION_ELEMENT_RING;
    ++o.sequence;
    cmd_ring = Track_Step(&r, &o, 0.005f, 0.005f, 0.005f, 0.0f, 1, 0, 125U);
    assert(r.ring_active == 1U);
    assert(fabsf(cmd_ring.turn_pwm) > fabsf(cmd_norm.turn_pwm) + 200.0f);

    o.lateral_m = 0.0f;
    o.heading_rad = 0.0f;
    for (i = 0U; i < 120U; ++i)
    {
        ++o.sequence;
        cmd_ring = Track_Step(&r, &o, 0.003f, 0.003f, 0.005f, 0.0f, 1, 0, 130U + i * 5U);
    }
    assert(r.ring_active == 1U && fabsf(cmd_ring.target_rpm - 180.0f) < 2.0f);

    /* 短暂丢环岛标志 100 ms (< TRACK_RING_HOLD_MS=220 ms) 保持环岛模式不抖动。 */
    o.element = VISION_ELEMENT_NONE;
    ++o.sequence;
    (void)Track_Step(&r, &o, 0.003f, 0.003f, 0.005f, 0.0f, 1, 0, 825U);
    assert(r.ring_active == 1U);

    /* 出环超过 TRACK_RING_HOLD_MS (220 ms) 自动退出环岛模式并加速恢复 320 rpm。 */
    for (i = 0U; i < 120U; ++i)
    {
        ++o.sequence;
        cmd_norm = Track_Step(&r, &o, 0.005f, 0.005f, 0.005f, 0.0f, 1, 0, 1000U + i * 5U);
    }
    assert(r.ring_active == 0U && cmd_norm.target_rpm > 280.0f);
}

static void estimated_curvature_hold(void)
{
    TrackState r;
    CarVisionObservation o = {0};
    TrackDrive cmd;

    Track_Start(&r);
    o.valid_mask = VISION_CURVATURE_VALID;
    o.confidence = 0.9f;
    o.curvature_inv_m = 0;
    o.sequence = 1;
    cmd = Track_Step(&r, &o, 0.01f, 0.01f, 0.005f, 0, 0, 0, 100);
    assert(r.phase == TRACK_SEGMENT_TRACK && !r.degraded);
    assert(r.last_measured_curve == 0 && r.last_road_ms == 100);

    o.valid_mask |= VISION_CURVATURE_ESTIMATED;
    o.curvature_inv_m = 2.0f;
    ++o.sequence;
    r.straight_m = 0.12f;
    cmd = Track_Step(&r, &o, 0.01f, 0.01f, 0.005f, 0, 0, 0, 200);
    assert(r.phase == TRACK_SEGMENT_TRACK && r.degraded);
    assert(r.last_curve > 1.9f);
    assert(r.last_measured_curve == 0);
    assert(r.last_road_ms == 100);
    assert(fabsf(r.straight_m - 0.13f) < 0.0001f);
    assert(TRACK_RPM_TO_MPS(cmd.target_rpm) > TRACK_HOLD_SPEED_MPS + 0.001f);
}

static void yellow_confirmation(void)
{
    TrackState r;
    CarVisionObservation o = {0};
    TrackDrive cmd;

    Track_Start(&r);
    o.valid_mask = VISION_CURVATURE_VALID | VISION_DISTANCE_VALID;
    o.confidence = 0.9f;
    o.element = VISION_ELEMENT_YELLOW;
    o.distance_m = 0.50f;
    o.sequence = 1;
    o.received_ms = 100;

    cmd = Track_Step(&r, &o, 0, 0, 0.005f, 0, 0, 1, 100);
    assert(r.phase == TRACK_SEGMENT_TRACK && r.yellow_frames == 1);
    assert(cmd.target_rpm > 0.0f);
    /* 单帧黄障被打断后清零，防单帧误触发。 */
    o.element = VISION_ELEMENT_NONE;
    ++o.sequence; o.received_ms = 140;
    (void)Track_Step(&r, &o, 0, 0, 0.005f, 0, 0, 1, 140);
    assert(r.phase == TRACK_SEGMENT_TRACK && r.yellow_frames == 0);

    /* 连续 2 帧确认黄障立即切入 F407 200Hz 陀螺固定角度右绕。 */
    o.element = VISION_ELEMENT_YELLOW;
    ++o.sequence; o.received_ms = 180;
    (void)Track_Step(&r, &o, 0, 0, 0.005f, 0, 0, 1, 180);
    assert(r.phase == TRACK_SEGMENT_TRACK && r.yellow_frames == 1);
    ++o.sequence; o.received_ms = 220;
    (void)Track_Step(&r, &o, 0, 0, 0.005f, 0, 0, 1, 220);
    assert(r.phase == TRACK_SEGMENT_BYPASS);
}

static void fault_reason_period(void)
{
    TrackState r;
    Track_Start(&r);
    (void)Track_Step(&r, NULL, 0, 0, 0.0f, 0, 0, 1, 0);
    assert(r.phase == TRACK_SEGMENT_FAULT);
    assert(r.fault_reason == TRACK_FAULT_PERIOD);
}

/* 去除莫名其妙的故障锁死：dt 抖动 (20ms)、GAP 超时/超距、BYPASS 超时、RED 超时均平滑放行回巡线。 */
static void no_spurious_fault_traps(void)
{
    TrackState r;
    CarVisionObservation o = {0};
    TrackDrive cmd;

    /* 1. 控制周期短暂卡顿 20 ms (> 15.1 ms) 不应锁故障，只限幅 dt 继续循线。 */
    Track_StartWithRpm(&r, 260.0f);
    o.valid_mask = VISION_CURVATURE_VALID;
    o.confidence = 0.9f;
    o.curvature_inv_m = 0.5f;
    o.sequence = 1U;
    cmd = Track_Step(&r, &o, 0.01f, 0.01f, 0.020f, 0.0f, 1, 0, 20U);
    assert(r.phase == TRACK_SEGMENT_TRACK && cmd.target_rpm > 0.0f);

    /* 2. GAP 超距 (> 2.2 m) 平滑返回正常巡线重新抓线，绝不进 TRACK_SEGMENT_FAULT。 */
    Track_StartWithRpm(&r, 260.0f);
    r.phase = TRACK_SEGMENT_GAP;
    r.entry = 0.0f;
    r.distance = 2.30f;
    r.entered_ms = 0U;
    cmd = Track_Step(&r, &o, 0.004f, 0.004f, 0.005f, 0.0f, 1, 0, 500U);
    assert(r.phase == TRACK_SEGMENT_TRACK && cmd.target_rpm > 0.0f);

    /* 3. BYPASS 超时 (> TRACK_BYPASS_TIMEOUT_MS) 平滑交回视觉巡线，绝不锁故障停车。 */
    Track_StartWithRpm(&r, 260.0f);
    r.phase = TRACK_SEGMENT_BYPASS;
    r.bypass_stage = TRACK_BYPASS_PASS;
    r.entered_ms = 0U;
    r.obstacle_m = 0.50f;
    r.goal_m = 0.80f;
    cmd = Track_Step(&r, &o, 0.004f, 0.004f, 0.005f, 0.0f, 1, 0, TRACK_BYPASS_TIMEOUT_MS + 100U);
    assert(r.phase == TRACK_SEGMENT_TRACK && r.bypass_stage == TRACK_BYPASS_NONE && cmd.target_rpm > 0.0f);

    /* 4. RED 停车超时自动放行回巡线，绝不锁故障。 */
    Track_StartWithRpm(&r, 260.0f);
    r.phase = TRACK_SEGMENT_RED;
    r.entered_ms = 0U;
    (void)Track_Step(&r, &o, 0.0f, 0.0f, 0.005f, 0.0f, 1, 0, TRACK_RED_TIMEOUT_MS + 100U);
    assert(r.phase == TRACK_SEGMENT_TRACK);
}

/* 复合导航（赛道曲率前馈 + 偏航角/横向角与惯导增量融合 + 四维速度协同 + 混控抗饱和）。 */
static void stanley_feedforward_and_speed_synergy(void)
{
    TrackState r;
    CarVisionObservation o = {0};
    TrackDrive cmd;
    Car_Core car;
    unsigned i;
    (void)cmd;

    /* 1. 直道初始左偏 +0.10 m：STM32 200 Hz 积分模拟车体走过 1.2 m，横偏稳定收敛至 < 1.5 cm。 */
    {
        float lat = 0.10f;
        float hdg = 0.0f;
        float v = TRACK_RPM_TO_MPS(300.0f);
        float omega = 0.0f;

        Track_StartWithRpm(&r, 300.0f);
    set_floor_low(&r);
        o.valid_mask = VISION_CURVATURE_VALID | VISION_LATERAL_VALID |
                       VISION_HEADING_VALID | VISION_TRACK_CURVATURE_VALID;
        o.confidence = 1.0f;
        o.track_curvature_inv_m = 0.0f;
        /* 直道：前瞻曲率只含横偏/航向纠偏分量（L≈0.5 m 纯跟踪，κ≈-2(e+Lψ)/L²）；
         * 横偏收敛后前瞻曲率同步归零，避免把“纠偏量”当成赛道前馈。 */
        o.curvature_inv_m = -8.0f * lat;

        for (i = 0; i < 240U; ++i)
        {
            float dl = (v - 0.5f * TRACK_WIDTH_M * omega) * 0.005f;
            float dr = (v + 0.5f * TRACK_WIDTH_M * omega) * 0.005f;
            const CarVisionObservation *frame = NULL;
            if (i % 8U == 0U)
            {
                ++o.sequence;
                o.lateral_m = lat;
                o.heading_rad = hdg;
                o.curvature_inv_m = -8.0f * (lat + 0.5f * hdg);
                frame = &o;
            }
            cmd = Track_Step(&r, frame, dl, dr, 0.005f, omega, 1, 0, i * 5U);
            omega = r.omega_ref;
            hdg += omega * 0.005f;
            lat += v * sinf(hdg) * 0.005f;
        }
        assert(r.est_pose_valid == 1U);
        assert(fabsf(lat) < 0.015f && fabsf(hdg) < 0.03f);
        assert(fabsf(r.est_lateral_m - lat) < 0.01f);
    }

    /* 2. 左弯 (k_track = 4.0 /m) + 20 ms 视觉处理延迟：惯导扣除 k_track*ds 后，偏航与横偏贴线不飘。 */
    {
        float k_path = 4.0f;
        float v_sim = 0.72f;
        float omega_sim = v_sim * k_path;
        float lat_hist[12] = {0};
        float hdg_hist[12] = {0};

        Track_StartWithRpm(&r, 400.0f);
    set_floor_low(&r);
        o.valid_mask = VISION_CURVATURE_VALID | VISION_LATERAL_VALID |
                       VISION_HEADING_VALID | VISION_TRACK_CURVATURE_VALID;
        o.confidence = 1.0f;
        o.track_curvature_inv_m = k_path;
        o.curvature_inv_m = k_path;
        o.processing_age_ms = 20U; /* 20 ms + 15 ms 固定 = 35 ms (7 拍) */

        for (i = 0; i < 80U; ++i)
        {
            float dl = (v_sim - 0.5f * TRACK_WIDTH_M * omega_sim) * 0.005f;
            float dr = (v_sim + 0.5f * TRACK_WIDTH_M * omega_sim) * 0.005f;
            const CarVisionObservation *frame = NULL;
            lat_hist[i % 12U] = 0.0f;
            hdg_hist[i % 12U] = 0.0f;
            if (i >= 8U && i % 8U == 0U)
            {
                unsigned idx_lag = (i - 7U) % 12U;
                ++o.sequence;
                o.lateral_m = lat_hist[idx_lag];
                o.heading_rad = hdg_hist[idx_lag];
                frame = &o;
            }
            cmd = Track_Step(&r, frame, dl, dr, 0.005f, omega_sim, 1, 0, i * 5U);
        }
        assert(fabsf(r.est_heading_rad) < 0.05f && fabsf(r.est_lateral_m) < 0.03f);
        assert(fabsf(r.omega_ref - omega_sim) < 0.35f);
        /* k_track=4.0，按 sqrt(4.5/4) 限速。 */
        assert(r.speed_cmd > 1.05f && r.speed_cmd < 1.07f);
    }

    /* 3. U 型急弯 k=8，限速 0.75 m/s，出弯加速慢于入弯制动。 */
    {
        float v_brake, v_after_down, v_after_up;
        Track_StartWithRpm(&r, 450.0f);
    set_floor_low(&r);
        o.valid_mask = VISION_CURVATURE_VALID | VISION_LATERAL_VALID |
                       VISION_HEADING_VALID | VISION_TRACK_CURVATURE_VALID;
        o.track_curvature_inv_m = 0.0f;
        o.curvature_inv_m = 0.0f;
        o.lateral_m = 0.0f;
        o.heading_rad = 0.0f;
        o.processing_age_ms = 0U;
        ++o.sequence;
        (void)Track_Step(&r, &o, 0.007f, 0.007f, 0.005f, 0.0f, 1, 0, 0);
        v_brake = r.speed_cmd;

        o.track_curvature_inv_m = 8.0f;
        o.curvature_inv_m = 8.0f;
        ++o.sequence;
        (void)Track_Step(&r, &o, 0.006f, 0.006f, 0.005f, 0.0f, 1, 0, 5);
        v_after_down = r.speed_cmd;
        for (i = 2U; i < 60U; ++i)
        {
            ++o.sequence;
            (void)Track_Step(&r, &o, 0.0025f, 0.0025f, 0.005f, 0.0f, 1, 0, i * 5U);
        }
        assert(v_brake - v_after_down > 0.015f); /* 6.5 m/s^2 * 0.005 s = 0.0325 m/s */
        assert(r.speed_cmd > 0.74f && r.speed_cmd < 0.76f);

        v_after_up = r.speed_cmd;
        o.track_curvature_inv_m = 0.0f;
        o.curvature_inv_m = 0.0f;
        ++o.sequence;
        (void)Track_Step(&r, &o, 0.0025f, 0.0025f, 0.005f, 0.0f, 1, 0, 300);
        assert(r.speed_cmd - v_after_up <= TRACK_ACCEL_UP_MPS2 * 0.005f + 1e-4f);
        assert((v_brake - v_after_down) > (r.speed_cmd - v_after_up));
    }

    /* 4. 高速外轮削顶后内轮同步扣 excess：k_out=0.5/k_in=1.5、turn=5000 期望差速 10000，
     *    外轮10000+内轮0 正好打满物理差速上限；积分同时被动态预算压回。 */
    Car_Init(&car);
    Car_SetDiffGains(&car, 0.50f, 1.50f);
    assert(Car_StartRace(&car));
    car.pid_avg.integral = 4000.0f;
    Car_RaceDirect(&car, 800.0f, 5000.0f, (float[2]){0.0f, 800.0f});
    Car_Tick(&car, 0, 0);
    assert(car.pid_avg.integral < 4000.0f);
    assert(fabsf(car.output[1] - BOARD_PWM_LIMIT) < 1.0f);
    assert(fabsf(car.output[0]) < 1e-4f);
    assert(fabsf((car.output[1] - car.output[0]) - 10000.0f) < 1.0f);
}

static void runtime_nav_params_override(void)
{
    TrackState r;
    TrackNavParams np;
    TrackDrive cmd0, cmd1;
    CarVisionObservation o = {0};

    /* 1. 菜单 Kd 运行时生效：陀螺台阶瞬态时 Kd=50 比 Kd=0 对 turn_pwm 有明显负阻尼抑制。 */
    Track_Start(&r);
    Track_NavDefaults(&np);
    np.curve_min_outer_rpm = 100U;
    np.gyro_kd_x100 = 0U;
    Track_SetNavParams(&r, &np);
    (void)Track_BenchStep(&r, 0.5f, 0.0f, 0.0f, 1, 0.005f);
    cmd0 = Track_BenchStep(&r, 0.5f, 0.0f, 0.5f, 1, 0.005f);

    Track_Start(&r);
    np.gyro_kd_x100 = 5000U;
    Track_SetNavParams(&r, &np);
    (void)Track_BenchStep(&r, 0.5f, 0.0f, 0.0f, 1, 0.005f);
    cmd1 = Track_BenchStep(&r, 0.5f, 0.0f, 0.5f, 1, 0.005f);
    assert(cmd1.turn_pwm < cmd0.turn_pwm - 100.0f);

    /* 大范围陀螺微分阻尼 Kd=5000.00：生效且放开至硬件满量程 ±10000 PWM 不被提前人为限幅。 */
    Track_Start(&r);
    np.gyro_kd_x100 = 500000U;
    Track_SetNavParams(&r, &np);
    (void)Track_BenchStep(&r, 0.5f, 0.0f, 0.0f, 1, 0.005f);
    cmd1 = Track_BenchStep(&r, 0.5f, 0.0f, 0.5f, 1, 0.005f);
    assert(cmd1.turn_pwm < -9000.0f && cmd1.turn_pwm >= -TRACK_GYRO_PWM_LIMIT - 1e-3f);

    /* 高速直道与弯道均不再做 1500 PWM 人为软限幅，直接输出完整角速度环差速（受硬件 ±10000 约束）。 */
    Track_Start(&r);
    np.gyro_kd_x100 = 500000U;
    Track_SetNavParams(&r, &np);
    (void)Track_BenchStep(&r, 2.4f, 0.0f, 0.0f, 1, 0.005f);
    cmd1 = Track_BenchStep(&r, 2.4f, 0.0f, 0.30f, 1, 0.005f);
    assert(cmd1.turn_pwm < -5000.0f && cmd1.turn_pwm >= -TRACK_GYRO_PWM_LIMIT - 1e-3f);

    /* 2. 关闭复合导航 + 清零回退航向锁 Kp -> 纯前馈 ω_ref = v·κ，方便独立标定角速度内环。 */
    Track_StartWithRpm(&r, 300.0f);
    Track_NavDefaults(&np);
    np.curve_min_outer_rpm = 100U;
    np.stanley_enable = 0U;
    np.heading_kp_x100 = 0U;
    Track_SetNavParams(&r, &np);
    o.valid_mask = VISION_CURVATURE_VALID | VISION_LATERAL_VALID |
                   VISION_HEADING_VALID | VISION_TRACK_CURVATURE_VALID;
    o.curvature_inv_m = 1.0f;
    o.track_curvature_inv_m = 1.0f;
    o.lateral_m = 0.05f;
    o.heading_rad = 0.15f;
    o.confidence = 1.0f;
    o.sequence = 1U;
    (void)Track_Step(&r, &o, 0.005f, 0.005f, 0.005f, 0.0f, 1, 0, 0);
    o.sequence = 2U;
    (void)Track_Step(&r, &o, 0.004f, 0.006f, 0.005f, 0.2f, 1, 0, 5);
    assert(fabsf(r.omega_ref - r.speed_cmd * 1.0f) < 0.05f);

    /* 3. 在线调低侧向加速度上限：k=4、a_lat=5 时限速 sqrt(5/4)=1.118 m/s。 */
    Track_StartWithRpm(&r, 800.0f);
    Track_NavDefaults(&np);
    np.curve_min_outer_rpm = 100U;
    np.ay_max_x100 = 500U; /* a_lat_limit=5.0 m/s² */
    Track_SetNavParams(&r, &np);
    o.curvature_inv_m = 4.0f;
    o.track_curvature_inv_m = 4.0f;
    o.lateral_m = 0.0f;
    o.heading_rad = 0.0f;
    o.sequence = 3U;
    for (unsigned si = 0U; si < 80U; ++si)
    {
        ++o.sequence;
        (void)Track_Step(&r, &o, 0.005f, 0.005f, 0.005f, 0.0f, 1, 0, si * 5U);
    }
    assert(r.speed_cmd > 1.10f && r.speed_cmd < 1.13f);

    /* 3b. 外轮最低/最高轮速窗口已删除：关闭曲率降速时不再受旧外轮限制影响。 */
    {
        const float v800 = TRACK_RPM_TO_MPS(800.0f);
        Track_StartWithRpm(&r, 800.0f);
        Track_NavDefaults(&np);
        np.curve_slow_enable = 0U;
        np.curve_min_outer_rpm = 500U;
        np.curve_max_outer_rpm = 650U;
        Track_SetNavParams(&r, &np);
        o.valid_mask = VISION_CURVATURE_VALID | VISION_LATERAL_VALID |
                       VISION_HEADING_VALID | VISION_TRACK_CURVATURE_VALID;
        o.curvature_inv_m = 0.36f;
        o.track_curvature_inv_m = 0.36f;
        o.lateral_m = 0.0f;
        o.heading_rad = 0.0f;
        ++o.sequence;
        (void)Track_Step(&r, &o, 0.005f, 0.005f, 0.005f, 0.0f, 1, 0, 0);
        assert(fabsf(r.speed_cmd - v800) < 0.01f);
    }

    /* 4. 急弯降速开关=0 时，单环(stanley=0, yaw=0)过 k=10/m U形急弯严格保持 300 rpm 恒速，绝不掉速卡死。 */
    {
        TrackDrive cmd;
        Track_StartWithRpm(&r, 300.0f);
        Track_NavDefaults(&np);
    np.curve_min_outer_rpm = 100U;
        np.stanley_enable = 0U;
        np.curve_slow_enable = 0U;
        Track_SetNavParams(&r, &np);
        r.yaw_enable = 0U;
        o.valid_mask = VISION_CURVATURE_VALID;
        o.curvature_inv_m = 10.0f;
        o.confidence = 1.0f;
        o.sequence = 4U;
        cmd = Track_Step(&r, &o, 0.005f, 0.005f, 0.005f, 0.0f, 1, 0, 0);
        assert(r.speed_cmd >= TRACK_RPM_TO_MPS(300.0f) - 0.01f);
        assert(fabsf(cmd.target_rpm - 300.0f) < 1.0f);
    }

    /* 5. k=2.5 按 sqrt(4.5/2.5) 限速，不受旧外轮窗口影响。 */
    Track_StartWithRpm(&r, 800.0f);
    Track_NavDefaults(&np);
    np.curve_slow_enable = 1U;
    np.curve_min_outer_rpm = 500U;
    np.curve_max_outer_rpm = 650U;
    Track_SetNavParams(&r, &np);
    o.valid_mask = VISION_CURVATURE_VALID | VISION_LATERAL_VALID |
                   VISION_HEADING_VALID | VISION_TRACK_CURVATURE_VALID;
    o.curvature_inv_m = 2.5f;
    o.track_curvature_inv_m = 2.5f;
    o.lateral_m = 0.0f;
    o.heading_rad = 0.0f;
    o.sequence = 5U;
    for (unsigned step_i = 0; step_i < 80U; ++step_i)
    {
        ++o.sequence;
        (void)Track_Step(&r, &o, 0.003f, 0.003f, 0.005f, 0.0f, 1, 0, step_i * 5U);
    }
    assert(r.speed_cmd > 1.33f && r.speed_cmd < 1.35f);
}

static void hairpin_transition_no_counter_steer(void)
{
    TrackState r;
    CarVisionObservation o = {0};
    TrackDrive cmd;
    unsigned i;

    /* 1. Stanley 直道切单边左发卡弯（bit2 有效但 bit0|bit1|bit5 清零）：当拍释放 est_pose_valid，200 ms 内绝不反打。 */
    Track_StartWithRpm(&r, 300.0f);
    o.valid_mask = VISION_CURVATURE_VALID | VISION_LATERAL_VALID |
                   VISION_HEADING_VALID | VISION_TRACK_CURVATURE_VALID;
    o.confidence = 1.0f;
    o.curvature_inv_m = 0.0f;
    o.track_curvature_inv_m = 0.0f;
    o.lateral_m = 0.0f;
    o.heading_rad = 0.0f;
    o.sequence = 1U;
    (void)Track_Step(&r, &o, 0.005f, 0.005f, 0.005f, 0.0f, 1, 0, 0U);
    assert(r.est_pose_valid == 1U);

    o.valid_mask = VISION_CURVATURE_VALID;
    o.curvature_inv_m = 2.5f;
    o.track_curvature_inv_m = 0.0f;
    for (i = 0U; i < 40U; ++i)
    {
        if (i % 6U == 0U) ++o.sequence;
        cmd = Track_Step(&r, (i % 6U == 0U) ? &o : NULL,
                         0.004f, 0.006f, 0.005f, 1.0f, 1, 0, 5U + i * 5U);
        assert(r.est_pose_valid == 0U);
        assert(r.omega_ref > 1.0f);
        assert(cmd.turn_pwm > 400.0f);
    }

    /* 2. Stanley 直道进短内边右发卡弯（bit0|bit1|bit2 有效但丢 bit5）：立即回退 Pure Pursuit，不按 k_track=0 反打。 */
    Track_StartWithRpm(&r, 300.0f);
    o.valid_mask = VISION_CURVATURE_VALID | VISION_LATERAL_VALID |
                   VISION_HEADING_VALID | VISION_TRACK_CURVATURE_VALID;
    o.curvature_inv_m = 0.0f;
    o.track_curvature_inv_m = 0.0f;
    o.sequence = 1U;
    (void)Track_Step(&r, &o, 0.005f, 0.005f, 0.005f, 0.0f, 1, 0, 0U);
    assert(r.est_pose_valid == 1U);

    o.valid_mask = VISION_CURVATURE_VALID | VISION_LATERAL_VALID | VISION_HEADING_VALID;
    o.curvature_inv_m = -2.5f;
    o.track_curvature_inv_m = 0.0f;
    for (i = 0U; i < 40U; ++i)
    {
        if (i % 6U == 0U) ++o.sequence;
        cmd = Track_Step(&r, (i % 6U == 0U) ? &o : NULL,
                         0.006f, 0.004f, 0.005f, -1.0f, 1, 0, 5U + i * 5U);
        assert(r.track_curve_valid == 0U);
        assert(r.omega_ref < -1.0f);
        assert(cmd.turn_pwm < -400.0f);
    }

    /* 3. 直道刚入发卡弯（近端 k_track=0.1 仍平但远端 curve_cmd=+2.5）：提前引入前馈提前入弯。 */
    Track_StartWithRpm(&r, 300.0f);
    o.valid_mask = VISION_CURVATURE_VALID | VISION_LATERAL_VALID |
                   VISION_HEADING_VALID | VISION_TRACK_CURVATURE_VALID;
    o.track_curvature_inv_m = 0.0f;
    o.curvature_inv_m = 0.0f;
    o.lateral_m = 0.0f;
    o.heading_rad = 0.0f;
    for (i = 0U; i < 12U; ++i)
    {
        ++o.sequence;
        (void)Track_Step(&r, &o, 0.005f, 0.005f, 0.005f, 0.0f, 1, 0, i * 5U);
    }
    o.track_curvature_inv_m = 0.1f;
    o.curvature_inv_m = 2.5f;
    ++o.sequence;
    cmd = Track_Step(&r, &o, 0.005f, 0.005f, 0.005f, 0.0f, 1, 0, 60U);
    assert(r.est_pose_valid == 1U && r.omega_ref > 1.5f && cmd.turn_pwm > 500.0f);
}

/* 彻底删除里程计圈与里程完赛：哪怕跑满 200 m 不见斑马线也绝不切第二圈、绝不完赛停车。 */
static void lap2_no_odometer_slowdown(void)
{
    TrackState r;
    CarVisionObservation o = {0};
    unsigned i;
    float v_lap1;

    Track_StartWithRpm(&r, 300.0f);
    o.valid_mask = VISION_CURVATURE_VALID;
    o.confidence = 1.0f;
    o.element = VISION_ELEMENT_NONE;
    o.curvature_inv_m = 0.0f;
    o.sequence = 1U;
    (void)Track_Step(&r, &o, 0.005f, 0.005f, 0.005f, 0.0f, 1, 0, 0U);
    v_lap1 = r.speed_cmd;
    assert(r.lap == 1U && v_lap1 > 1.00f);

    /* 累计里程超过 3.6 圈（200 m）未见斑马线：仍停在第 1 圈、绝不误完赛停车。 */
    r.distance = 200.0f;
    for (i = 0U; i < 20U; ++i)
    {
        ++o.sequence;
        (void)Track_Step(&r, &o, 0.005f, 0.005f, 0.005f, 0.0f, 1, 0, 5U + i * 5U);
    }
    assert(r.lap == 1U && r.phase == TRACK_SEGMENT_TRACK);
    assert(fabsf(r.speed_cmd - v_lap1) < 0.01f);

    /* Track_StartAtLap 直接第 2 圈起步：即使跑满 200 m 同样不按里程完赛，仍全速巡航。 */
    Track_StartAtLap(&r, 300.0f, 2U);
    r.distance = 200.0f;
    ++o.sequence;
    (void)Track_Step(&r, &o, 0.005f, 0.005f, 0.005f, 0.0f, 1, 0, 0U);
    assert(r.lap == 2U && r.phase == TRACK_SEGMENT_TRACK && fabsf(r.speed_cmd - v_lap1) < 0.01f);
}

/* 纯斑马线计圈与完赛：首次确认锁存最前端距离、全程不减速、过第 2 条车尾切二圈速、过第 3 条车尾完赛停车。 */
static void zebra_signal_deceleration_and_lap_count(void)
{
    TrackState r;
    CarVisionObservation o = {0};
    TrackDrive cmd;
    float v_lap1;
    unsigned i;

    Track_StartWithRpm(&r, 340.0f);
    Track_SetLapRpms(&r, 340.0f, 220.0f);
    r.profile.sudoku_entry_back_cm = 0U; /* 本节只验证斑马线计圈/完赛，不插入首次进区后退 */
    o.valid_mask = VISION_CURVATURE_VALID | VISION_DISTANCE_VALID;
    o.confidence = 0.9f;
    o.element = VISION_ELEMENT_NONE;
    o.curvature_inv_m = 0.0f;
    o.distance_m = 0.0f;
    o.sequence = 1U;
    cmd = Track_Step(&r, &o, 0.005f, 0.005f, 0.005f, 0.0f, 1, 0, 0U);
    v_lap1 = r.speed_cmd;
    assert(v_lap1 > 1.10f && !r.zebra_active && fabsf(cmd.target_rpm - 340.0f) < 1.5f);

    /* 第 1 条斑马线（起跑线）：仅 1 帧不确认。 */
    o.element = VISION_ELEMENT_FINISH;
    o.distance_m = 0.50f;
    o.received_ms = 40U;
    ++o.sequence;
    (void)Track_Step(&r, &o, 0.005f, 0.005f, 0.005f, 0.0f, 1, 0, 40U);
    assert(r.zebra_frames == 1U && !r.zebra_active);

    /* 第 2 帧确认：锁存到斑马线最前端距离 0.50 m，绝不减速。 */
    o.received_ms = 80U;
    ++o.sequence;
    cmd = Track_Step(&r, &o, 0.005f, 0.005f, 0.005f, 0.0f, 1, 0, 80U);
    assert(r.zebra_active == 1U);
    assert(fabsf(cmd.target_rpm - 340.0f) < 1.5f);
    assert(r.zebra_seen_valid == 1U && fabsf(r.zebra_seen_far_m - 0.50f) < 1e-4f);

    /* 近距画面裁切误报（<0.32 m）绝不覆盖已锁存的最前端坐标。 */
    o.distance_m = 0.12f;
    o.received_ms = 100U;
    ++o.sequence;
    (void)Track_Step(&r, &o, 0.005f, 0.005f, 0.005f, 0.0f, 1, 0, 100U);
    assert(fabsf(r.zebra_seen_far_m - 0.50f) < 1e-4f);

    /* 斑马线期间短暂误报 GAP 绝不误切入断路盲走。 */
    r.straight_m = 0.50f;
    o.valid_mask = VISION_CURVATURE_VALID;
    o.element = VISION_ELEMENT_GAP;
    o.received_ms = 120U;
    ++o.sequence;
    (void)Track_Step(&r, &o, 0.0f, 0.0f, 0.005f, 0.0f, 1, 0, 120U);
    assert(r.phase == TRACK_SEGMENT_TRACK);

    /* 车尾越过第 1 条斑马线最前端（0.50 + 车尾 0.20 + 余量 0.05 = 0.75 m）：过线计数=1，保持第 1 圈与 340 rpm。 */
    r.distance += 0.80f;
    o.valid_mask = VISION_CURVATURE_VALID | VISION_DISTANCE_VALID;
    o.element = VISION_ELEMENT_NONE;
    o.received_ms = 160U;
    ++o.sequence;
    cmd = Track_Step(&r, &o, 0.0f, 0.0f, 0.005f, 0.0f, 1, 0, 160U);
    assert(r.zebra_cross_count == 1U && r.lap == 1U && fabsf(cmd.target_rpm - 340.0f) < 1.5f);

    /* 第 2 条斑马线（任意短跑道 10 m 处，不受 41.3 m 里程门槛限制）：
     * 刚识别时锁存最前端（远边）距离 0.80 m；必须等车尾完全越过远边
     * （0.80 + 车尾 0.20 + 余量 0.05 = 1.05 m）才恰好切入第 2 圈并进 5 s 低速寻数独！ */
    r.distance = 10.0f;
    o.element = VISION_ELEMENT_FINISH;
    o.distance_m = 0.80f;
    o.received_ms = 600U;
    ++o.sequence;
    (void)Track_Step(&r, &o, 0.005f, 0.005f, 0.005f, 0.0f, 1, 0, 600U);
    o.received_ms = 640U;
    ++o.sequence;
    cmd = Track_Step(&r, &o, 0.005f, 0.005f, 0.005f, 0.0f, 1, 0, 640U);
    assert(r.zebra_seen_valid == 1U && r.lap == 1U && fabsf(cmd.target_rpm - 340.0f) < 1.5f);

    /* 走了 0.95 m（< 1.05 m，车尾尚未越过最前端）：仍保持第 1 圈 340 rpm。 */
    r.distance += 0.95f;
    o.element = VISION_ELEMENT_NONE;
    o.received_ms = 700U;
    ++o.sequence;
    cmd = Track_Step(&r, &o, 0.0f, 0.0f, 0.005f, 0.0f, 1, 0, 700U);
    assert(r.zebra_cross_count == 1U && r.lap == 1U && fabsf(cmd.target_rpm - 340.0f) < 1.5f);

    /* 再走 0.15 m（累计 1.10 m >= 1.05 m，车尾完全越过第 2 条斑马线）：恰好计入第 2 圈并启动 5 s 低速寻数独。 */
    r.distance += 0.15f;
    o.received_ms = 720U;
    ++o.sequence;
    cmd = Track_Step(&r, &o, 0.0f, 0.0f, 0.005f, 0.0f, 1, 0, 720U);
    assert(r.zebra_cross_count == 2U && r.lap == 2U && r.phase == TRACK_SEGMENT_TRACK);
    assert(r.sudoku_stage == TRACK_SUDOKU_SEARCH && r.sudoku_zone_active == 1U);
    assert(fabsf(r.lap2_start_m - r.distance) < 1e-3f);
    /* 5 s 低速搜索无结果后恢复第 2 圈设定转速 220 rpm。 */
    for (i = 0U; i < 1150U; ++i)
    {
        o.received_ms = 725U + i * 5U;
        ++o.sequence;
        cmd = Track_Step(&r, &o, 0.004f, 0.004f, 0.005f, 0.0f, 1, 0, 725U + i * 5U);
    }
    assert(r.lap == 2U && r.sudoku_stage == TRACK_SUDOKU_OFF && fabsf(cmd.target_rpm - 220.0f) < 1.5f);

    /* 第 3 条斑马线（任意短跑道 20 m 处）：刚识别到即锁存最前端距离 0.70 m；
     * 车尾未过前保持 220 rpm 不减速；车尾刚过最前端（>= 0.70 + 0.25 = 0.95 m）立刻完赛停车！ */
    r.distance = 20.0f;
    o.element = VISION_ELEMENT_ZEBRA;
    o.distance_m = 0.70f;
    o.received_ms = 7000U;
    ++o.sequence;
    (void)Track_Step(&r, &o, 0.004f, 0.004f, 0.005f, 0.0f, 1, 0, 7000U);
    o.received_ms = 7040U;
    ++o.sequence;
    cmd = Track_Step(&r, &o, 0.004f, 0.004f, 0.005f, 0.0f, 1, 0, 7040U);
    assert(r.zebra_seen_valid == 1U && r.phase == TRACK_SEGMENT_TRACK && fabsf(cmd.target_rpm - 220.0f) < 1.5f);

    /* 走 0.85 m（车尾尚未越过最前端）：仍继续跑 220 rpm，不提前停在斑马线上。 */
    r.distance += 0.85f;
    o.element = VISION_ELEMENT_NONE;
    o.received_ms = 7100U;
    ++o.sequence;
    cmd = Track_Step(&r, &o, 0.0f, 0.0f, 0.005f, 0.0f, 1, 0, 7100U);
    assert(r.phase == TRACK_SEGMENT_TRACK && r.zebra_cross_count == 2U && fabsf(cmd.target_rpm - 220.0f) < 1.5f);

    /* 再走 0.15 m（累计 1.00 m >= 0.95 m，车尾完全越过第 3 条斑马线最前端）：立即完赛停车！ */
    r.distance += 0.15f;
    o.received_ms = 7120U;
    ++o.sequence;
    cmd = Track_Step(&r, &o, 0.0f, 0.0f, 0.005f, 0.0f, 1, 0, 7120U);
    assert(r.zebra_cross_count == 3U && r.phase == TRACK_SEGMENT_FINISHED);
    assert(cmd.target_rpm == 0.0f && cmd.turn_pwm == 0.0f && cmd.rpm[0] == 0.0f && cmd.rpm[1] == 0.0f);
}

/* 黄/红路障精确识别：无距离位/单边遮挡识别、预减速、三段式绕障与视觉接管、红障多帧防抖与防重触发锁。 */
static void precise_yellow_and_red_obstacles(void)
{
    TrackState r;
    CarVisionObservation o = {0};
    TrackDrive cmd;
    unsigned i;

    /* 1. 黄障无距离位 + 单边补线遮挡（bit4）：连续 2 帧确认并切入 200Hz 陀螺固定角度右绕 OUT 阶段。 */
    Track_StartWithRpm(&r, 300.0f);
    o.valid_mask = VISION_CURVATURE_VALID | VISION_CURVATURE_ESTIMATED;
    o.confidence = 0.70f;
    o.element = VISION_ELEMENT_YELLOW;
    o.sequence = 1U;
    (void)Track_Step(&r, &o, 0.004f, 0.004f, 0.005f, 0.0f, 1, 0, 100U);
    assert(r.phase == TRACK_SEGMENT_TRACK && r.yellow_frames == 1U);
    /* 帧间短暂无新帧（o=NULL, <200 ms）不误清确认计数。 */
    (void)Track_Step(&r, NULL, 0.004f, 0.004f, 0.005f, 0.0f, 1, 0, 105U);
    assert(r.yellow_frames == 1U);
    ++o.sequence;
    (void)Track_Step(&r, &o, 0.004f, 0.004f, 0.005f, 0.0f, 1, 0, 140U);
    assert(r.phase == TRACK_SEGMENT_BYPASS && r.bypass_stage == TRACK_BYPASS_OUT);
    assert(fabsf(r.obstacle_m - TRACK_YELLOW_DEFAULT_DIST_M) < 1e-4f);

    /* 2. 识别到黄障主动降至屏幕可调目标转速 yellow_rpm + 纯陀螺三段紧凑右绕 + 严格拉直回正 (<4.9°) + 出障急弯缓冲。 */
    Track_StartWithRpm(&r, 300.0f);
    {
        TrackLapProfile lp;
        Track_LapDefaults(&lp);
        lp.lap1_rpm = 300U;
        lp.yellow_rpm = 150U;
        Track_SetLapProfile(&r, &lp);
    }
    o.valid_mask = VISION_CURVATURE_VALID | VISION_DISTANCE_VALID | VISION_TRACK_CURVATURE_VALID;
    o.confidence = 0.85f;
    o.element = VISION_ELEMENT_YELLOW;
    o.track_curvature_inv_m = 2.2f; /* 模拟刚出 90° 左弯残留的赛道曲率，验证绝不扭歪 entry_yaw 导致左甩！ */
    o.distance_m = 1.10f;
    o.sequence = 1U;
    (void)Track_Step(&r, &o, 0.005f, 0.005f, 0.005f, 0.0f, 1, 0, 0U);
    ++o.sequence;
    for (i = 0U; i < 40U; ++i)
    {
        if (i % 8U == 0U) ++o.sequence;
        (void)Track_Step(&r, (i % 8U == 0U) ? &o : NULL, 0.004f, 0.004f, 0.005f, 0.0f, 1, 0, 5U + i * 5U);
    }
    assert(r.phase == TRACK_SEGMENT_TRACK && r.obs_approach == TRACK_APPROACH_YELLOW);
    /* 识别到黄障立即主动平滑降至设定目标转速 150 rpm (≈0.51 m/s)。 */
    assert(fabsf(r.speed_cmd - TRACK_RPM_TO_MPS(150.0f)) < 0.05f);

    /* 逼近至 0.65 m 连续 2 帧触发纯陀螺右绕，验证全程保持 150 rpm、向右偏移 >=0.21 m、严格回正 (<4.9°) 且出障保持缓冲。 */
    o.distance_m = 0.65f;
    for (i = 0U; i < 2U; ++i)
    {
        ++o.sequence;
        (void)Track_Step(&r, &o, 0.002f, 0.002f, 0.005f, 0.0f, 1, 0, 240U + i * 40U);
    }
    assert(r.phase == TRACK_SEGMENT_BYPASS && r.bypass_stage == TRACK_BYPASS_OUT);
    {
        int saw_pass = 0, saw_return = 0;
        float dl = 0.0f, dr = 0.0f, min_signed_offset = 0.0f, max_left_offset = 0.0f;
        float rejoin_heading = 99.0f;
        o.valid_mask = VISION_CURVATURE_VALID | VISION_LATERAL_VALID;
        o.element = VISION_ELEMENT_NONE;
        o.lateral_m = 0.02f;
        for (i = 0U; i < 1600U && r.phase == TRACK_SEGMENT_BYPASS; ++i)
        {
            const CarVisionObservation *frame = NULL;
            if (i % 8U == 0U) { ++o.sequence; frame = &o; }
            cmd = Track_Step(&r, frame, dl, dr, 0.005f, 0.0f, 0, 0, 360U + i * 5U);
            assert(cmd.target_rpm <= 156.0f && cmd.target_rpm >= 144.0f); /* 绕障全程严格贴合黄障目标转速 150 rpm */
            if (r.bypass_stage == TRACK_BYPASS_PASS) saw_pass = 1;
            if (r.bypass_stage == TRACK_BYPASS_RETURN) saw_return = 1;
            if (r.offset < min_signed_offset) min_signed_offset = r.offset;
            if (r.offset > max_left_offset) max_left_offset = r.offset;
            rejoin_heading = fabsf(r.yaw - r.entry_yaw);
            dl = cmd.rpm[0] * 0.005f * 6.2831853f * TRACK_RADIUS_M / 60.0f;
            dr = cmd.rpm[1] * 0.005f * 6.2831853f * TRACK_RADIUS_M / 60.0f;
        }
        /* 右绕验证：右偏 >= 0.21 m、绝不向左甩出 (> +0.025 m)、退出时车头彻底拉直 (<5°)、自动进入 0.35m 急弯口缓冲。 */
        assert(r.phase == TRACK_SEGMENT_TRACK && saw_pass && saw_return &&
               min_signed_offset <= -0.21f && max_left_offset <= 0.025f &&
               rejoin_heading < TRACK_BYPASS_REJOIN_HEADING_RAD + 0.01f &&
               r.yellow_post_active == 1U);
        /* 验证出障后 0.10 m 内仍保持 150 rpm（稳进急弯），超过 0.35 m 后自动退出缓冲加速回巡航。 */
        cmd = Track_Step(&r, &o, 0.002f, 0.002f, 0.005f, 0.0f, 1, 0, 4000U);
        assert(r.yellow_post_active == 1U && cmd.target_rpm <= 156.0f);
        cmd = Track_Step(&r, &o, 0.40f, 0.40f, 0.005f, 0.0f, 1, 0, 4005U);
        /* 退出缓冲的过渡拍仍沿用上一拍的黄障基速，下一拍才回到巡航并加速。 */
        assert(r.yellow_post_active == 0U);
        cmd = Track_Step(&r, &o, 0.05f, 0.05f, 0.005f, 0.0f, 1, 0, 4010U);
        assert(cmd.target_rpm > 152.0f);
    }

    /* 2b. 黄障偏移参数生效：把 profile.yellow_offset_cm 改为 31 cm，右偏峰值应随之增大到约 0.31 m。 */
    Track_StartWithRpm(&r, 300.0f);
    {
        TrackLapProfile lp;
        Track_LapDefaults(&lp);
        lp.lap1_rpm = 300U;
        lp.yellow_rpm = 150U;
        lp.yellow_offset_cm = 31U;
        Track_SetLapProfile(&r, &lp);
        assert(r.profile.yellow_offset_cm == 31U);
    }
    o = (CarVisionObservation){0};
    o.valid_mask = VISION_CURVATURE_VALID | VISION_DISTANCE_VALID | VISION_TRACK_CURVATURE_VALID;
    o.confidence = 0.85f;
    o.element = VISION_ELEMENT_YELLOW;
    o.track_curvature_inv_m = 0.0f;
    o.distance_m = 0.65f;
    o.sequence = 1U;
    for (i = 0U; i < 2U; ++i)
    {
        ++o.sequence;
        (void)Track_Step(&r, &o, 0.002f, 0.002f, 0.005f, 0.0f, 1, 0, 40U + i * 40U);
    }
    assert(r.phase == TRACK_SEGMENT_BYPASS);
    {
        TrackLapProfile lp2;
        float dl = 0.0f, dr = 0.0f, min_off = 0.0f;
        o.valid_mask = VISION_CURVATURE_VALID | VISION_LATERAL_VALID;
        o.element = VISION_ELEMENT_NONE;
        o.lateral_m = 0.0f;
        for (i = 0U; i < 1800U && r.phase == TRACK_SEGMENT_BYPASS; ++i)
        {
            const CarVisionObservation *frame = NULL;
            if (i % 8U == 0U) { ++o.sequence; frame = &o; }
            cmd = Track_Step(&r, frame, dl, dr, 0.005f, 0.0f, 0, 0, 1000U + i * 5U);
            if (r.offset < min_off) min_off = r.offset;
            dl = cmd.rpm[0] * 0.005f * 6.2831853f * TRACK_RADIUS_M / 60.0f;
            dr = cmd.rpm[1] * 0.005f * 6.2831853f * TRACK_RADIUS_M / 60.0f;
        }
        assert(r.phase == TRACK_SEGMENT_TRACK && min_off <= -0.26f && min_off >= -0.34f);
        /* 非法值 0/越界回退默认 23 cm */
        Track_LapDefaults(&lp2);
        lp2.yellow_offset_cm = 0U;
        Track_SetLapProfile(&r, &lp2);
        assert(r.profile.yellow_offset_cm == TRACK_YELLOW_OFFSET_DEFAULT_CM);
        lp2.yellow_offset_cm = 99U;
        Track_SetLapProfile(&r, &lp2);
        assert(r.profile.yellow_offset_cm == TRACK_YELLOW_OFFSET_DEFAULT_CM);
    }

    /* 3. 红障规则：第 1 圈严格忽略；第 2 圈拒单帧误检 -> 预减速 -> 停 5 s -> 冷却防二次重触发。 */
    Track_StartWithRpm(&r, 300.0f);
    o.valid_mask = VISION_CURVATURE_VALID | VISION_DISTANCE_VALID;
    o.confidence = 0.95f;
    o.element = VISION_ELEMENT_RED;
    o.distance_m = 0.15f;
    for (i = 0U; i < 6U; ++i)
    {
        ++o.sequence;
        (void)Track_Step(&r, &o, 0.005f, 0.005f, 0.005f, 0.0f, 1, 0, i * 40U);
    }
    assert(r.lap == 1U && r.phase == TRACK_SEGMENT_TRACK && r.obs_approach == TRACK_APPROACH_NONE);

    /* 第 2 圈单帧误检红障：绝不误停 5 s。 */
    Track_StartAtLap(&r, 300.0f, 2U);
    o.element = VISION_ELEMENT_RED; o.distance_m = 0.15f; o.sequence = 1U;
    (void)Track_Step(&r, &o, 0.005f, 0.005f, 0.005f, 0.0f, 1, 0, 100U);
    assert(r.phase == TRACK_SEGMENT_TRACK && r.red_frames == 1U);
    o.element = VISION_ELEMENT_NONE; ++o.sequence;
    (void)Track_Step(&r, &o, 0.005f, 0.005f, 0.005f, 0.0f, 1, 0, 140U);
    assert(r.phase == TRACK_SEGMENT_TRACK && r.red_frames == 0U);

    /* 第 2 圈远距接近预减速 (0.70 m) -> 近距 (0.25 m) 精准刹停 5 s -> 起步后 1.2 m 内防重触发。 */
    o.element = VISION_ELEMENT_RED; o.distance_m = 0.70f;
    for (i = 0U; i < 40U; ++i)
    {
        if (i % 8U == 0U) ++o.sequence;
        (void)Track_Step(&r, (i % 8U == 0U) ? &o : NULL, 0.003f, 0.003f, 0.005f, 0.0f, 1, 0, 200U + i * 5U);
    }
    assert(r.phase == TRACK_SEGMENT_TRACK && r.obs_approach == TRACK_APPROACH_RED);
    assert(r.speed_cmd <= TRACK_RED_APPROACH_SPEED_MPS + 0.03f);

    o.distance_m = 0.25f;
    ++o.sequence;
    cmd = Track_Step(&r, &o, 0.001f, 0.001f, 0.005f, 0.0f, 1, 0, 440U);
    assert(r.phase == TRACK_SEGMENT_RED && cmd.target_rpm == 0.0f && cmd.turn_pwm == 0.0f);

    /* 静止满 5 s 后放行，离开不到 1.2 m 时残余红帧被 held_element 锁死，超过 1.2 m 解锁。 */
    (void)Track_Step(&r, NULL, 0.0f, 0.0f, 0.005f, 0.0f, 1, 1, 500U);
    (void)Track_Step(&r, NULL, 0.0f, 0.0f, 0.005f, 0.0f, 1, 1, 5500U);
    assert(r.phase == TRACK_SEGMENT_TRACK && r.held_element == VISION_ELEMENT_RED);
    o.distance_m = 0.15f;
    for (i = 0U; i < 5U; ++i)
    {
        ++o.sequence;
        (void)Track_Step(&r, &o, 0.05f, 0.05f, 0.005f, 0.0f, 1, 0, 5540U + i * 40U);
    }
    assert(r.phase == TRACK_SEGMENT_TRACK);

    /* 驶离超过 TRACK_RED_REARM_DIST_M 并见到非红帧后解锁。 */
    r.distance += TRACK_RED_REARM_DIST_M + 0.20f;
    o.element = VISION_ELEMENT_NONE; ++o.sequence;
    (void)Track_Step(&r, &o, 0.005f, 0.005f, 0.005f, 0.0f, 1, 0, 5800U);
    assert(r.held_element == 0U);

    /* 第 2 圈无距离位纯红障元素（valid_mask=0）：连续 3 帧可靠停车。 */
    o.valid_mask = 0U;
    o.confidence = 0.70f;
    o.element = VISION_ELEMENT_RED;
    for (i = 0U; i < 3U; ++i)
    {
        ++o.sequence;
        (void)Track_Step(&r, &o, 0.002f, 0.002f, 0.005f, 0.0f, 1, 0, 5840U + i * 40U);
    }
    assert(r.phase == TRACK_SEGMENT_RED);
}

/* 纯斯坦利模式：彻底屏蔽曲率输入、仅凭 bit0|bit1(横偏+航向角) 收敛与急弯转向、丢姿态不回退曲率。 */
static void pure_stanley_without_curvature(void)
{
    TrackState r;
    TrackNavParams np;
    CarVisionObservation o = {0};
    TrackDrive cmd;
    unsigned i;

    /* 1. 开启纯斯坦利后，即使视觉发极大错误曲率 (+15 /m)，直道 0 偏差下也绝不乱转。 */
    Track_StartWithRpm(&r, 300.0f);
    Track_NavDefaults(&np);
    np.pure_stanley_enable = 1U;
    Track_SetNavParams(&r, &np);

    o.valid_mask = VISION_LATERAL_VALID | VISION_HEADING_VALID |
                   VISION_CURVATURE_VALID | VISION_TRACK_CURVATURE_VALID;
    o.confidence = 1.0f;
    o.curvature_inv_m = 15.0f;
    o.track_curvature_inv_m = 15.0f;
    o.lateral_m = 0.0f;
    o.heading_rad = 0.0f;
    o.sequence = 1U;
    cmd = Track_Step(&r, &o, 0.005f, 0.005f, 0.005f, 0.0f, 1, 0, 0U);
    assert(r.curve_cmd == 0.0f && r.track_curve_valid == 0U && !r.degraded);
    assert(fabsf(r.omega_ref) < 1e-4f && fabsf(cmd.turn_pwm) < 1.0f);

    /* 2. 仅发送 bit0|bit1（不含 bit2/bit5 曲率位），直道左偏 +0.10 m 稳定回中。 */
    {
        float lat = 0.10f, hdg = 0.0f, v = TRACK_RPM_TO_MPS(300.0f), omega = 0.0f;
        Track_StartWithRpm(&r, 300.0f);
        Track_SetNavParams(&r, &np);
        o.valid_mask = VISION_LATERAL_VALID | VISION_HEADING_VALID;
        o.curvature_inv_m = 0.0f;
        o.track_curvature_inv_m = 0.0f;
        for (i = 0U; i <= 240U; ++i)
        {
            float dl = (v - 0.5f * TRACK_WIDTH_M * omega) * 0.005f;
            float dr = (v + 0.5f * TRACK_WIDTH_M * omega) * 0.005f;
            const CarVisionObservation *frame = NULL;
            if (i % 8U == 0U)
            {
                ++o.sequence;
                o.lateral_m = lat;
                o.heading_rad = hdg;
                frame = &o;
            }
            cmd = Track_Step(&r, frame, dl, dr, 0.005f, omega, 1, 0, i * 5U);
            omega = r.omega_ref;
            hdg += omega * 0.005f;
            lat += v * sinf(hdg) * 0.005f;
        }
        assert(r.est_pose_valid == 1U && !r.degraded);
        assert(fabsf(lat) < 0.015f && fabsf(hdg) < 0.03f);
    }

    /* 3. 高速大弯（先加速至实测 ~1.0 m/s，再遇航向角 +0.60 rad + 横偏 +0.08 m）：tan(δ) 映射提供 >4 rad/s 强转向力矩。 */
    Track_StartWithRpm(&r, 300.0f);
    Track_SetNavParams(&r, &np);
    o.valid_mask = VISION_LATERAL_VALID | VISION_HEADING_VALID;
    o.lateral_m = 0.0f;
    o.heading_rad = 0.0f;
    o.sequence = 1U;
    for (i = 0U; i < 12U; ++i)
    {
        ++o.sequence;
        (void)Track_Step(&r, &o, 0.005f, 0.005f, 0.005f, 0.0f, 1, 0, i * 5U);
    }
    o.lateral_m = 0.08f;
    o.heading_rad = 0.60f;
    for (i = 0U; i < 6U; ++i)
    {
        ++o.sequence;
        cmd = Track_Step(&r, &o, 0.005f, 0.005f, 0.005f, 0.0f, 1, 0, 100U + i * 20U);
    }
    assert(r.omega_ref < -4.0f && cmd.turn_pwm < -1000.0f);

    /* 4. 姿态超时 > 200 ms：绝不回退曲率，用陀螺航向保持稳住车头。 */
    o.valid_mask = VISION_CURVATURE_VALID;
    o.curvature_inv_m = 10.0f; /* 即使发大正曲率也不应左转 */
    ++o.sequence;
    cmd = Track_Step(&r, &o, 0.005f, 0.005f, 0.005f, 0.0f, 1, 0, 450U);
    assert(r.degraded == 1U && r.curve_cmd == 0.0f && r.omega_ref < 0.0f);
}

/* 第二圈数独区限速 100 rpm：第一圈忽略 Tag，第二圈有/无距离均立即限速到 100 rpm，离区平滑恢复。 */
static void sudoku_zone_lap2_100rpm(void)
{
    TrackState r;
    CarVisionObservation o = {0};
    TrackDrive cmd;
    unsigned i;

    /* 1. 第一圈看到 Tag 绝不触发数独区限速，维持 300 rpm 巡航。 */
    Track_StartWithRpm(&r, 300.0f);
    o.valid_mask = VISION_CURVATURE_VALID | VISION_DISTANCE_VALID;
    o.confidence = 0.9f;
    o.element = VISION_ELEMENT_TAG;
    o.distance_m = 1.20f;
    o.sequence = 1U;
    for (i = 0U; i < 40U; ++i)
    {
        ++o.sequence;
        cmd = Track_Step(&r, &o, 0.005f, 0.005f, 0.005f, 0.0f, 1, 0, i * 20U);
    }
    assert(r.lap == 1U && r.sudoku_zone_active == 0U && cmd.target_rpm > 295.0f);

    /* 2. 第二圈看到 Tag（带距离 <= 2.2 m）：立即激活数独区并平滑减速至精准 100 rpm。 */
    Track_StartAtLap(&r, 300.0f, 2U);
    o.element = VISION_ELEMENT_TAG;
    o.valid_mask = VISION_CURVATURE_VALID | VISION_DISTANCE_VALID;
    o.distance_m = 1.50f;
    for (i = 0U; i < 120U; ++i)
    {
        ++o.sequence;
        cmd = Track_Step(&r, &o, 0.002f, 0.002f, 0.005f, 0.0f, 1, 0, i * 5U);
    }
    assert(r.sudoku_zone_active == 1U);
    assert(fabsf(cmd.target_rpm - (float)TRACK_SUDOKU_SPEED_RPM) < 1.5f);
    assert(fabsf(r.speed_cmd - TRACK_RPM_TO_MPS(100.0f)) < 0.01f);

    /* 3. 四块数独全部确认（tile_mask = 0x0F）但未收到唯一解算结果：保持低速待解算，绝不提前提速退出！ */
    Track_SetSudokuTiles(&r, 0x0FU);
    o.element = VISION_ELEMENT_NONE;
    for (i = 0U; i < 40U; ++i)
    {
        ++o.sequence;
        cmd = Track_Step(&r, &o, 0.002f, 0.002f, 0.005f, 0.0f, 1, 0, 700U + i * 5U);
    }
    assert(r.sudoku_zone_active == 1U && r.sudoku_stage == TRACK_SUDOKU_FWD);
    assert(fabsf(cmd.target_rpm - (float)TRACK_SUDOKU_SPEED_RPM) < 1.5f);

    /* 收到唯一解算成功（TRACK_SUDOKU_SOLVE_OK）：立即退出数独状态并平滑提速恢复。 */
    Track_SetSudokuSolveState(&r, TRACK_SUDOKU_SOLVE_OK);
    for (i = 0U; i < 200U; ++i)
    {
        ++o.sequence;
        cmd = Track_Step(&r, &o, 0.010f, 0.010f, 0.005f, 0.0f, 1, 0, 900U + i * 5U);
    }
    assert(r.sudoku_zone_active == 0U && r.sudoku_stage == TRACK_SUDOKU_DONE && cmd.target_rpm > 200.0f);

    /* 4. 第二圈远端 Tag（画面上沿无地面反投影距离位）：照样第一时间限速 100 rpm。 */
    Track_StartAtLap(&r, 300.0f, 2U);
    o.element = VISION_ELEMENT_TAG;
    o.valid_mask = VISION_CURVATURE_VALID;
    o.distance_m = 0.0f;
    for (i = 0U; i < 120U; ++i)
    {
        ++o.sequence;
        cmd = Track_Step(&r, &o, 0.002f, 0.002f, 0.005f, 0.0f, 1, 0, i * 5U);
    }
    assert(r.sudoku_zone_active == 1U);
    assert(fabsf(cmd.target_rpm - 100.0f) < 1.5f);
}

/* 第一圈与第二圈独立转速设置：第 1 圈 320 rpm，切入第 2 圈降为 200 rpm，数独区 100 rpm 后恢复 200 rpm。 */
static void lap1_and_lap2_independent_rpm(void)
{
    TrackState r;
    CarVisionObservation o = {0};
    TrackDrive cmd;
    unsigned i;

    Track_StartWithRpm(&r, 320.0f);
    Track_SetLapRpms(&r, 320.0f, 200.0f);
    o.valid_mask = VISION_CURVATURE_VALID;
    o.confidence = 0.9f;
    o.element = VISION_ELEMENT_NONE;
    o.sequence = 1U;
    for (i = 0U; i < 40U; ++i)
    {
        ++o.sequence;
        cmd = Track_Step(&r, &o, 0.005f, 0.005f, 0.005f, 0.0f, 1, 0, i * 10U);
    }
    assert(r.lap == 1U && fabsf(cmd.target_rpm - 320.0f) < 1.5f);

    /* 切入第 2 圈后平滑切换至第二圈设定转速 200 rpm。 */
    r.lap = 2U;
    r.lap2_start_m = r.distance;
    for (i = 0U; i < 120U; ++i)
    {
        ++o.sequence;
        cmd = Track_Step(&r, &o, 0.004f, 0.004f, 0.005f, 0.0f, 1, 0, 500U + i * 5U);
    }
    assert(r.lap == 2U && fabsf(cmd.target_rpm - 200.0f) < 1.5f);

    /* 第二圈进数独区降到 100 rpm，四块收齐后恢复到第二圈设定转速 200 rpm（而非第一圈 320 rpm）。 */
    o.element = VISION_ELEMENT_TAG;
    o.tag_id = 0U;
    for (i = 0U; i < 120U; ++i)
    {
        ++o.sequence;
        cmd = Track_Step(&r, &o, 0.002f, 0.002f, 0.005f, 0.0f, 1, 0, 1200U + i * 5U);
    }
    assert(r.sudoku_zone_active == 1U && fabsf(cmd.target_rpm - 100.0f) < 1.5f);
    Track_SetSudokuTiles(&r, 0x0FU);
    Track_SetSudokuSolveState(&r, TRACK_SUDOKU_SOLVE_OK);
    o.element = VISION_ELEMENT_NONE;
    for (i = 0U; i < 200U; ++i)
    {
        ++o.sequence;
        cmd = Track_Step(&r, &o, 0.010f, 0.010f, 0.005f, 0.0f, 1, 0, 2000U + i * 5U);
    }
    assert(r.sudoku_zone_active == 0U && fabsf(cmd.target_rpm - 200.0f) < 1.5f);
}

/* 乱序数独状态机 + 物理第 1 块坐标记忆 + 0.50 m 盲前再倒车 + 0.6 s 短停 + 无解无限次清空回退重扫验证：
 *   1) 过第 2 条斑马线车尾进 5 s 低速搜索 -> 任意乱序先看到 Tile 3 (Tag id=6) -> 立即进 FWD 不先倒车，
 *      且自动记下物理第 1 块真实里程坐标（完全不依赖 Tag 0/1）；
 *   2) 识别不到数独且未满 4 块：0.50 m 内继续低速前进不盲目后退，中途重新见到 Tag 刷新基准，
 *      只有连续无板里程 >= 0.50 m 才切入低速倒车；
 *   3) 倒车期间陀螺仪闭环与双边线居中符号正确，任意未确认块入清晰区触发 0.6 s 短停（确认后提前结束），
 *      且若倒车发现物理更靠前的块自动更新物理第 1 块最小坐标；
 *   4) 4/4 收齐但未解算（PENDING）保持低速；无解（FAILED）立即双端清空 + 进入 REWIND 低速退回物理第 1 块
 *      正前方起扫点（期间屏蔽斑马线误计圈），退到位后自动切 FWD 从头重扫；
 *   5) 连续 4 轮无解全部自动清空重扫无次数上限（一直算），直到某轮唯一解算成功（SOLVE_OK）才退出恢复二圈巡航；
 *   6) 二圈解算完成后过第 3 条斑马线完赛停车，绝不重新开启数独。 */
static void sudoku_ordered_reverse_and_double_edge_centering(void)
{
    TrackState r;
    TrackLapProfile lp;
    CarVisionObservation o = {0};
    TrackDrive cmd;
    unsigned i, cycle;
    uint32_t t = 0U;
    float expected_first_odom;

    Track_StartWithRpm(&r, 400.0f);
    Track_LapDefaults(&lp);
    lp.lap1_rpm = 400U;
    lp.lap2_rpm = 320U;
    lp.sudoku_rpm = 110U;
    lp.sudoku_entry_back_cm = 0U; /* 本节验证漏块/无解倒车；首次进区初始后退另测 */
    Track_SetLapProfile(&r, &lp);
    r.zebra_cross_count = 1U;
    r.zebra_cross_odom = -100.0f;
    r.distance = 12.0f;

    /* 先以直道双边航向锚定陀螺仪基准角 yaw=0.10 rad */
    r.yaw = 0.10f;
    o.valid_mask = VISION_CURVATURE_VALID | VISION_HEADING_VALID | VISION_LATERAL_VALID | VISION_TRACK_CURVATURE_VALID;
    o.confidence = 0.95f;
    o.heading_rad = 0.0f;
    o.lateral_m = 0.0f;
    o.element = VISION_ELEMENT_ZEBRA;
    o.valid_mask |= VISION_DISTANCE_VALID;
    o.distance_m = 0.50f;
    for (i = 0U; i < 2U; ++i)
    {
        ++o.sequence;
        t += 20U;
        o.received_ms = t;
        (void)Track_Step(&r, &o, 0.0f, 0.0f, 0.005f, 0.0f, 1U, 0U, t);
    }
    /* 走 0.80 m (> 0.50+0.25) 车尾过第 2 条斑马线 -> 进二圈 5 s 低速搜索 */
    o.element = VISION_ELEMENT_NONE;
    o.valid_mask &= ~VISION_DISTANCE_VALID;
    r.distance += 0.80f;
    ++o.sequence;
    t += 20U;
    o.received_ms = t;
    cmd = Track_Step(&r, &o, 0.002f, 0.002f, 0.005f, 0.0f, 1U, 0U, t);
    assert(r.lap == 2U && r.sudoku_stage == TRACK_SUDOKU_SEARCH && r.sudoku_zone_active == 1U);
    assert(r.sudoku_road_yaw_valid && fabsf(r.sudoku_road_yaw - 0.10f) < 0.03f);

    /* 1. 乱序摆放：第一块看到的是 Tile 3（远端偶 Tag id=6，距 0.80 m），绝不先倒车，立即进低速 FWD！ */
    o.element = VISION_ELEMENT_TAG;
    o.tag_id = 6U;
    o.valid_mask |= VISION_DISTANCE_VALID;
    o.distance_m = 0.80f;
    ++o.sequence;
    t += 20U;
    o.received_ms = t;
    cmd = Track_Step(&r, &o, 0.002f, 0.002f, 0.005f, 0.0f, 1U, 0U, t);
    expected_first_odom = r.distance + (0.80f - TRACK_SUDOKU_BOARD_SPAN_M);
    assert(r.sudoku_stage == TRACK_SUDOKU_FWD && r.sudoku_zone_active == 1U);
    assert(r.sudoku_first_board_valid == 1U && r.sudoku_first_tile_id == 3U);
    assert(fabsf(r.sudoku_first_board_odom - expected_first_odom) < 0.01f);
    assert(cmd.target_rpm > 0.0f);

    /* 2. 边走边确认 Tile 3(0x08) 与 Tile 1(0x0A)，随后前方丢失数独：
     *    前 0.35 m（< 0.50 m）继续低速前进不倒车；中途又见 Tag 4 刷新基准；再无板 0.30 m 仍不倒车；
     *    累计无板前进到 0.55 m（>= 0.50 m）且未满 4 块 -> 这才进入低速倒车！ */
    Track_SetSudokuTiles(&r, 0x08U);
    ++o.sequence; t += 20U; o.received_ms = t;
    (void)Track_Step(&r, &o, 0.002f, 0.002f, 0.005f, 0.0f, 1U, 0U, t);
    assert(r.sudoku_stage == TRACK_SUDOKU_FWD);

    o.element = VISION_ELEMENT_NONE;
    o.valid_mask &= ~VISION_DISTANCE_VALID;
    r.distance += 0.35f; /* < 0.50 m */
    ++o.sequence; t += 400U; o.received_ms = t;
    (void)Track_Step(&r, &o, 0.002f, 0.002f, 0.005f, 0.0f, 1U, 0U, t);
    assert(r.sudoku_stage == TRACK_SUDOKU_FWD);

    /* 0.50 m 内再次见到 Tile 2 (Tag id=5, 距 0.60 m) 并确认 Tile 1 (0x0A) -> 刷新 0.50 m 计数起点，且不覆盖更小的第 1 块坐标 */
    Track_SetSudokuTiles(&r, 0x0AU); /* 仅收齐 Tile 1 + Tile 3 */
    o.element = VISION_ELEMENT_TAG;
    o.tag_id = 5U;
    o.valid_mask |= VISION_DISTANCE_VALID;
    o.distance_m = 0.60f;
    ++o.sequence; t += 20U; o.received_ms = t;
    (void)Track_Step(&r, &o, 0.002f, 0.002f, 0.005f, 0.0f, 1U, 0U, t);
    assert(r.sudoku_stage == TRACK_SUDOKU_FWD);
    assert(r.sudoku_first_tile_id == 3U && fabsf(r.sudoku_first_board_odom - expected_first_odom) < 0.01f);

    /* 再次失去数独：走 0.30 m 仍在 FWD，再走 0.25 m（共 0.55 m >= 0.50 m）触发 REVERSE！ */
    o.element = VISION_ELEMENT_NONE;
    o.valid_mask &= ~VISION_DISTANCE_VALID;
    r.distance += 0.30f;
    ++o.sequence; t += 300U; o.received_ms = t;
    (void)Track_Step(&r, &o, 0.002f, 0.002f, 0.005f, 0.0f, 1U, 0U, t);
    assert(r.sudoku_stage == TRACK_SUDOKU_FWD);

    r.distance += 0.25f;
    o.lateral_m = 0.05f; /* 车偏左 5 cm：倒车需 CCW(+) 角速度把车尾拉回中线 */
    o.heading_rad = 0.0f;
    for (i = 0U; i < 60U; ++i)
    {
        ++o.sequence;
        t += 5U;
        o.received_ms = t;
        cmd = Track_Step(&r, &o, -0.0012f, -0.0012f, 0.005f, 0.0f, 1U, 0U, t);
    }
    assert(r.sudoku_stage == TRACK_SUDOKU_REVERSE && r.sudoku_retries == 1U);
    assert(cmd.target_rpm < -45.0f);          /* 确实在低速倒车 */
    assert(r.omega_ref > 0.05f);              /* 偏左 -> CCW(+) 纠偏把车尾拉向中线 */
    assert(cmd.turn_pwm > TRACK_GYRO_FF_PWM * r.omega_ref * 1.1f); /* 倒车时陀螺角速度闭环(P项)仍在线 */

    /* 3. 倒车见到未确认 Tag 时不再中途停顿/短停，必须继续按数独限速倒车（110 rpm），
     *    直到看到斑马线为止才切回前进。 */
    o.element = VISION_ELEMENT_TAG;
    o.tag_id = 1U;
    o.lateral_m = 0.0f;
    o.valid_mask |= VISION_DISTANCE_VALID;
    o.distance_m = 0.45f;
    for (i = 0U; i < 40U; ++i)
    {
        ++o.sequence;
        t += 5U;
        o.received_ms = t;
        cmd = Track_Step(&r, &o, 0.0f, 0.0f, 0.005f, 0.0f, 1U, 0U, t);
    }
    assert(r.sudoku_stage == TRACK_SUDOKU_REVERSE);
    assert(cmd.target_rpm < -45.0f);
    assert(r.sudoku_retries == 1U);

    /* 若倒车时又扫到更靠前的物理第 1 块（例如第一遍漏掉的 Tile 2 在更小坐标），自动更新物理第 1 块坐标！ */
    r.distance = expected_first_odom - 0.60f;
    o.element = VISION_ELEMENT_TAG;
    o.tag_id = 5U;
    o.valid_mask |= VISION_DISTANCE_VALID;
    o.distance_m = 0.35f; /* near_edge = (expected_first_odom - 0.60) + 0.35 = expected_first_odom - 0.25 */
    ++o.sequence; t += 20U; o.received_ms = t;
    (void)Track_Step(&r, &o, -0.001f, -0.001f, 0.005f, 0.0f, 1U, 0U, t);
    assert(r.sudoku_first_tile_id == 2U);
    assert(r.sudoku_first_board_odom < expected_first_odom - 0.20f);
    expected_first_odom = r.sudoku_first_board_odom;
    assert(r.sudoku_stage == TRACK_SUDOKU_REVERSE);

    /* 倒车期间看到斑马线（视觉原发 FinishCandidate/ZEBRA）：立即切回低速前进。 */
    o.element = VISION_ELEMENT_ZEBRA;
    o.valid_mask = VISION_CURVATURE_VALID | VISION_DISTANCE_VALID;
    o.distance_m = 0.60f;
    ++o.sequence; t += 20U; o.received_ms = t;
    (void)Track_Step(&r, &o, 0.0f, 0.0f, 0.005f, 0.0f, 1U, 0U, t);
    assert(r.sudoku_stage == TRACK_SUDOKU_FWD && r.sudoku_zone_active == 1U);
    /* 该斑马线属于倒车回头看到，绝不误计圈。 */
    assert(r.zebra_cross_count == 2U && r.zebra_frames == 0U);
    /* 倒车速度严格采用菜单数独限速 110 rpm，而非旧的 80 rpm 上限。 */
    o.element = VISION_ELEMENT_NONE;
    o.valid_mask = VISION_CURVATURE_VALID;
    r.sudoku_stage = TRACK_SUDOKU_REVERSE;
    ++o.sequence; t += 20U; o.received_ms = t;
    cmd = Track_Step(&r, &o, 0.0f, 0.0f, 0.005f, 0.0f, 1U, 0U, t);
    assert(fabsf(cmd.target_rpm + 110.0f) < 6.0f);

    /* 4. 补齐全部 4 块（0x0F）但解算状态仍为 PENDING -> 刹稳待解算，绝不提前退出！ */
    Track_SetSudokuTiles(&r, 0x0FU);
    Track_SetSudokuSolveState(&r, TRACK_SUDOKU_SOLVE_PENDING);
    o.element = VISION_ELEMENT_NONE;
    o.valid_mask &= ~VISION_DISTANCE_VALID;
    ++o.sequence; t += 20U; o.received_ms = t;
    cmd = Track_Step(&r, &o, 0.0f, 0.0f, 0.005f, 0.0f, 1U, 0U, t);
    assert(r.sudoku_zone_active == 1U && r.sudoku_stage != TRACK_SUDOKU_DONE);

    /* 5. 无解无限次清空并按数独限速倒车（双边线摆正），直到看到斑马线再切回前进重扫（验证 4 轮无上限）。 */
    for (cycle = 0U; cycle < 4U; ++cycle)
    {
        /* 把车放到物理第 1 块之后 1.20 m 处模拟刚扫完第 4 块 */
        r.distance = expected_first_odom + 1.20f;
        Track_SetSudokuTiles(&r, 0x0FU);
        Track_SetSudokuSolveState(&r, TRACK_SUDOKU_SOLVE_FAILED);
        o.element = VISION_ELEMENT_NONE;
        o.valid_mask = VISION_CURVATURE_VALID;
        ++o.sequence; t += 20U; o.received_ms = t;
        cmd = Track_Step(&r, &o, -0.001f, -0.001f, 0.005f, 0.0f, 1U, 0U, t);
        assert(r.sudoku_stage == TRACK_SUDOKU_REWIND && r.sudoku_zone_active == 1U);
        assert(r.sudoku_clear_req == 1U && r.sudoku_tile_mask == 0U);

        /* 模拟 Platform_Main 消费 clear_req、清空 tile_mask 并把求解状态归回 PENDING */
        r.sudoku_clear_req = 0U;
        Track_SetSudokuTiles(&r, 0x00U);
        Track_SetSudokuSolveState(&r, TRACK_SUDOKU_SOLVE_PENDING);

        /* 未看到斑马线前一直按菜单数独限速 110 rpm 倒车，且斑马线计数不受影响。 */
        for (i = 0U; i < 30U; ++i)
        {
            ++o.sequence; t += 5U; o.received_ms = t;
            cmd = Track_Step(&r, &o, -0.0015f, -0.0015f, 0.005f, 0.0f, 1U, 0U, t);
        }
        assert(r.sudoku_stage == TRACK_SUDOKU_REWIND && cmd.target_rpm < -45.0f);
        assert(fabsf(cmd.target_rpm + 110.0f) < 6.0f);
        assert(r.zebra_frames == 0U && r.zebra_cross_count == 2U && r.phase == TRACK_SEGMENT_TRACK);

        /* 倒车看到斑马线 -> 立刻清空缓存并切回低速 FWD 重新顺扫，斑马线绝不误计圈！ */
        o.element = VISION_ELEMENT_ZEBRA;
        o.valid_mask = VISION_CURVATURE_VALID | VISION_DISTANCE_VALID;
        o.distance_m = 0.40f;
        ++o.sequence; t += 5U; o.received_ms = t;
        cmd = Track_Step(&r, &o, -0.0015f, -0.0015f, 0.005f, 0.0f, 1U, 0U, t);
        assert(r.sudoku_stage == TRACK_SUDOKU_FWD && r.sudoku_zone_active == 1U);
        assert(r.sudoku_clear_req == 1U);
        assert(r.zebra_frames == 0U && r.zebra_cross_count == 2U && r.phase == TRACK_SEGMENT_TRACK);
        r.sudoku_clear_req = 0U;
        o.element = VISION_ELEMENT_NONE;
        o.valid_mask = VISION_CURVATURE_VALID;
    }
    assert(r.sudoku_retries >= 5U); /* 1 次缺块倒车 + 4 次无解重扫，绝无次数上限锁死 */

    /* 6. 第 5 轮终于收齐 4 块且唯一解算通过（SOLVE_OK）-> 立刻退出数独并加速回二圈 320 rpm！ */
    Track_SetSudokuTiles(&r, 0x0FU);
    Track_SetSudokuSolveState(&r, TRACK_SUDOKU_SOLVE_OK);
    for (i = 0U; i < 160U; ++i)
    {
        ++o.sequence;
        t += 5U;
        o.received_ms = t;
        cmd = Track_Step(&r, &o, 0.005f, 0.005f, 0.005f, 0.0f, 1U, 0U, t);
    }
    assert(r.sudoku_stage == TRACK_SUDOKU_DONE && r.sudoku_zone_active == 0U);
    assert(fabsf(cmd.target_rpm - 320.0f) < 2.0f);

    /* 7. 二圈数独完成后过第 3 条斑马线完赛停车：绝不再重新进入数独状态（即使后续看到 Tag 或清位图）。 */
    r.distance += 5.0f; /* 远离上一次过线冷却 */
    o.element = VISION_ELEMENT_FINISH;
    o.valid_mask |= VISION_DISTANCE_VALID;
    o.distance_m = 0.50f;
    for (i = 0U; i < 3U; ++i)
    {
        ++o.sequence; t += 20U; o.received_ms = t;
        (void)Track_Step(&r, &o, 0.005f, 0.005f, 0.005f, 0.0f, 1U, 0U, t);
    }
    o.element = VISION_ELEMENT_TAG;
    o.tag_id = 0U;
    o.distance_m = 0.45f;
    for (i = 0U; i < 200U && r.phase != TRACK_SEGMENT_FINISHED; ++i)
    {
        ++o.sequence; t += 5U; o.received_ms = t;
        (void)Track_Step(&r, &o, 0.005f, 0.005f, 0.005f, 0.0f, 1U, 0U, t);
    }
    assert(r.phase == TRACK_SEGMENT_FINISHED && r.zebra_cross_count == 3U);
    assert(r.sudoku_stage == TRACK_SUDOKU_DONE && r.sudoku_zone_active == 0U);
    Track_SetSudokuTiles(&r, 0x00U);
    ++o.sequence; t += 20U; o.received_ms = t;
    cmd = Track_Step(&r, &o, 0.0f, 0.0f, 0.005f, 0.0f, 1U, 1U, t);
    assert(r.phase == TRACK_SEGMENT_FINISHED && r.sudoku_stage == TRACK_SUDOKU_DONE &&
           r.sudoku_zone_active == 0U && cmd.target_rpm == 0.0f);

    /* 8. 无解触发统一进入 REWIND 按数独限速倒车，直到看到斑马线才切回 FWD 重扫（不再按里程目标提前结束）。 */
    Track_StartAtLap(&r, 300.0f, 2U);
    r.lap2_start_m = 10.0f;
    r.distance = 10.10f;
    o.element = VISION_ELEMENT_TAG;
    o.tag_id = 3U;
    o.valid_mask = VISION_CURVATURE_VALID | VISION_DISTANCE_VALID;
    o.distance_m = 0.90f;
    t = 100U;
    ++o.sequence; o.received_ms = t;
    (void)Track_Step(&r, &o, 0.0f, 0.0f, 0.005f, 0.0f, 1U, 0U, t);
    assert(r.sudoku_stage == TRACK_SUDOKU_FWD && r.sudoku_first_board_valid == 1U);
    Track_SetSudokuTiles(&r, 0x0FU);
    Track_SetSudokuSolveState(&r, TRACK_SUDOKU_SOLVE_FAILED);
    o.element = VISION_ELEMENT_NONE;
    o.valid_mask = VISION_CURVATURE_VALID;
    ++o.sequence; t += 20U; o.received_ms = t;
    (void)Track_Step(&r, &o, 0.002f, 0.002f, 0.005f, 0.0f, 1U, 0U, t);
    assert(r.sudoku_clear_req == 1U && r.sudoku_stage == TRACK_SUDOKU_REWIND && r.sudoku_zone_active == 1U);
    o.element = VISION_ELEMENT_ZEBRA;
    o.valid_mask = VISION_CURVATURE_VALID | VISION_DISTANCE_VALID;
    o.distance_m = 0.40f;
    ++o.sequence; t += 20U; o.received_ms = t;
    (void)Track_Step(&r, &o, 0.0f, 0.0f, 0.005f, 0.0f, 1U, 0U, t);
    assert(r.sudoku_stage == TRACK_SUDOKU_FWD && r.sudoku_zone_active == 1U && r.sudoku_clear_req == 1U);
}

/* 首次数独区初始后退距离可调 + 后退采用菜单数独限速 + 双边线航向/横偏同时摆正车身。 */
static void sudoku_entry_backoff_speed_and_both_edge_align(void)
{
    TrackState r;
    TrackLapProfile lp;
    CarVisionObservation o = {0};
    TrackDrive cmd;
    unsigned i;
    uint32_t t = 0U;

    Track_StartWithRpm(&r, 400.0f);
    Track_LapDefaults(&lp);
    lp.sudoku_rpm = 180U;
    lp.sudoku_entry_back_cm = 40U;
    Track_SetLapProfile(&r, &lp);

    /* 过第 2 条斑马线进入二圈 -> 首次进入数独区域，先进入 ENTRY_BACK 且不启动 5 s 寻板计时。 */
    r.zebra_cross_count = 1U;
    r.zebra_cross_odom = -100.0f;
    o.confidence = 0.95f;
    o.element = VISION_ELEMENT_ZEBRA;
    o.valid_mask = VISION_DISTANCE_VALID | VISION_CURVATURE_VALID;
    o.distance_m = 0.80f;
    o.processing_age_ms = 0U;
    for (i = 0U; i < 2U; ++i)
    {
        ++o.sequence; t += 20U; o.received_ms = t;
        (void)Track_Step(&r, &o, 0.0f, 0.0f, 0.005f, 0.0f, 1U, 0U, t);
    }
    o.element = VISION_ELEMENT_NONE;
    o.valid_mask = VISION_CURVATURE_VALID;
    while (r.lap < 2U)
    {
        ++o.sequence; t += 20U; o.received_ms = t;
        (void)Track_Step(&r, &o, 0.01f, 0.01f, 0.005f, 0.0f, 1U, 0U, t);
    }
    assert(r.sudoku_stage == TRACK_SUDOKU_ENTRY_BACK && r.sudoku_zone_active == 1U);

    /* 两边线同时给航向误差（车头偏左 +0.20 rad）与横偏（偏左 0.05 m）：
     * 倒车必须输出负角速度纠正航向、正向横偏项抵消后合力仍应为负。 */
    o.valid_mask = VISION_CURVATURE_VALID | VISION_HEADING_VALID | VISION_LATERAL_VALID |
                   VISION_TRACK_CURVATURE_VALID;
    o.heading_rad = 0.20f;
    o.lateral_m = 0.05f;
    o.curvature_inv_m = 0.0f;
    o.track_curvature_inv_m = 0.0f;
    o.processing_age_ms = 0U;
    ++o.sequence; t += 20U; o.received_ms = t;
    cmd = Track_Step(&r, &o, -0.001f, -0.001f, 0.005f, 0.0f, 1U, 0U, t);
    assert(r.est_pose_valid == 1U);
    assert(fabsf(r.est_heading_rad - 0.20f) < 0.03f);
    assert(r.omega_ref < -0.10f); /* 航向项 -0.20 压过横偏项 +1.2*0.05=+0.06 */
    /* 初始后退速度按菜单数独限速 180 rpm（负方向）。 */
    for (i = 0U; i < 80U; ++i)
    {
        ++o.sequence; t += 5U; o.received_ms = t;
        cmd = Track_Step(&r, &o, -0.001f, -0.001f, 0.005f, 0.0f, 1U, 0U, t);
    }
    assert(r.sudoku_stage == TRACK_SUDOKU_ENTRY_BACK);
    assert(fabsf(cmd.target_rpm + 180.0f) < 8.0f);

    /* 后退满 40 cm 后自动切回 SEARCH 向前寻板。 */
    for (i = 0U; i < 400U && r.sudoku_stage == TRACK_SUDOKU_ENTRY_BACK; ++i)
    {
        ++o.sequence; t += 5U; o.received_ms = t;
        cmd = Track_Step(&r, &o, -0.001f, -0.001f, 0.005f, 0.0f, 1U, 0U, t);
    }
    assert(r.sudoku_stage == TRACK_SUDOKU_SEARCH && r.sudoku_zone_active == 1U);
}

static void lap_separated_ring_and_sudoku_speeds(void)
{
    TrackState r;
    TrackLapProfile lp;
    CarVisionObservation o = {0};
    TrackDrive cmd;
    unsigned i;

    Track_Start(&r);
    Track_LapDefaults(&lp);
    lp.lap1_rpm = 340U;
    lp.lap1_ring_rpm = 240U;
    lp.lap2_rpm = 270U;
    lp.lap2_ring_rpm = 185U;
    lp.sudoku_rpm = 125U;
    lp.ring_out_accel_x100 = TRACK_RING_OUT_ACCEL_MAX_X100; /* 本节只验证分圈轮速，关闭出环减速斜坡干扰 */
    Track_SetLapProfile(&r, &lp);

    o.valid_mask = VISION_CURVATURE_VALID;
    o.confidence = 1.0f;
    o.curvature_inv_m = 0.0f;
    o.element = VISION_ELEMENT_NONE;
    o.sequence = 1U;
    cmd = Track_Step(&r, &o, 0.005f, 0.005f, 0.005f, 0.0f, 1, 0, 0U);
    assert(r.lap == 1U && fabsf(cmd.target_rpm - 340.0f) < 1.5f);

    /* 第一圈进入环岛 -> 自动切到 lap1_ring_rpm = 240 rpm。 */
    o.element = VISION_ELEMENT_RING;
    for (i = 0U; i < 60U; ++i)
    {
        ++o.sequence;
        cmd = Track_Step(&r, &o, 0.004f, 0.004f, 0.005f, 0.0f, 1, 0, 5U + i * 5U);
    }
    assert(r.ring_active == 1U && fabsf(cmd.target_rpm - 240.0f) < 2.0f);

    /* 切到第二圈并进入环岛 -> 自动切到 lap2_ring_rpm = 185 rpm。 */
    r.lap = 2U;
    r.lap2_start_m = r.distance;
    for (i = 0U; i < 80U; ++i)
    {
        ++o.sequence;
        cmd = Track_Step(&r, &o, 0.003f, 0.003f, 0.005f, 0.0f, 1, 0, 310U + i * 5U);
    }
    assert(r.ring_active == 1U && fabsf(cmd.target_rpm - 185.0f) < 2.0f);

    /* 离开环岛回到第二圈直道 -> 恢复 lap2_rpm = 270 rpm。 */
    o.element = VISION_ELEMENT_NONE;
    for (i = 0U; i < 120U; ++i)
    {
        ++o.sequence;
        cmd = Track_Step(&r, &o, 0.004f, 0.004f, 0.005f, 0.0f, 1, 0, 800U + i * 5U);
    }
    assert(r.ring_active == 0U && fabsf(cmd.target_rpm - 270.0f) < 2.0f);

    /* 第二圈识别数独 Tag -> 按屏幕设定的 sudoku_rpm = 125 rpm 限速（非硬编码 100 rpm）。 */
    o.element = VISION_ELEMENT_TAG;
    o.valid_mask = VISION_CURVATURE_VALID | VISION_DISTANCE_VALID;
    o.distance_m = 1.2f;
    for (i = 0U; i < 100U; ++i)
    {
        ++o.sequence;
        cmd = Track_Step(&r, &o, 0.002f, 0.002f, 0.005f, 0.0f, 1, 0, 1500U + i * 5U);
    }
    assert(r.sudoku_zone_active == 1U && fabsf(cmd.target_rpm - 125.0f) < 2.0f);
}

/* Step 1 零内切 Frenet LQR：大小双环岛同一套参数零稳态内切 + 环内防噪曲率覆写 + 掉速防内切。 */
static void step1_ring_zero_inner_cut_lqr(void)
{
    TrackState r;
    TrackNavParams np;
    CarVisionObservation o = {0};
    unsigned i;

    /* 1. 同一套默认参数跑小左环岛 (R=0.45 m, k=+2.222/m) 与大右环岛 (R=0.90 m, k=-1.111/m)：
     *    各自从内切 5 cm 起步，闭环稳态横偏严格收敛至 < 3 mm（彻底无稳态内切）。 */
    const float radii[2] = { 0.45f, -0.90f };
    const float speeds[2] = { 0.85f, 1.15f };
    for (unsigned case_idx = 0U; case_idx < 2U; ++case_idx)
    {
        const float k_ring = 1.0f / radii[case_idx];
        const float v = speeds[case_idx];
        float lat = (k_ring > 0.0f) ? 0.05f : -0.05f;
        float hdg = 0.0f;
        float omega = v * k_ring;

        Track_StartWithRpm(&r, TRACK_MPS_TO_RPM(v));
        Track_NavDefaults(&np);
        np.curve_slow_enable = 0U;
        Track_SetNavParams(&r, &np);

        o.valid_mask = VISION_CURVATURE_VALID | VISION_LATERAL_VALID |
                       VISION_HEADING_VALID | VISION_TRACK_CURVATURE_VALID;
        o.element = VISION_ELEMENT_RING;
        o.confidence = 1.0f;
        o.track_curvature_inv_m = k_ring;
        /* 故意给一个偏大 40% 的前瞻 PP 曲率，验证环内绝不用它覆写 k_ff！ */
        o.curvature_inv_m = k_ring * 1.40f;
        o.processing_age_ms = 0U;

        for (i = 0U; i < 400U; ++i)
        {
            const float dl = (v - 0.5f * TRACK_WIDTH_M * omega) * 0.005f;
            const float dr = (v + 0.5f * TRACK_WIDTH_M * omega) * 0.005f;
            const CarVisionObservation *frame = NULL;
            if (i % 4U == 0U)
            {
                ++o.sequence;
                o.received_ms = i * 5U;
                o.lateral_m = lat;
                o.heading_rad = hdg;
                frame = &o;
            }
            (void)Track_Step(&r, frame, dl, dr, 0.005f, omega, 1, 0, i * 5U);
            omega = r.omega_ref;
            {
                float denom = fmaxf(0.45f, 1.0f - k_ring * lat);
                float dpsi = omega - (v * k_ring * cosf(hdg)) / denom;
                hdg += dpsi * 0.005f;
                lat += v * sinf(hdg) * 0.005f;
            }
        }
        assert(r.ring_active == 1U && r.est_pose_valid == 1U);
        assert(fabsf(lat) < 0.003f && fabsf(hdg) < 0.006f);
        assert(fabsf(r.omega_ref - v * k_ring) < 0.05f);
    }

    /* 2. 退化纯跟踪模式（stanley=0, heading_kp=0）过弯打滑掉速：实际车速 0.50 m/s < 指令 1.02 m/s，
     *    角速度必须按实测车速 v_meas=0.50 缩放，防止实际曲率翻倍内切。 */
    Track_StartWithRpm(&r, 300.0f);
    Track_NavDefaults(&np);
    np.stanley_enable = 0U;
    np.heading_kp_x100 = 0U;
    np.curve_slow_enable = 0U;
    Track_SetNavParams(&r, &np);
    r.distance = 0.50f;
    o.valid_mask = VISION_CURVATURE_VALID;
    o.element = VISION_ELEMENT_RING;
    o.curvature_inv_m = 2.0f;
    o.confidence = 1.0f;
    for (i = 0U; i < 40U; ++i)
    {
        ++o.sequence;
        o.received_ms = i * 5U;
        (void)Track_Step(&r, &o, 0.0025f, 0.0025f, 0.005f, 1.0f, 1, 0, i * 5U);
    }
    assert(fabsf(r.v_meas_mps - 0.50f) < 0.03f);
    assert(fabsf(r.omega_ref - 0.50f * 2.0f) < 0.08f);
}

/* Step 2 MPC 直通执行：即便 Flash v5 默认保留 stanley_enable=1，收到视觉 MPC 仅含曲率的 TYPE=1 帧时
 * 自动走 200 Hz 实测车速 × κ_mpc + 延迟对齐航向锁，且打滑掉速时航向锁与前馈曲率保持 100% 运动学一致。 */
static void step2_mpc_direct_tracking_and_heading_lock(void)
{
    TrackState r;
    TrackNavParams np;
    CarVisionObservation o = {0};
    unsigned i;

    Track_StartWithRpm(&r, 320.0f);
    Track_NavDefaults(&np);
    np.stanley_enable = 1U;      /* 模拟旧 Flash v5 残留开启状态 */
    np.curve_slow_enable = 0U;
    Track_SetNavParams(&r, &np);
    r.distance = 0.50f;

    /* 模拟 Step 2 香橙派发出的 MPC 帧：只置 VISION_CURVATURE_VALID（不含 bit0|bit1|bit5） */
    o.valid_mask = VISION_CURVATURE_VALID;
    o.element = VISION_ELEMENT_RING;
    o.curvature_inv_m = 2.0f; /* 左环岛 R=0.50 m 最优 MPC 曲率 */
    o.confidence = 1.0f;

    /* 实测轮速掉到 0.60 m/s（低于 320 rpm ≈ 1.09 m/s），按真实圆周角速度 0.60 * 2.0 = 1.20 rad/s 运动 */
    for (i = 0U; i < 60U; ++i)
    {
        const float v_real = 0.60f;
        const float omega_real = v_real * 2.0f;
        const float dl = (v_real - 0.5f * TRACK_WIDTH_M * omega_real) * 0.005f;
        const float dr = (v_real + 0.5f * TRACK_WIDTH_M * omega_real) * 0.005f;
        const CarVisionObservation *frame = NULL;
        if (i % 4U == 0U)
        {
            ++o.sequence;
            o.received_ms = i * 5U;
            frame = &o;
        }
        (void)Track_Step(&r, frame, dl, dr, 0.005f, omega_real, 1, 0, i * 5U);
    }
    /* 1. 未被旧 Stanley 劫持（est_pose_valid=0, track_curve_valid=0） */
    assert(r.track_curve_valid == 0U && r.ring_active == 1U);
    /* 2. 航向锁理想偏航 κ * ds 与实测陀螺完全吻合（heading_err ≈ 0），角速度精确跟踪 0.60 * 2.0 = 1.20 rad/s */
    assert(fabsf(r.heading_err) < 0.02f);
    assert(fabsf(r.omega_ref - 1.20f) < 0.06f);
}

/* 第 5 节：独立环岛失效保护、同包 5 ms 反复读取防续期、串口断流、连续估计超限、
 * 220 ms 后保持锁存、禁串断路、出环直道恢复、断路紧接弯、停车后旧包重放与环岛不抬高更低圈速测试。 */
static void ring_entry_response_suite(void)
{
    for (int sign = -1; sign <= 1; sign += 2)
    {
        TrackState r;
        TrackLapProfile lp;
        CarVisionObservation o = {0};
        TrackDrive drive;
        Track_StartAtLap(&r, 520.f, 1U);
        Track_LapDefaults(&lp);
        lp.lap1_rpm = lp.lap1_ring_rpm = 520;
        Track_SetLapProfile(&r, &lp);
        o.element = VISION_ELEMENT_RING;
        o.confidence = 1.f;
        o.curvature_inv_m = sign * 1.5f;
        o.valid_mask = VISION_CURVATURE_VALID;
        o.sequence = 1;
        Track_Step(&r, &o, .009f, .009f, .005f, 0, 1, 0, 5);
        assert(!r.entry_watch && !r.entry_braking);
        o.valid_mask |= VISION_DISTANCE_VALID;
        o.distance_m = .25f;
        ++o.sequence;
        Track_Step(&r, &o, .009f, .009f, .005f, 0, 1, 0, 10);
        assert(r.entry_braking && !r.entry_watch);
        o.distance_m = 0;
        ++o.sequence;
        Track_Step(&r, &o, .006f, .006f, .005f, 0, 1, 0, 15);
        assert(r.entry_watch && !r.entry_recover);
        for (int i = 1; i <= 13; ++i) {
            if (i % 3 == 0) ++o.sequence;
            Track_Step(&r, &o, .009f, .009f, .005f, 0, 1, 0, 15 + 5*i);
        }
        assert(r.entry_recover);
        TrackState good = r;
        for (int i = 1; i <= 12; ++i) {
            ++o.sequence;
            Track_Step(&good, &o, .006f, .006f, .005f, sign*2.5f, 1, 0, 80 + 5*i);
        }
        assert(good.entry_confirmed && !good.entry_watch && !good.entry_recover);
        o.element = VISION_ELEMENT_NONE;
        o.valid_mask = VISION_CURVATURE_VALID;
        o.curvature_inv_m = 0;
        /* 故障判定窗口为 0.40 m：0.009 m/拍需 45 拍以上才触发。 */
        for (int i = 1; i <= 50; ++i) {
            ++o.sequence;
            drive = Track_Step(&r, &o, .009f, .009f, .005f, -sign*.5f, 1, 0, 80 + 5*i);
        }
        assert(r.phase == TRACK_SEGMENT_FAULT && r.fault_reason == TRACK_FAULT_RING_ENTRY);
        assert(drive.target_rpm == 0.f && drive.turn_pwm == 0.f);
    }
}

static void ring_failsafe_and_stale_packet_suite(void)
{
    TrackState r;
    TrackLapProfile lp;
    CarVisionObservation o = {0};
    TrackDrive cmd;
    unsigned i;

    /* 1. 环岛限速绝不抬高原本更低的圈速（lap1_rpm=160, lap1_ring_rpm=240 -> target_rpm <= 160）。 */
    Track_StartAtLap(&r, 160.0f, 1U);
    Track_LapDefaults(&lp);
    lp.lap1_rpm = 160U;
    lp.lap1_ring_rpm = 240U;
    Track_SetLapProfile(&r, &lp);
    o.valid_mask = VISION_CURVATURE_VALID;
    o.confidence = 1.0f;
    o.curvature_inv_m = 1.5f;
    o.element = VISION_ELEMENT_RING;
    o.sequence = 1U;
    for (i = 0U; i < 40U; ++i)
    {
        ++o.sequence;
        o.received_ms = i * 5U;
        cmd = Track_Step(&r, &o, 0.002f, 0.002f, 0.005f, 0.5f, 1U, 0U, i * 5U);
    }
    assert(r.ring_active == 1U && r.ring_fs_armed == 1U && r.ring_failsafe == 0U);
    assert(cmd.target_rpm <= 160.5f);

    /* 2. 同包（相同 sequence）被 5 ms 循环反复读取：不得刷新 last_road_ms / last_curve_ms，
     *    到 260 ms（先预降速 ring_failsafe=1）必须锁存 ring_failsafe=2、清旧转向并制动。 */
    Track_StartAtLap(&r, 260.0f, 1U);
    memset(&o, 0, sizeof(o));
    o.valid_mask = VISION_CURVATURE_VALID;
    o.confidence = 1.0f;
    o.curvature_inv_m = 2.0f;
    o.element = VISION_ELEMENT_RING;
    o.sequence = 10U;
    o.received_ms = 100U;
    o.processing_age_ms = 30U;
    cmd = Track_Step(&r, &o, 0.004f, 0.004f, 0.005f, 1.0f, 1U, 0U, 100U);
    assert(r.last_road_ms == 70U && r.last_curve_ms == 70U && r.ring_fs_armed == 1U);
    {
        int saw_warn = 0;
        for (i = 1U; i * 5U <= TRACK_RING_FS_BLIND_MAX_MS; ++i)
        {
            uint32_t t = 100U + i * 5U;
            /* 故意反复传同一个 sequence=10 的旧包！ */
            cmd = Track_Step(&r, &o, 0.003f, 0.003f, 0.005f, 1.0f, 1U, 0U, t);
            assert(r.last_road_ms == 70U && r.last_curve_ms == 70U);
            if (r.ring_failsafe == 1U) saw_warn = 1;
            if (t - 100U < TRACK_RING_FS_BLIND_MAX_MS) assert(r.ring_failsafe != 2U);
        }
        assert(saw_warn == 1);
        assert(r.ring_failsafe == 2U);
        assert(fabsf(r.last_curve) < 1e-4f && fabsf(r.omega_ref) < 1e-4f);
        assert(cmd.target_rpm < 180.0f);
    }

    /* 2b. 环岛 BEGIN/等待阶段：视觉在线但按策略暂不发曲率，新鲜 Ring+DISTANCE
     *     帧不得消耗盲行预算（否则车还没开始转向就骤停）；真正断流 260 ms 才失效。 */
    {
        TrackState rb;
        Track_StartAtLap(&rb, 260.0f, 1U);
        memset(&o, 0, sizeof(o));
        o.valid_mask = VISION_CURVATURE_VALID | VISION_DISTANCE_VALID;
        o.confidence = 1.0f;
        o.curvature_inv_m = 1.5f;
        o.distance_m = 0.5f;
        o.element = VISION_ELEMENT_RING;
        o.sequence = 1U;
        o.received_ms = 100U;
        o.processing_age_ms = 20U;
        cmd = Track_Step(&rb, &o, 0.004f, 0.004f, 0.005f, 1.0f, 1U, 0U, 100U);
        assert(rb.ring_active == 1U && rb.ring_fs_armed == 1U && rb.ring_failsafe == 0U);
        o.valid_mask = VISION_DISTANCE_VALID; /* 只有元素距离，没有曲率 */
        for (i = 1U; i <= 25U; ++i)
        {
            const uint32_t t = 100U + i * 20U;
            ++o.sequence;
            o.received_ms = t;
            o.processing_age_ms = 20U;
            cmd = Track_Step(&rb, &o, 0.004f, 0.004f, 0.005f, 1.0f, 1U, 0U, t);
            assert(rb.ring_failsafe == 0U && cmd.target_rpm > 0.0f);
        }
        /* 估计/实测曲率预算 700 ms：此刻约 520 ms，仍在允许范围内。 */
        assert(rb.ring_failsafe == 0U);
        /* 完全断流超过 TRACK_RING_FS_BLIND_MAX_MS 才触发失效制动。 */
        for (i = 1U; i <= (TRACK_RING_FS_BLIND_MAX_MS / 5U) + 10U; ++i)
        {
            const uint32_t t = 600U + i * 5U;
            (void)Track_Step(&rb, NULL, 0.0f, 0.0f, 0.005f, 0.0f, 1U, 0U, t);
        }
        assert(rb.ring_failsafe == 2U);
    }

    /* 3. 串口断流（o == NULL）超过 220 ms 导致 ring_active 清除后，ring_failsafe=2 仍保持锁存，
     *    且绝不串入 TRACK_SEGMENT_GAP 断路盲走；连续 TRACK_RING_FS_RECOVERY_FRAMES 帧新实测道路包才解除保护。 */
    {
        uint32_t t0 = 100U + TRACK_RING_FS_BLIND_MAX_MS + 5U;
        for (i = 0U; i < 60U; ++i)
        {
            uint32_t t = t0 + i * 5U;
            cmd = Track_Step(&r, NULL, 0.001f, 0.001f, 0.005f, 0.0f, 1U, 0U, t);
        }
        assert(r.ring_active == 0U);
        assert(r.ring_fs_armed == 1U && r.ring_failsafe == 2U);
        assert(cmd.target_rpm == 0.0f && fabsf(cmd.turn_pwm) < 1e-4f);
        /* 即使此时塞入 GAP 帧，因为 ring_fs_armed=1 绝不能串入普通断路盲走！ */
        r.straight_m = 0.50f;
        r.distance = 5.0f;
        t0 += 320U;
        for (i = 0U; i < 5U; ++i)
        {
            ++o.sequence;
            o.valid_mask = 0U;
            o.element = VISION_ELEMENT_GAP;
            o.received_ms = t0 + i * 20U;
            o.processing_age_ms = 20U;
            cmd = Track_Step(&r, &o, 0.0f, 0.0f, 0.005f, 0.0f, 1U, 1U, t0 + i * 20U);
            assert(r.phase == TRACK_SEGMENT_TRACK && r.ring_failsafe == 2U);
        }
        /* 停车后重放高龄旧包（processing_age_ms=TRACK_OBS_FRESH_MAX_MS）不得解除保护！ */
        t0 += 120U;
        ++o.sequence;
        o.valid_mask = VISION_CURVATURE_VALID;
        o.element = VISION_ELEMENT_NONE;
        o.curvature_inv_m = 0.0f;
        o.received_ms = t0;
        o.processing_age_ms = TRACK_OBS_FRESH_MAX_MS;
        (void)Track_Step(&r, &o, 0.0f, 0.0f, 0.005f, 0.0f, 1U, 1U, t0);
        assert(r.ring_failsafe == 2U && r.ring_fs_recovery_frames == 0U);
        /* 不足 TRACK_RING_FS_RECOVERY_FRAMES 帧不解锁；收满立即解锁并以 >=0.24 m/s 起步跨过死区。 */
        for (i = 0U; i + 1U < TRACK_RING_FS_RECOVERY_FRAMES; ++i)
        {
            ++o.sequence;
            o.received_ms = t0 + 20U + i * 20U;
            o.processing_age_ms = 25U;
            (void)Track_Step(&r, &o, 0.0f, 0.0f, 0.005f, 0.0f, 1U, 1U, t0 + 20U + i * 20U);
            assert(r.ring_failsafe == 2U);
        }
        ++o.sequence;
        o.received_ms = t0 + 20U + i * 20U;
        o.processing_age_ms = 25U;
        cmd = Track_Step(&r, &o, 0.0f, 0.0f, 0.005f, 0.0f, 1U, 1U, o.received_ms);
        assert(r.ring_failsafe == 0U && r.ring_fs_armed == 0U && cmd.target_rpm > 60.0f);
    }

    /* 4. 连续估计包（bit2|bit4，不同 sequence）不得刷新实测时钟/里程；超过 TRACK_RING_FS_EST_MAX_MS / M 必触发 failsafe=2。 */
    Track_StartAtLap(&r, 260.0f, 1U);
    memset(&o, 0, sizeof(o));
    o.valid_mask = VISION_CURVATURE_VALID;
    o.confidence = 1.0f;
    o.curvature_inv_m = 1.8f;
    o.element = VISION_ELEMENT_RING;
    o.sequence = 1U;
    o.received_ms = 100U;
    o.processing_age_ms = 20U;
    (void)Track_Step(&r, &o, 0.004f, 0.004f, 0.005f, 1.0f, 1U, 0U, 100U);
    assert(r.ring_last_measured_ms == 80U);
    for (i = 1U; i <= (TRACK_RING_FS_EST_MAX_MS / 20U) + 10U; ++i)
    {
        uint32_t t = 100U + i * 20U;
        ++o.sequence;
        o.valid_mask = VISION_CURVATURE_VALID | VISION_CURVATURE_ESTIMATED;
        o.received_ms = t;
        o.processing_age_ms = 20U;
        cmd = Track_Step(&r, &o, 0.015f, 0.015f, 0.005f, 1.0f, 1U, 0U, t);
        assert(r.ring_last_measured_ms == 80U);
    }
    assert(r.ring_failsafe == 2U && fabsf(r.last_curve) < 1e-4f && fabsf(r.omega_ref) < 1e-4f);

    /* 5. 出环刚转直恢复：正常退出环岛后连续实测直道自动解除保护域，不误触发 failsafe。 */
    Track_StartAtLap(&r, 260.0f, 1U);
    memset(&o, 0, sizeof(o));
    o.valid_mask = VISION_CURVATURE_VALID;
    o.confidence = 1.0f;
    o.curvature_inv_m = 1.5f;
    o.element = VISION_ELEMENT_RING;
    o.sequence = 1U;
    o.received_ms = 100U;
    o.processing_age_ms = 20U;
    (void)Track_Step(&r, &o, 0.004f, 0.004f, 0.005f, 1.0f, 1U, 0U, 100U);
    o.element = VISION_ELEMENT_NONE;
    o.curvature_inv_m = 0.0f;
    for (i = 1U; i <= 18U; ++i)
    {
        uint32_t t = 100U + i * 20U;
        ++o.sequence;
        o.received_ms = t;
        o.processing_age_ms = 20U;
        cmd = Track_Step(&r, &o, 0.012f, 0.012f, 0.005f, 0.0f, 1U, 0U, t);
        assert(r.ring_failsafe == 0U);
    }
    assert(r.ring_active == 0U && r.ring_fs_armed == 0U && cmd.target_rpm > 200.0f);

    /* 6. 普通断路紧接急弯：非环岛域正常进断路盲走 1.6 m，接回 3 帧实测弯道立刻出断路并转弯。 */
    Track_StartAtLap(&r, 240.0f, 1U);
    r.distance = 5.0f;
    r.straight_m = 0.50f;
    r.last_gap = -100.0f;
    memset(&o, 0, sizeof(o));
    o.element = VISION_ELEMENT_GAP;
    o.valid_mask = 0U;
    o.confidence = 0.9f;
    for (i = 0U; i < 4U; ++i)
    {
        ++o.sequence;
        o.received_ms = 100U + i * 20U;
        (void)Track_Step(&r, &o, 0.004f, 0.004f, 0.005f, 0.0f, 1U, 0U, 100U + i * 20U);
    }
    assert(r.phase == TRACK_SEGMENT_GAP);
    for (i = 0U; i < 170U; ++i)
    {
        (void)Track_Step(&r, NULL, 0.010f, 0.010f, 0.005f, 0.0f, 1U, 0U, 200U + i * 5U);
    }
    assert(r.phase == TRACK_SEGMENT_GAP);
    o.element = VISION_ELEMENT_NONE;
    o.valid_mask = VISION_CURVATURE_VALID;
    o.curvature_inv_m = -2.2f;
    for (i = 0U; i < 3U; ++i)
    {
        ++o.sequence;
        o.received_ms = 1100U + i * 20U;
        cmd = Track_Step(&r, &o, 0.004f, 0.004f, 0.005f, 0.0f, 1U, 0U, 1100U + i * 20U);
    }
    assert(r.phase == TRACK_SEGMENT_TRACK && r.ring_failsafe == 0U && cmd.turn_pwm < -400.0f);

    /* 7. 出环未回正预测预算耗尽刹停后：停稳 350 ms 收到新鲜估计引导（DRIFT_RECOVER/GYRO_PREDICT）
     *    自动以 0.24 m/s 强转向（0.85×）朝白路偏转爬行，连收 2 帧实测立刻恢复正常巡航；
     *    即便曾进入 stage=4，只要收到新鲜引导或双边实测立刻唤醒绝不永久摆烂！ */
    Track_StartAtLap(&r, 220.0f, 1U);
    memset(&o, 0, sizeof(o));
    o.valid_mask = VISION_CURVATURE_VALID;
    o.confidence = 1.0f;
    o.curvature_inv_m = -1.6f; /* 右环（左正坐标下右转为负） */
    o.element = VISION_ELEMENT_RING;
    o.sequence = 1U;
    o.received_ms = 100U;
    o.processing_age_ms = 20U;
    (void)Track_Step(&r, &o, 0.004f, 0.004f, 0.005f, -1.0f, 1U, 0U, 100U);
    assert(r.ring_last_turn_sign == -1);
    /* 连续丢线超过环岛预测续行上限（900 ms）触发 failsafe=2 并刹停 */
    for (i = 1U; i <= (TRACK_RING_FS_BLIND_MAX_MS / 5U) + 60U; ++i)
    {
        uint32_t t = 100U + i * 5U;
        ++o.sequence;
        o.valid_mask = 0U;
        o.element = VISION_ELEMENT_NONE;
        o.received_ms = t;
        o.processing_age_ms = 20U;
        cmd = Track_Step(&r, &o, 0.002f, 0.002f, 0.005f, 0.0f, 1U, 0U, t);
    }
    assert(r.ring_failsafe == 2U && r.ring_fs_stop_ms != 0U && cmd.target_rpm == 0.0f);
    /* 停稳满 350 ms 后收到新鲜估计曲率（+2.5 /m，指引向左回正）-> 进入 stage=1 强转向低速回正 */
    {
        uint32_t t_base = r.ring_fs_stop_ms + TRACK_RING_FS_SETTLE_MS + 20U;
        ++o.sequence;
        o.valid_mask = VISION_CURVATURE_VALID | VISION_CURVATURE_ESTIMATED;
        o.curvature_inv_m = 2.5f;
        o.received_ms = t_base;
        o.processing_age_ms = 20U;
        cmd = Track_Step(&r, &o, 0.0f, 0.0f, 0.005f, 0.0f, 1U, 1U, t_base);
        assert(r.ring_failsafe == 2U && r.ring_fs_recover_stage == 1U);
        assert(cmd.target_rpm > 60.0f && cmd.target_rpm < 85.0f && cmd.turn_pwm > 500.0f);
        /* 连续 TRACK_RING_FS_RECOVERY_FRAMES (2) 帧新鲜实测恢复正常巡航，且立即强转向起步！ */
        for (i = 1U; i <= TRACK_RING_FS_RECOVERY_FRAMES; ++i)
        {
            ++o.sequence;
            o.valid_mask = VISION_CURVATURE_VALID;
            o.curvature_inv_m = 2.2f;
            o.received_ms = t_base + i * 20U;
            cmd = Track_Step(&r, &o, 0.0f, 0.0f, 0.005f, 0.0f, 1U, 0U, t_base + i * 20U);
        }
        assert(r.ring_failsafe == 0U && r.ring_fs_recover_stage == 0U && r.ring_fs_armed == 0U);
        assert(r.speed_cmd >= TRACK_RECOVER_LAUNCH_V_MPS - 0.01f);
        assert(cmd.turn_pwm > 500.0f);
        assert(r.straight_m == 0.0f);
    }

    /* 8. 纯蓝盲区原地高力矩陀螺找线：先同向扫 +45°、再反向扫 -55°，未见线则暂停待命(stage=4)；
     *    一旦人工转动或画面见到新视觉引导，stage=4 立即唤醒绝不永久摆烂！ */
    Track_StartAtLap(&r, 220.0f, 1U);
    memset(&o, 0, sizeof(o));
    o.valid_mask = VISION_CURVATURE_VALID;
    o.confidence = 1.0f;
    o.curvature_inv_m = -1.6f; /* 右环 (-1) */
    o.element = VISION_ELEMENT_RING;
    o.sequence = 1U;
    o.received_ms = 100U;
    o.processing_age_ms = 20U;
    (void)Track_Step(&r, &o, 0.004f, 0.004f, 0.005f, -1.0f, 1U, 0U, 100U);
    for (i = 1U; i <= (TRACK_RING_FS_BLIND_MAX_MS / 5U) + 60U; ++i)
    {
        uint32_t t = 100U + i * 5U;
        ++o.sequence;
        o.valid_mask = 0U;
        o.element = VISION_ELEMENT_NONE;
        o.received_ms = t;
        o.processing_age_ms = 20U;
        (void)Track_Step(&r, &o, 0.002f, 0.002f, 0.005f, 0.0f, 1U, 0U, t);
    }
    assert(r.ring_failsafe == 2U && r.ring_fs_stop_ms != 0U);
    {
        uint32_t t = r.ring_fs_stop_ms + TRACK_RING_FS_SETTLE_MS + 10U;
        int saw_stage2 = 0, saw_stage3 = 0;
        float sim_gyro = 0.0f;
        for (i = 0U; i < 600U; ++i)
        {
            float target_gyro = 0.0f;
            if (r.ring_fs_recover_stage == 2U) target_gyro = -2.0f;
            else if (r.ring_fs_recover_stage == 3U) target_gyro = 2.0f;
            sim_gyro += 0.14f * (target_gyro - sim_gyro);
            ++o.sequence;
            o.valid_mask = 0U;
            o.received_ms = t;
            o.processing_age_ms = 20U;
            cmd = Track_Step(&r, &o, 0.0f, 0.0f, 0.005f, sim_gyro, 1U, 0U, t);
            assert(cmd.target_rpm == 0.0f); /* 原地找线全程零前速 */
            if (r.ring_fs_recover_stage == 2U)
            {
                saw_stage2 = 1;
                assert(cmd.turn_pwm < -100.0f);
            }
            else if (r.ring_fs_recover_stage == 3U)
            {
                saw_stage3 = 1;
                assert(cmd.turn_pwm > 100.0f);
            }
            if (r.ring_fs_recover_stage == 4U) break;
            t += 5U;
        }
        assert(saw_stage2 == 1 && saw_stage3 == 1 && r.ring_fs_recover_stage == 4U);
        assert(cmd.target_rpm == 0.0f && fabsf(cmd.turn_pwm) < 1e-4f);
        /* 关键回归：即使已经进入 stage=4，只要见到新鲜估计引导立即唤醒恢复转向，绝不摆烂！ */
        t += 20U;
        ++o.sequence;
        o.valid_mask = VISION_CURVATURE_VALID | VISION_CURVATURE_ESTIMATED;
        o.curvature_inv_m = -2.4f;
        o.received_ms = t;
        o.processing_age_ms = 20U;
        cmd = Track_Step(&r, &o, 0.0f, 0.0f, 0.005f, 0.0f, 1U, 1U, t);
        assert(r.ring_fs_recover_stage == 1U && cmd.target_rpm > 60.0f && cmd.turn_pwm < -500.0f);
    }
}

/* 陀螺仪 + 里程计前瞻视觉丢失预测专项回归（覆盖 H 图 3 个易丢线点与香橙派卡顿）：
 *   1. 环岛中段丢线：200 Hz 陀螺圆弧续行不停车；累计转角过 275°->350° 自动按缓和曲线回正至出环切线；
 *   2. 急弯/S 弯丢线（即便末帧曲率抖低）：融合陀螺物理曲率与斜率 dκ/ds，200 ms 后依然保持陀螺航向闭环；
 *   3. 香橙派卡顿 500 ms (o==NULL)：平滑前瞻续行不骤停，来新实测帧零延迟恢复且不误触断路。 */
static void gyro_predictive_visual_loss_suite(void)
{
    TrackState r;
    CarVisionObservation o = {0};
    TrackDrive cmd;
    unsigned i;

    /* 1. 热点 #1（左上环岛 + 出环口）：绕行至 180° 处丢线不停车、沿圆弧续转；至 315°/355° 平滑回正切线。 */
    Track_StartAtLap(&r, 260.0f, 1U);
    memset(&o, 0, sizeof(o));
    o.valid_mask = VISION_CURVATURE_VALID | VISION_TRACK_CURVATURE_VALID;
    o.confidence = 1.0f;
    o.curvature_inv_m = -1.8f;
    o.track_curvature_inv_m = -1.8f;
    o.element = VISION_ELEMENT_RING;
    for (i = 0U; i < 60U; ++i)
    {
        uint32_t t = 100U + i * 5U;
        ++o.sequence;
        o.received_ms = t;
        o.processing_age_ms = 15U;
        /* 车速 ~0.8 m/s、右转陀螺角速度 -1.44 rad/s (κ=-1.8/m) */
        cmd = Track_Step(&r, &o, 0.004f, 0.004f, 0.005f, -1.44f, 1U, 0U, t);
    }
    assert(r.ring_fs_armed == 1U && r.ring_yaw_valid == 1U && r.pred_k_ring < -1.2f);
    /* 模拟绕至 180° 处视觉完全失明 450 ms（旧版 260 ms 直接刹停摆烂） */
    r.yaw = r.ring_entry_yaw - 3.14f;
    r.anchor_yaw = r.yaw;
    r.anchor_dist = r.distance;
    r.ring_accum_yaw = 3.14f;
    for (i = 0U; i < 90U; ++i)
    {
        uint32_t t = 400U + i * 5U;
        cmd = Track_Step(&r, NULL, 0.002f, 0.002f, 0.005f, -0.60f, 1U, 0U, t);
        assert(r.ring_failsafe < 2U);
    }
    assert(r.vis_pred_active == 1U && r.vis_pred_mode == 3U);
    assert(cmd.target_rpm > 80.0f && r.curve_cmd < -1.2f && cmd.turn_pwm < -200.0f);
    /* 模拟继续转到 315°（出环黄箭头口）：预测曲率必须比环内明显回正衰减；到 355° 完全归零锁直！ */
    {
        float k_mid = r.curve_cmd;
        r.yaw = r.ring_entry_yaw - 5.50f; /* ~315° */
        r.ring_accum_yaw = 5.50f;
        cmd = Track_Step(&r, NULL, 0.002f, 0.002f, 0.005f, -0.35f, 1U, 0U, 855U);
        assert(r.curve_cmd < 0.0f && fabsf(r.curve_cmd) < fabsf(k_mid) * 0.70f);
        r.yaw = r.ring_entry_yaw - 6.20f; /* ~355° */
        r.ring_accum_yaw = 6.20f;
        cmd = Track_Step(&r, NULL, 0.002f, 0.002f, 0.005f, 0.0f, 1U, 0U, 860U);
        assert(fabsf(r.curve_cmd) < 1e-4f);
    }

    /* 2. 热点 #2/#3（中上 S 弯 / 中右急弯）：丢线前最后 1 帧视觉曲率抖低，但物理陀螺仍在猛转 ->
     *    预测器融合陀螺曲率并在 450 ms 内全程保持 200 Hz 陀螺航向闭环（不再 200 ms 就抛弃锚点）。 */
    Track_StartAtLap(&r, 280.0f, 1U);
    memset(&o, 0, sizeof(o));
    o.valid_mask = VISION_CURVATURE_VALID | VISION_TRACK_CURVATURE_VALID;
    o.confidence = 1.0f;
    o.element = VISION_ELEMENT_NONE;
    for (i = 0U; i < 40U; ++i)
    {
        uint32_t t = 100U + i * 5U;
        ++o.sequence;
        o.curvature_inv_m = -2.2f;
        o.track_curvature_inv_m = -2.2f;
        o.received_ms = t;
        o.processing_age_ms = 15U;
        (void)Track_Step(&r, &o, 0.004f, 0.004f, 0.005f, -1.76f, 1U, 0U, t);
    }
    /* 丢线前 1 帧抖低到 -0.3 /m，随后边线出画发 valid_mask=0 持续 450 ms */
    ++o.sequence;
    o.curvature_inv_m = -0.3f;
    o.track_curvature_inv_m = -0.3f;
    o.received_ms = 305U;
    (void)Track_Step(&r, &o, 0.004f, 0.004f, 0.005f, -1.70f, 1U, 0U, 305U);
    for (i = 0U; i < 90U; ++i)
    {
        uint32_t t = 310U + i * 5U;
        ++o.sequence;
        o.valid_mask = 0U;
        o.received_ms = t;
        /* 故意给略偏直的陀螺实测，检验 200 Hz 航向闭环是否在 >200 ms 后持续产生纠偏 heading_err！ */
        cmd = Track_Step(&r, &o, 0.002f, 0.002f, 0.005f, -0.30f, 1U, 0U, t);
    }
    assert(r.vis_pred_active == 1U && r.vis_pred_mode == 2U);
    assert(r.curve_cmd < -1.0f && r.heading_err < -0.05f && cmd.turn_pwm < -400.0f);
    assert(r.straight_m == 0.0f);
    /* 边线恢复实测双边：立刻退出预测模式并无缝接管。 */
    ++o.sequence;
    o.valid_mask = VISION_CURVATURE_VALID | VISION_TRACK_CURVATURE_VALID;
    o.curvature_inv_m = 1.6f;
    o.track_curvature_inv_m = 1.6f;
    o.received_ms = 765U;
    cmd = Track_Step(&r, &o, 0.002f, 0.002f, 0.005f, 0.0f, 1U, 0U, 765U);
    assert(r.vis_pred_active == 0U && r.degraded == 0U && r.curve_cmd > 1.5f && cmd.turn_pwm > 300.0f);

    /* 3. 香橙派卡顿 450 ms (o == NULL)：120 ms 内走延迟航向锁，120 ms 后 C1 无缝切入回旋线预测续行不停车。 */
    Track_StartAtLap(&r, 280.0f, 1U);
    memset(&o, 0, sizeof(o));
    o.valid_mask = VISION_CURVATURE_VALID | VISION_TRACK_CURVATURE_VALID;
    o.confidence = 1.0f;
    o.curvature_inv_m = 1.8f;
    o.track_curvature_inv_m = 1.8f;
    for (i = 0U; i < 30U; ++i)
    {
        uint32_t t = 100U + i * 5U;
        ++o.sequence;
        o.received_ms = t;
        o.processing_age_ms = 15U;
        (void)Track_Step(&r, &o, 0.004f, 0.004f, 0.005f, 1.44f, 1U, 0U, t);
    }
    for (i = 0U; i < 90U; ++i)
    {
        uint32_t t = 250U + i * 5U;
        cmd = Track_Step(&r, NULL, 0.002f, 0.002f, 0.005f, 0.40f, 1U, 0U, t);
    }
    assert(r.vis_pred_active == 1U && r.vis_pred_mode == 2U);
    assert(cmd.target_rpm > 80.0f && r.curve_cmd > 0.9f && cmd.turn_pwm > 300.0f);
}

/* 入弯预瞄前馈：前瞻曲率提前给转向；摩擦椭圆已删除，弯内加速固定按 TRACK_ACCEL_UP_MPS2。 */
static void preview_feedforward_and_friction_ellipse(void)
{
    TrackState a, b;
    CarVisionObservation oa = {0}, ob = {0};
    float v = TRACK_RPM_TO_MPS(300.0f);
    unsigned i;

    /* 1. 入弯过渡段近端 |k|=0.6、前瞻 k=2.0：前瞻更大时应显著加大转向前馈。 */
    Track_StartWithRpm(&a, 300.0f);
        set_floor_low(&a);
    Track_StartWithRpm(&b, 300.0f);
        set_floor_low(&b);
    oa.valid_mask = ob.valid_mask = VISION_CURVATURE_VALID | VISION_LATERAL_VALID |
                   VISION_HEADING_VALID | VISION_TRACK_CURVATURE_VALID;
    oa.confidence = ob.confidence = 1.0f;
    oa.track_curvature_inv_m = ob.track_curvature_inv_m = 0.6f;
    oa.curvature_inv_m = 2.0f;
    ob.curvature_inv_m = 0.6f;
    for (i = 0; i < 40U; ++i)
    {
        ++oa.sequence;
        ++ob.sequence;
        (void)Track_Step(&a, &oa, v * 0.005f, v * 0.005f, 0.005f, 0.0f, 1, 0, i * 5U);
        (void)Track_Step(&b, &ob, v * 0.005f, v * 0.005f, 0.005f, 0.0f, 1, 0, i * 5U);
    }
    assert(fabsf(a.omega_ref) > 1.5f * fabsf(b.omega_ref));

    /* 2. 纠偏方向的前瞻曲率不当前馈：横偏 +0.10 m、前瞻 -2.0 与前瞻 0 基本一致。 */
    Track_StartWithRpm(&a, 300.0f);
        set_floor_low(&a);
    Track_StartWithRpm(&b, 300.0f);
        set_floor_low(&b);
    oa.track_curvature_inv_m = ob.track_curvature_inv_m = 0.0f;
    oa.curvature_inv_m = -2.0f;
    ob.curvature_inv_m = 0.0f;
    oa.lateral_m = ob.lateral_m = 0.10f;
    oa.heading_rad = ob.heading_rad = 0.0f;
    oa.sequence = ob.sequence = 0U;
    for (i = 0; i < 40U; ++i)
    {
        ++oa.sequence;
        ++ob.sequence;
        (void)Track_Step(&a, &oa, v * 0.005f, v * 0.005f, 0.005f, 0.0f, 1, 0, i * 5U);
        (void)Track_Step(&b, &ob, v * 0.005f, v * 0.005f, 0.005f, 0.0f, 1, 0, i * 5U);
    }
    assert(fabsf(a.omega_ref - b.omega_ref) < 0.15f);

    /* 3. 摩擦椭圆已删除：连续限速下 k=4→1.061，切到 k=2→1.50 后按固定 TRACK_ACCEL_UP_MPS2 加速。 */
    {
        float v_corner = sqrtf(TRACK_LAT_ACCEL_DEFAULT_MPS2 / 4.0f);
        float ds = 0.002f; /* 小于近预瞄距离，历史回查取初始 0 不锁旧曲率 */
        float before;
        Track_StartWithRpm(&a, 800.0f);
        set_floor_low(&a);
        oa.curvature_inv_m = 4.0f;
        oa.track_curvature_inv_m = 4.0f;
        oa.lateral_m = oa.heading_rad = 0.0f;
        oa.sequence = 0U;
        for (i = 0; i < 80U; ++i)
        {
            ++oa.sequence;
            (void)Track_Step(&a, &oa, ds, ds, 0.005f, 0.0f, 1, 0, i * 5U);
        }
        assert(a.speed_cmd <= v_corner + 0.02f && a.speed_cmd > v_corner - 0.02f);
        before = a.speed_cmd;
        oa.curvature_inv_m = oa.track_curvature_inv_m = 2.0f; /* sqrt(4.5/2)=1.50 m/s */
        ++oa.sequence;
        (void)Track_Step(&a, &oa, ds, ds, 0.005f, 0.0f, 1, 0, 400);
        assert(a.speed_cmd - before > 0.0f);
        assert(a.speed_cmd - before <= TRACK_ACCEL_UP_MPS2 * 0.005f + 1e-4f);
    }

    /* 4. 远端预瞄曲率（TYPE=1 v3）：近端仍直时，远端 κ=10 提前降速。 */
    {
        float v_straight = TRACK_RPM_TO_MPS(500.0f);
        Track_StartWithRpm(&a, 500.0f);
        set_floor_low(&a);
        oa.valid_mask = VISION_CURVATURE_VALID | VISION_LATERAL_VALID |
                        VISION_HEADING_VALID | VISION_TRACK_CURVATURE_VALID |
                        VISION_FAR_CURVATURE_VALID;
        oa.curvature_inv_m = 0.0f;
        oa.track_curvature_inv_m = 0.0f;
        oa.far_curvature_inv_m = 10.0f;
        oa.lateral_m = oa.heading_rad = 0.0f;
        oa.sequence = 0U;
        for (i = 0; i < 60U; ++i)
        {
            ++oa.sequence;
            (void)Track_Step(&a, &oa, 0.006f, 0.006f, 0.005f, 0.0f, 1, 0, i * 5U);
        }
        assert(a.speed_cmd < v_straight - 0.03f);
        /* 远端 d≈0.69 m 进入直接制动窗口，v_lim=sqrt(4.5/10)。 */
        assert(a.speed_cmd > 0.66f && a.speed_cmd < 0.68f);
        assert(fabsf(a.omega_ref) < 0.05f);
    }
}

static void ring_entry_speed(unsigned rpm)
{
    TrackState r;
    TrackLapProfile lp;
    CarVisionObservation o = {0};
    const float ds = TRACK_RPM_TO_MPS(600.0f) * .005f;
    Track_StartWithRpm(&r, 600.0f);
    Track_LapDefaults(&lp);
    lp.lap1_rpm = 600U;
    lp.lap1_ring_rpm = rpm;
    Track_SetLapProfile(&r, &lp);
    o.confidence = 1.0f;
    o.valid_mask = VISION_CURVATURE_VALID | VISION_TRACK_CURVATURE_VALID;
    for (unsigned i = 0; i < 120; ++i) {
        float prev = r.speed_cmd;
        if (i == 75) {
            assert(prev > 2.0f);
            o.element = VISION_ELEMENT_RING;
            o.valid_mask |= VISION_DISTANCE_VALID;
            o.distance_m = .25f;
            o.curvature_inv_m = o.track_curvature_inv_m = 3.5f;
        }
        ++o.sequence;
        o.received_ms = i * 5U;
        Track_Step(&r, &o, ds, ds, .005f, 0, 1, 0, i * 5U);
        if (i >= 75) {
            assert(r.entry_braking && r.ring_active && !r.entry_confirmed);
            assert(r.speed_cmd <= prev && prev - r.speed_cmd <= TRACK_DECEL_DOWN_MPS2 * .005f + .0001f);
        }
    }
    assert(fabsf(r.speed_cmd - TRACK_RPM_TO_MPS(rpm)) < .01f);
}

static void precorner_600rpm(void)
{
    TrackState r;
    CarVisionObservation o = {0};
    float ds = TRACK_RPM_TO_MPS(600.0f) * 0.005f;
    unsigned i;
    Track_StartWithRpm(&r, 600.0f);
    assert(r.nav.ay_max_x100 == 450U);
    o.valid_mask = VISION_CURVATURE_VALID | VISION_TRACK_CURVATURE_VALID;
    o.confidence = 1.0f;
    for (i = 0; i < 100; ++i)
    {
        /* bit5 单独指示弯道，转向命令保持直行，避免切到环岛短预瞄。 */
        if (i == 75) {
            float d = (r.profile.lap1_lookahead_px + (r.v_meas_mps - 1.1f) * 85.0f) * TRACK_VISION_M_PER_PX;
            assert(d > 0.64f && d < 0.67f && r.speed_cmd > 2.0f);
            o.track_curvature_inv_m = 2.27f;
        }
        ++o.sequence;
        o.received_ms = i * 5U;
        (void)Track_Step(&r, &o, ds, ds, 0.005f, 0.0f, 1, 0, i * 5U);
    }
    assert(fabsf(r.speed_cmd - TRACK_RPM_TO_MPS(414.0f)) < .02f);
}

int main(void)
{
    ring_entry_speed(550U);
    ring_entry_speed(350U);
    precorner_600rpm();
    TrackState r;
    TrackDrive cmd;
    Car_Core car;
    CarVisionObservation o = {0};
    uint8_t tiles[4][9] = {{1,0,3,0,5,0,2,0,1},{4,0,0,0,2,3,5,0,4},
                           {5,6,0,0,1,2,6,0,0},{0,3,1,6,0,5,0,1,0}};
    const uint8_t solution[36] = {1,2,3,4,5,6,4,5,6,1,2,3,2,3,1,5,6,4,
                                  5,6,4,2,3,1,3,1,2,6,4,5,6,4,5,3,1,2};
    uint8_t answer[36];

    assert(Sudoku_Solve(tiles, answer) && !memcmp(answer, solution, 36));
    tiles[0][1] = 1;
    assert(!Sudoku_Solve(tiles, answer));
    memset(tiles, 0, sizeof(tiles));
    assert(!Sudoku_Solve(tiles, answer));

    step1_ring_zero_inner_cut_lqr();
    step2_mpc_direct_tracking_and_heading_lock();
    ring_entry_response_suite();
    ring_failsafe_and_stale_packet_suite();
    gyro_predictive_visual_loss_suite();

    lap_separated_ring_and_sudoku_speeds();
    estimated_curvature_hold();
    curve_direct_and_lost_decay();
    gyro_direct_pwm_loop();
    gyro_bench_step();
    heading_lock_delay_compensation();
    sharp_curve_adaptive_braking();
    mpc_curvature_only_corner_slowdown();
    lap2_switches_at_zebra_rear_edge_and_starts_5s_search();
    sudoku_ordered_reverse_and_double_edge_centering();
    sudoku_entry_backoff_speed_and_both_edge_align();
    curve_bands_thresholds_and_speeds();
    curve_thresholds_adjustable();
    error_slowdown_independent_of_curve_switch();
    edge_correction_curvature_not_braking();
    fallback_uses_measured_speed_while_braking();
    stanley_feedforward_and_speed_synergy();
    preview_feedforward_and_friction_ellipse();
    runtime_nav_params_override();
    hairpin_transition_no_counter_steer();
    lap2_no_odometer_slowdown();
    sudoku_zone_lap2_100rpm();
    lap1_and_lap2_independent_rpm();
    zebra_signal_deceleration_and_lap_count();
    precise_yellow_and_red_obstacles();
    gap_requires_full_distance_and_consecutive_road_frames();
    gap_out_accel_limit_scoped_to_gap_exit();
    ring_out_accel_limit_scoped_to_ring_exit();
    gap_skewed_entry_axis_and_guide();
    gap_keeps_measured_approach_heading();
    angled_gap_requires_two_consistent_edges();
    gap_single_edge_axis_straightens_diagonal_entry();
    ring_pid_and_rpm_active_during_running_to_out();
    pure_stanley_without_curvature();
    yellow_confirmation();
    fault_reason_period();
    no_spurious_fault_traps();

    /* 端到端串联：Track_Step -> Car_RaceDirect -> Car_Tick 解耦混控。
     * κ=0.8 属缓弯档，目标 1.00 m/s（约 294 rpm，低于 300 rpm 圈速），仍为正差速右转。 */
    Track_StartWithRpm(&r, 300.0f);
    o.valid_mask = VISION_CURVATURE_VALID;
    o.curvature_inv_m = 0.8f;
    o.confidence = 1.0f;
    cmd = Track_Step(&r, &o, 0, 0, 0.005f, 0.0f, 1, 1, 0);
    assert(cmd.target_rpm > 285.0f && cmd.turn_pwm > 500.0f);
    assert(cmd.rpm[1] > cmd.rpm[0] && cmd.rpm[0] > 0.0f);

    Car_Init(&car);
    assert(Car_StartRace(&car));
    Car_RaceDirect(&car, cmd.target_rpm, cmd.turn_pwm, cmd.rpm);
    Car_Tick(&car, 11, 11);
    assert(car.output[1] > car.output[0] && car.output[0] >= 0.0f);

    /* 端到端急弯：300 RPM 右急弯（κ=-12.0 /m），a_lat_limit=5 时限速 sqrt(5/12)=0.645 m/s（约190rpm）
     * + 强差速 + 内轮主动反刹。 */
    Track_StartWithRpm(&r, 300.0f);
    {
        TrackNavParams np;
        Track_NavDefaults(&np);
        np.ay_max_x100 = 500U; /* a_lat_limit=5.0 m/s² */
        np.curve_min_outer_rpm = 100U;
        Track_SetNavParams(&r, &np);
    }
    o.curvature_inv_m = -12.0f; ++o.sequence;
    for (unsigned si = 0U; si < 80U; ++si)
    {
        ++o.sequence;
        cmd = Track_Step(&r, &o, 0, 0, 0.005f, 0.0f, 1, 0, si * 5U);
    }
    assert(cmd.target_rpm < 220.0f && cmd.target_rpm > 170.0f && cmd.turn_pwm < -1500.0f);
    Car_Init(&car);
    assert(Car_StartRace(&car));
    Car_RaceDirect(&car, cmd.target_rpm, cmd.turn_pwm, cmd.rpm);
    Car_Tick(&car, 0, 0);
    assert(car.output[0] > 2000.0f && car.output[1] < 0.0f);
    Car_LocalStop(&car);
    assert(car.state == CAR_STOP && car.motion != CAR_MOTION_RACE && car.output[1] == 0.0f);

    /* 曲率尖峰：前进不命令内轮反转。 */
    o.curvature_inv_m = 15.0f;
    cmd = Track_Step(&r, &o, 0, 0, 0.005f, 0, 0, 1, 0);
    assert(cmd.rpm[0] >= 0.0f && cmd.rpm[1] > 0.0f);
    o.curvature_inv_m = -15.0f;
    cmd = Track_Step(&r, &o, 0, 0, 0.005f, 0, 0, 1, 0);
    assert(cmd.rpm[0] > 0.0f && cmd.rpm[1] >= 0.0f);

    /* 丢帧保持 + 不误停 + 恢复。 */
    cmd = Track_Step(&r, NULL, 0, 0, 0.005f, 0, 0, 1, 5);
    assert(r.phase == TRACK_SEGMENT_TRACK && r.degraded && cmd.target_rpm > 0.0f);
    for (unsigned i = 0; i < 400U; ++i)
    {
        cmd = Track_Step(&r, NULL, 0, 0, 0.005f, 0, 0, 1, 20U + i * 5U);
        assert(r.phase == TRACK_SEGMENT_TRACK && r.degraded);
    }
    o.valid_mask = 0; ++o.sequence;
    cmd = Track_Step(&r, &o, 0, 0, 0.005f, 0, 0, 1, 2500);
    assert(r.phase == TRACK_SEGMENT_TRACK && r.degraded && cmd.target_rpm > 0.0f);
    o.valid_mask = VISION_CURVATURE_VALID; o.curvature_inv_m = 0; o.confidence = 1; ++o.sequence;
    cmd = Track_Step(&r, &o, 0, 0, 0.005f, 0, 0, 1, 2505);
    assert(r.phase == TRACK_SEGMENT_TRACK && !r.degraded && cmd.target_rpm > 0.0f);

    /* 四态独立 PID 与转向限幅运行期隔离验证：一/二圈常态与一/二圈环岛互不干扰，切速环无扰不复位积分。 */
    {
        TrackState t1, t2;
        TrackRingParams r1, r2;
        TrackCurveParams cs[TRACK_SLOT_COUNT];
        TrackDrive d_l1_norm, d_l2_norm, d_l1_ring, d_l2_ring;
        CarVisionObservation obs = {0};
        unsigned s;

        Track_RingDefaults(&r1);
        Track_RingDefaults(&r2);
        r1.yaw_kp_x100 = 500U;   /* 一圈环岛柔和 Kp=5.0 */
        r2.yaw_kp_x100 = 2500U;  /* 二圈环岛强硬 Kp=25.0 */
        for (s = 0U; s < TRACK_SLOT_COUNT; ++s) Track_CurveDefaults(&cs[s]);
        cs[TRACK_SLOT_LAP1_NORMAL].omega_limit_milli = 6000U;
        cs[TRACK_SLOT_LAP2_NORMAL].omega_limit_milli = 12000U;

        Track_StartAtLap(&t1, 240.0f, 1U);
        Track_StartAtLap(&t2, 240.0f, 2U);
        Track_SetCurveSlots(&t1, cs);
        Track_SetCurveSlots(&t2, cs);
        t1.yaw_kp = 6.0f;  t2.yaw_kp = 6.0f;
        Track_SetYawLap2(&t1, 1U, 18.0f, TRACK_YAW_KI);
        Track_SetYawLap2(&t2, 1U, 18.0f, TRACK_YAW_KI);
        Track_SetRingParams(&t1, &r1); Track_SetRingParamsLap2(&t1, &r2);
        Track_SetRingParams(&t2, &r1); Track_SetRingParamsLap2(&t2, &r2);

        obs.valid_mask = VISION_CURVATURE_VALID;
        obs.curvature_inv_m = 2.0f;
        obs.confidence = 1.0f;
        obs.element = VISION_ELEMENT_NONE;
        obs.sequence = 1U;
        d_l1_norm = Track_Step(&t1, &obs, 0.004f, 0.004f, 0.005f, 0.0f, 1U, 0U, 10U);
        d_l2_norm = Track_Step(&t2, &obs, 0.004f, 0.004f, 0.005f, 0.0f, 1U, 0U, 10U);
        assert(Track_ActiveSlot(&t1) == TRACK_SLOT_LAP1_NORMAL);
        assert(Track_ActiveSlot(&t2) == TRACK_SLOT_LAP2_NORMAL);
        assert(d_l2_norm.turn_pwm > d_l1_norm.turn_pwm + 500.0f);

        obs.element = VISION_ELEMENT_RING;
        obs.sequence = 2U;
        d_l1_ring = Track_Step(&t1, &obs, 0.004f, 0.004f, 0.005f, 0.0f, 1U, 0U, 15U);
        d_l2_ring = Track_Step(&t2, &obs, 0.004f, 0.004f, 0.005f, 0.0f, 1U, 0U, 15U);
        assert(Track_ActiveSlot(&t1) == TRACK_SLOT_LAP1_RING);
        assert(Track_ActiveSlot(&t2) == TRACK_SLOT_LAP2_RING);
        assert(d_l2_ring.turn_pwm > d_l1_ring.turn_pwm + 1000.0f);

        /* Step 2 MPC 环岛内航向锁外环：1圈环岛与2圈环岛必须各自读取 ring.k_psi_x100 与 ring_lap2.k_psi_x100。 */
        {
            TrackState m1, m2;
            TrackRingParams rm1, rm2;
            CarVisionObservation mo = {0};
            Track_RingDefaults(&rm1);
            Track_RingDefaults(&rm2);
            rm1.yaw_kp_x100 = 600U; rm2.yaw_kp_x100 = 600U;
            rm1.k_psi_x100  = 200U; /* 1圈环岛航向 Kpsi = 2.0 */
            rm2.k_psi_x100  = 1800U;/* 2圈环岛航向 Kpsi = 18.0 */
            Track_StartAtLap(&m1, 220.0f, 1U);
            Track_StartAtLap(&m2, 220.0f, 2U);
            Track_SetRingParams(&m1, &rm1); Track_SetRingParamsLap2(&m1, &rm2);
            Track_SetRingParams(&m2, &rm1); Track_SetRingParamsLap2(&m2, &rm2);
            mo.valid_mask = VISION_CURVATURE_VALID; /* Step 2 MPC 纯曲率帧 */
            mo.curvature_inv_m = 2.5f;
            mo.confidence = 1.0f;
            mo.element = VISION_ELEMENT_RING;
            mo.sequence = 1U;
            (void)Track_Step(&m1, &mo, 0.01f, 0.01f, 0.005f, 0.0f, 1U, 0U, 10U);
            (void)Track_Step(&m2, &mo, 0.01f, 0.01f, 0.005f, 0.0f, 1U, 0U, 10U);
            /* 向前走一段但陀螺角速度滞后，产生正 heading_err，验证两圈环岛外环 ω_ref 明显分离。 */
            (void)Track_Step(&m1, &mo, 0.04f, 0.04f, 0.005f, 0.0f, 1U, 0U, 15U);
            (void)Track_Step(&m2, &mo, 0.04f, 0.04f, 0.005f, 0.0f, 1U, 0U, 15U);
            assert(m1.ring_active && m2.ring_active);
            assert(m1.heading_err > 0.02f && m2.heading_err > 0.02f);
            assert(m2.omega_ref > m1.omega_ref + 0.5f);
        }

        /* 无扰切速度环增益：保留 integral 不清零。 */
        Car_Init(&car);
        assert(Car_StartRace(&car));
        car.pid_avg.integral = 1234.0f;
        Car_ApplySpeedPidLive(&car, 22.5f, 1.45f, 0.12f);
        assert(fabsf(car.pid_avg.kp - 22.5f) < 0.001f &&
               fabsf(car.pid_speed[0].kp - 22.5f) < 0.001f &&
               fabsf(car.pid_speed[1].kp - 22.5f) < 0.001f &&
               fabsf(car.pid_avg.integral - 1234.0f) < 0.001f);
        Car_LocalStop(&car);
    }

    two_laps();
    puts("PASS race authority, zero-lag curvature, gyro direct PWM diff, constant cruise, two laps, gaps, bypass, red dwell, finish and Sudoku");
    return 0;
}
