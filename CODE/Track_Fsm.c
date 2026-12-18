/*
 * ============================================================================
 * 文件名称：Track_Fsm.c
 * ============================================================================
 * 模块功能：轻量化巡线状态机与陀螺角速度环（直出差速 PWM）。
 *
 *   单拍数据流（5 ms）：
 *     1. 航向融合（85% 陀螺 + 15% 轮速差）与里程累计；
 *     2. 视觉观测更新（纯跟踪曲率硬限幅直通，无三档低通滤波/斜率延迟）；
 *     3. 赛段状态机（TRACK / GAP / BYPASS / RED / FINISHED / FAULT）；
 *     4. 恒定巡航线速度（无弯道/环岛/十字主动减速，避免内轮停转内切）；
 *     5. 陀螺 Z 轴角速度环（运动学前馈 + P + 轻 I + 测量微分阻尼）
 *        直出差速 turn_pwm，与平均速度 PI 解耦混控。
 * ============================================================================
 */
#include "Track_Fsm.h"
#include "Board_Config.h"
#include <math.h>
#include <string.h>

static float limit(float x, float bound)
{
    return fmaxf(-bound, fminf(bound, x));
}

static uint16_t clamp_u16(uint16_t val, uint16_t lo, uint16_t hi)
{
    if (val < lo) return lo;
    if (val > hi) return hi;
    return val;
}

static void ensure_nav_init(TrackState *r)
{
    if (r->nav.ay_max_x100 == 0U)
    {
        Track_NavDefaults(&r->nav);
    }
    if (r->nav_lap2_valid && r->nav_lap2.ay_max_x100 == 0U)
    {
        Track_NavDefaults(&r->nav_lap2);
    }
}

static void ensure_ring_init(TrackState *r)
{
    if (r->ring.rpm == 0U)
    {
        Track_RingDefaults(&r->ring);
    }
    if (r->ring.rpm_lap2 == 0U)
    {
        r->ring.rpm_lap2 = TRACK_RING_LAP2_DEFAULT_RPM;
    }
    if (r->ring_lap2_valid && r->ring_lap2.rpm == 0U)
    {
        Track_RingDefaults(&r->ring_lap2);
    }
}

static void ensure_profile_init(TrackState *r)
{
    if (r->profile.lap1_lookahead_px == 0U || r->profile.sudoku_rpm == 0U)
    {
        Track_LapDefaults(&r->profile);
    }
}

uint8_t Track_ActiveSlot(const TrackState *r)
{
    if (!r) return TRACK_SLOT_LAP1_NORMAL;
    return (uint8_t)(((r->lap >= 2U) ? 2U : 0U) + (r->ring_active ? 1U : 0U));
}

uint8_t Track_ActiveYawEnable(const TrackState *r)
{
    if (!r) return 1U;
    return (r->lap >= 2U && r->yaw_lap2_valid) ? r->yaw_enable_lap2 : r->yaw_enable;
}

static const TrackNavParams *active_nav_params(const TrackState *r)
{
    return (r->lap >= 2U && r->nav_lap2_valid) ? &r->nav_lap2 : &r->nav;
}

static const TrackRingParams *active_ring_params(const TrackState *r)
{
    return (r->lap >= 2U && r->ring_lap2_valid) ? &r->ring_lap2 : &r->ring;
}

static const TrackCurveParams *active_curve_params(const TrackState *r)
{
    if (r->curve_slots_valid)
    {
        return &r->curve_slot[Track_ActiveSlot(r)];
    }
    return &r->curve;
}

static float active_yaw_kp(const TrackState *r)
{
    return (r->lap >= 2U && r->yaw_lap2_valid) ? r->yaw_kp_lap2 : r->yaw_kp;
}

static float active_yaw_ki(const TrackState *r)
{
    return (r->lap >= 2U && r->yaw_lap2_valid) ? r->yaw_ki_lap2 : r->yaw_ki;
}

static float active_lap_speed_mps(const TrackState *r)
{
    float active_rpm = (r->lap >= 2U && isfinite(r->target_rpm_lap2) && r->target_rpm_lap2 > 0.0f)
                     ? r->target_rpm_lap2 : r->target_rpm;
    return (isfinite(active_rpm) && active_rpm > 0.0f)
         ? TRACK_RPM_TO_MPS(Track_ClampRpm(active_rpm)) : 0.55f;
}

static float active_ring_speed_mps(const TrackState *r)
{
    uint16_t ring_rpm;
    if (r->lap >= 2U)
    {
        ring_rpm = (r->profile.lap2_ring_rpm > 0U) ? r->profile.lap2_ring_rpm
                 : (r->ring.rpm_lap2 > 0U ? r->ring.rpm_lap2 : r->ring.rpm);
    }
    else
    {
        ring_rpm = (r->ring.rpm > 0U) ? r->ring.rpm : r->profile.lap1_ring_rpm;
    }
    return (ring_rpm > 0U) ? TRACK_RPM_TO_MPS(Track_ClampRpm((float)ring_rpm)) : active_lap_speed_mps(r);
}

static float active_sudoku_speed_mps(const TrackState *r)
{
    uint16_t sud_rpm = (r->profile.sudoku_rpm > 0U) ? r->profile.sudoku_rpm : (uint16_t)TRACK_SUDOKU_SPEED_RPM;
    return TRACK_RPM_TO_MPS(Track_ClampRpm((float)sud_rpm));
}

/* 数独后退（初始后退 / 漏块倒车 / 无解重扫）统一采用菜单「数独轮速」作为限速。 */
static float active_sudoku_rev_speed_mps(const TrackState *r)
{
    return active_sudoku_speed_mps(r);
}

static float active_sudoku_entry_back_m(const TrackState *r)
{
    uint16_t cm = Track_ClampSudokuEntryBackCm(r->profile.sudoku_entry_back_cm);
    return (float)cm * 0.01f;
}

static uint8_t sudoku_next_pending(uint8_t tile_mask)
{
    uint8_t done = (uint8_t)(tile_mask & 0x0FU);
    uint8_t t;
    for (t = 0U; t < 4U; ++t)
    {
        if ((done & (uint8_t)(1U << t)) == 0U) return t;
    }
    return 4U;
}

static int sudoku_is_capturing(const TrackState *r)
{
    return (r->sudoku_stage == TRACK_SUDOKU_FWD ||
            r->sudoku_stage == TRACK_SUDOKU_DWELL ||
            r->sudoku_stage == TRACK_SUDOKU_REVERSE ||
            r->sudoku_stage == TRACK_SUDOKU_REWIND ||
            r->sudoku_stage == TRACK_SUDOKU_ENTRY_BACK);
}

static int sudoku_is_reversing(const TrackState *r)
{
    return (r->sudoku_stage == TRACK_SUDOKU_REVERSE ||
            r->sudoku_stage == TRACK_SUDOKU_REWIND ||
            r->sudoku_stage == TRACK_SUDOKU_ENTRY_BACK);
}

static void sudoku_start_reverse(TrackState *r, uint32_t now)
{
    /* 读完数独未满 4 块：按菜单数独限速倒车 + 双边线摆正，直至视觉看到斑马线再切回前进。 */
    if (r->sudoku_retries < 0xFFU) r->sudoku_retries++;
    r->sudoku_rev_start_odom = r->distance;
    r->sudoku_stage = TRACK_SUDOKU_REVERSE;
    r->sudoku_stage_ms = now;
    r->sudoku_target_seen = 0U;
    r->sudoku_zone_active = 1U;
}

static void sudoku_start_rewind(TrackState *r, uint32_t now)
{
    /* 4 块数独无解/冲突/多解：双端清空并按菜单数独限速倒车 + 双边线摆正，
     * 直至视觉看到斑马线，再从头向前扫描，不设次数上限直至唯一解算成功。 */
    if (r->sudoku_retries < 0xFFU) r->sudoku_retries++;
    r->sudoku_clear_req = 1U;
    r->sudoku_tile_mask = 0U;
    r->sudoku_prev_tile_mask = 0U;
    r->sudoku_solve_state = (uint8_t)TRACK_SUDOKU_SOLVE_PENDING;
    r->sudoku_target_tile = 0U;
    r->sudoku_dwell_end_ms = 0U;
    r->sudoku_target_seen = 0U;
    r->sudoku_zone_active = 1U;
    if (!r->sudoku_road_yaw_valid)
    {
        r->sudoku_road_yaw = r->yaw;
        r->sudoku_road_yaw_valid = 1U;
    }
    r->sudoku_rev_start_odom = r->distance;
    r->sudoku_stage = TRACK_SUDOKU_REWIND;
    r->sudoku_stage_ms = now;
}

void Track_SetSudokuTiles(TrackState *r, uint8_t tile_mask)
{
    if (!r) return;
    r->sudoku_tile_mask = (uint8_t)(tile_mask & 0x0FU);
}

void Track_SetSudokuSolveState(TrackState *r, uint8_t solve_state)
{
    if (!r) return;
    if (solve_state > (uint8_t)TRACK_SUDOKU_SOLVE_FAILED) return;
    r->sudoku_solve_state = solve_state;
}

static float active_yellow_speed_mps(const TrackState *r)
{
    uint16_t y_rpm = (r->profile.yellow_rpm >= TRACK_MIN_RPM)
                   ? r->profile.yellow_rpm : (uint16_t)TRACK_YELLOW_DEFAULT_RPM;
    return TRACK_RPM_TO_MPS(Track_ClampRpm((float)y_rpm));
}

/* 菜单可调的黄障右绕横向偏移（米）；旧/无效值回退默认 23 cm。 */
static float active_yellow_offset_m(const TrackState *r)
{
    return (float)Track_ClampYellowOffsetCm(r->profile.yellow_offset_cm) * 0.01f;
}

static float active_gap_speed_mps(const TrackState *r)
{
    if (r->profile.gap_rpm >= TRACK_MIN_RPM)
    {
        return TRACK_RPM_TO_MPS(Track_ClampRpm((float)r->profile.gap_rpm));
    }
    return active_lap_speed_mps(r);
}

/* 出断后短保持段内的加速上限（m/s²）：仅 gap_out_hold_active 时生效，其余赛段保持原值。 */
static float active_accel_up_mps2(const TrackState *r)
{
    float a = TRACK_ACCEL_UP_MPS2;
    if (r && r->gap_out_hold_active)
    {
        float lim = (float)Track_ClampGapOutAccelX100(r->profile.gap_out_accel_x100) * 0.01f;
        if (lim < a) a = lim;
    }
    if (r && r->ring_out_hold_active)
    {
        float lim = (float)Track_ClampRingOutAccelX100(r->profile.ring_out_accel_x100) * 0.01f;
        if (lim < a) a = lim;
    }
    return a;
}

static float curve_limit_inv_m(const TrackState *r)
{
    const uint16_t milli = active_curve_params(r)->curve_limit_milli;
    return (milli >= TRACK_CURVE_LIMIT_MIN_MILLI && milli <= TRACK_CURVE_LIMIT_MAX_MILLI)
         ? (float)milli * 0.001f : TRACK_CURVE_LIMIT_INV_M;
}

static float omega_limit_rad_s(const TrackState *r)
{
    const uint16_t milli = active_curve_params(r)->omega_limit_milli;
    return (milli >= TRACK_OMEGA_LIMIT_MIN_MILLI && milli <= TRACK_OMEGA_LIMIT_MAX_MILLI)
         ? (float)milli * 0.001f : TRACK_YAW_COMMAND_LIMIT;
}

/* 速度规划用近端预瞄道路曲率（带符号，1/m）：
 *   优先使用视觉 bit5 的赛道几何曲率（在近端预瞄点处沿控制中线拟合，不含
 *   转向纠偏分量）；视觉 bit2 的曲率是转向指令（MPC/PurePursuit 输出），车
 *   偏离中线/贴边时即使直道也会因 2·e_y/L² 纠偏项很大，绝不能拿它判断
 *   “是不是弯道”去降速。旧版视觉不发 bit5 时退回原转向曲率，保持兼容。 */
static float speed_road_curvature(const TrackState *r)
{
    if (r->track_curve_valid && isfinite(r->curve_track))
        return limit(r->curve_track, curve_limit_inv_m(r));
    if (r->have_curve && isfinite(r->last_curve))
        return limit(r->last_curve, curve_limit_inv_m(r));
    return 0.0f;
}

/* 数独区刹车减速度下限；未在数独区时返回 0，交给各分支原有 decel。 */
static float sudoku_decel_floor(const TrackState *r)
{
#if TRACK_SUDOKU_ZONE_ENABLE
    return r->sudoku_zone_active ? TRACK_SUDOKU_DECEL_MPS2 : 0.0f;
#else
    (void)r;
    return 0.0f;
#endif
}

static void reset_gyro_loop(TrackState *r)
{
    r->yaw_integral = 0.0f;
    r->gyro_deriv = 0.0f;
    r->gyro_d_init = 0U;
    r->turn_pwm = 0.0f;
    r->omega_ref = 0.0f;
    r->omega_cmd = 0.0f;
    r->speed_cmd = 0.0f;
    r->heading_err = 0.0f;
    r->anchor_valid = 0U;
}

static void history_push(TrackState *r)
{
    unsigned idx = r->hist_idx;

    r->yaw_hist[idx] = r->yaw;
    r->dist_hist[idx] = r->distance;
    r->cmd_yaw_hist[idx] = r->cmd_yaw;
    r->road_yaw_hist[idx] = r->road_yaw;
    idx++;
    if (idx >= TRACK_YAW_HIST_LEN) idx = 0U;
    r->hist_idx = (uint8_t)idx;
    if (r->hist_fill < TRACK_YAW_HIST_LEN) r->hist_fill++;

    /* 曲率-里程历史：与普通历史同步 5 ms 推入上一拍已生效的曲率。 */
    {
        unsigned ci = r->curve_hist_idx;
        /* 记录速度规划用的近端预瞄曲率：bit5 是几何曲率（不含横向纠偏），
         * 缺失时回退转向曲率；下游 curve_at_distance 用里程回查找“当前位置曲率”。 */
        r->curve_hist[ci] = (r->track_curve_valid && isfinite(r->curve_track))
            ? limit(r->curve_track, curve_limit_inv_m(r))
            : (r->have_curve ? r->curve_cmd : 0.0f);
        r->curve_dist_hist[ci] = r->distance;
        ci++;
        if (ci >= TRACK_CURVE_HIST_LEN) ci = 0U;
        r->curve_hist_idx = (uint8_t)ci;
        if (r->curve_hist_fill < TRACK_CURVE_HIST_LEN) r->curve_hist_fill++;
    }
}

/* 取“车当前位置”的道路曲率：视觉近端曲率是在 d_near 前的前瞻点测到的，
 * 车走过 d_near 后该点才到达车轴。按里程回查，避免连续弯里只用前瞻曲率
 * 的制动包络忽略当前所在档位限速。 */
static float curve_at_distance(const TrackState *r, float target_dist)
{
    unsigned n;
    if (r->curve_hist_fill == 0U) return 0.0f;
    for (n = 0U; n < r->curve_hist_fill; ++n)
    {
        const unsigned i = (unsigned)(r->curve_hist_idx + TRACK_CURVE_HIST_LEN - 1U - n) % TRACK_CURVE_HIST_LEN;
        if (r->curve_dist_hist[i] <= target_dist) return r->curve_hist[i];
    }
    return r->curve_hist[(unsigned)(r->curve_hist_idx + TRACK_CURVE_HIST_LEN - r->curve_hist_fill) % TRACK_CURVE_HIST_LEN];
}

static float median3f(float a, float b, float c)
{
    if (a > b) { float t = a; a = b; b = t; }
    if (b > c) { float t = b; b = c; c = t; }
    if (a > b) { float t = a; a = b; b = t; }
    return b;
}

/* 回查丢线前 10..28 cm 的历史道路曲率，免疫丢线瞬间最后 2~3 帧边线塌缩毛刺。 */
static float clean_preloss_curve(const TrackState *r)
{
    float d0, k1, k2, k3, k_pos = 0.0f, k_neg = 0.0f;
    unsigned pos_cnt = 0U, neg_cnt = 0U;
    if (r->distance < 0.28f || r->curve_hist_fill < 10U)
    {
        return r->pred_k_init ? r->pred_k_meas : r->last_measured_curve;
    }
    d0 = r->distance;
    k1 = limit(curve_at_distance(r, d0 - 0.10f), TRACK_PRED_KAPPA_MAX_INV_M);
    k2 = limit(curve_at_distance(r, d0 - 0.18f), TRACK_PRED_KAPPA_MAX_INV_M);
    k3 = limit(curve_at_distance(r, d0 - 0.28f), TRACK_PRED_KAPPA_MAX_INV_M);
    if (k1 >= 0.55f)  { pos_cnt++; if (k1 > k_pos) k_pos = k1; }
    if (k2 >= 0.55f)  { pos_cnt++; if (k2 > k_pos) k_pos = k2; }
    if (k3 >= 0.55f)  { pos_cnt++; if (k3 > k_pos) k_pos = k3; }
    if (k1 <= -0.55f) { neg_cnt++; if (k1 < k_neg) k_neg = k1; }
    if (k2 <= -0.55f) { neg_cnt++; if (k2 < k_neg) k_neg = k2; }
    if (k3 <= -0.55f) { neg_cnt++; if (k3 < k_neg) k_neg = k3; }
    if (pos_cnt >= 2U) return k_pos;
    if (neg_cnt >= 2U) return k_neg;
    return median3f(k1, k2, k3);
}

static void anchor_from_history(TrackState *r, uint16_t age_ms)
{
    uint32_t delay_ms;
    unsigned delay_ticks;
    unsigned past_idx;

    ensure_nav_init(r);
    delay_ms = (uint32_t)age_ms + (uint32_t)active_nav_params(r)->vision_lag_ms;
    delay_ticks = (unsigned)((delay_ms + 2U) / 5U);

    if (r->hist_fill == 0U)
    {
        r->anchor_yaw = r->yaw;
        r->anchor_dist = r->distance;
        r->anchor_cmd_yaw = r->cmd_yaw;
        r->anchor_road_yaw = r->road_yaw;
        r->anchor_rx_dist = r->distance;
        r->anchor_rx_cmd_yaw = r->cmd_yaw;
        r->anchor_valid = 1U;
        return;
    }
    if (delay_ticks >= (unsigned)r->hist_fill)
    {
        delay_ticks = (unsigned)r->hist_fill - 1U;
    }
    past_idx = ((unsigned)r->hist_idx + TRACK_YAW_HIST_LEN - 1U - delay_ticks) % TRACK_YAW_HIST_LEN;
    r->anchor_yaw = r->yaw_hist[past_idx];
    r->anchor_dist = r->dist_hist[past_idx];
    r->anchor_cmd_yaw = r->cmd_yaw_hist[past_idx];
    r->anchor_road_yaw = r->road_yaw_hist[past_idx];
    r->anchor_rx_dist = r->distance;
    r->anchor_rx_cmd_yaw = r->cmd_yaw;
    r->anchor_valid = 1U;
}

void Track_Start(TrackState *r)
{
    unsigned s;
    memset(r, 0, sizeof(*r));
    r->lap = (TRACK_START_LAP >= 2U) ? 2U : 1U;
    r->lap2_start_m = 0.0f;
    r->target_rpm = TRACK_MPS_TO_RPM(0.55f);
    r->last_gap = r->last_action = -100.0f;
    r->zebra_last_dist = -100.0f;
    Track_CurveDefaults(&r->curve);
    for (s = 0U; s < TRACK_SLOT_COUNT; ++s)
    {
        Track_CurveDefaults(&r->curve_slot[s]);
    }
    Track_NavDefaults(&r->nav);
    Track_NavDefaults(&r->nav_lap2);
    Track_RingDefaults(&r->ring);
    Track_RingDefaults(&r->ring_lap2);
    Track_LapDefaults(&r->profile);
    r->yaw_kp = TRACK_YAW_KP;
    r->yaw_ki = TRACK_YAW_KI;
    r->yaw_enable = 1U;
    r->yaw_kp_lap2 = TRACK_YAW_KP;
    r->yaw_ki_lap2 = TRACK_YAW_KI;
    r->yaw_enable_lap2 = 1U;
}

static void copy_nav_clamped(TrackNavParams *dst, const TrackNavParams *p)
{
    if (p->ay_max_x100 == 0U)
    {
        Track_NavDefaults(dst);
        return;
    }
    dst->stanley_enable  = p->stanley_enable ? 1U : 0U;
    dst->vision_lag_ms   = (uint8_t)clamp_u16(p->vision_lag_ms, 0U, 80U);
    dst->gyro_kd_x100    = (p->gyro_kd_x100 > TRACK_GYRO_KD_MAX_X100) ? TRACK_GYRO_KD_MAX_X100 : p->gyro_kd_x100;
    dst->k_psi_x100      = p->k_psi_x100;
    dst->k_y_x100        = clamp_u16(p->k_y_x100, 0U, 1500U);
    dst->ff_gain_x100    = clamp_u16(p->ff_gain_x100, 0U, 200U);
    dst->vis_alpha_x100  = clamp_u16(p->vis_alpha_x100, 5U, 100U);
    dst->v0_x100         = clamp_u16(p->v0_x100, 5U, 100U);
    dst->ay_max_x100     = clamp_u16(p->ay_max_x100 ? p->ay_max_x100
        : (uint16_t)(TRACK_LAT_ACCEL_DEFAULT_MPS2 * 100.0f + 0.5f), 250U, 2500U);
    dst->ay_max_x100 = (uint16_t)(((dst->ay_max_x100 + 25U) / 50U) * 50U);
    dst->heading_kp_x100 = p->heading_kp_x100;
    dst->gentle_speed_x100 = clamp_u16(p->gentle_speed_x100 ? p->gentle_speed_x100
        : (uint16_t)(TRACK_GENTLE_SPEED_DEFAULT_MPS * 100.0f + 0.5f), 20U, 300U);
    dst->sharp_speed_x100 = clamp_u16(p->sharp_speed_x100 ? p->sharp_speed_x100
        : (uint16_t)(TRACK_SHARP_SPEED_DEFAULT_MPS * 100.0f + 0.5f), 20U, 300U);
    {
        /* 阈值按 0.05/m 量化，非法/旧数据回退默认；保证 缓弯阈值 < 急弯阈值。 */
        uint16_t gt = p->gentle_thresh_x100 ? p->gentle_thresh_x100 : TRACK_BAND_GENTLE_DEFAULT_X100;
        uint16_t st = p->sharp_thresh_x100 ? p->sharp_thresh_x100 : TRACK_BAND_SHARP_DEFAULT_X100;
        gt = clamp_u16(gt, TRACK_BAND_THRESH_MIN_X100, TRACK_BAND_THRESH_MAX_X100);
        st = clamp_u16(st, TRACK_BAND_THRESH_MIN_X100, TRACK_BAND_THRESH_MAX_X100);
        gt = (uint16_t)(TRACK_BAND_THRESH_MIN_X100 +
             ((uint32_t)(gt - TRACK_BAND_THRESH_MIN_X100) + TRACK_BAND_THRESH_STEP_X100 / 2U) /
             TRACK_BAND_THRESH_STEP_X100 * TRACK_BAND_THRESH_STEP_X100);
        st = (uint16_t)(TRACK_BAND_THRESH_MIN_X100 +
             ((uint32_t)(st - TRACK_BAND_THRESH_MIN_X100) + TRACK_BAND_THRESH_STEP_X100 / 2U) /
             TRACK_BAND_THRESH_STEP_X100 * TRACK_BAND_THRESH_STEP_X100);
        if (gt > TRACK_BAND_THRESH_MAX_X100) gt = TRACK_BAND_THRESH_MAX_X100;
        if (st > TRACK_BAND_THRESH_MAX_X100) st = TRACK_BAND_THRESH_MAX_X100;
        if (st <= gt)
        {
            if (gt >= TRACK_BAND_THRESH_MAX_X100)
            {
                gt = TRACK_BAND_THRESH_MAX_X100 - TRACK_BAND_THRESH_STEP_X100;
                st = TRACK_BAND_THRESH_MAX_X100;
            }
            else
            {
                st = (uint16_t)(gt + TRACK_BAND_THRESH_STEP_X100);
            }
        }
        dst->gentle_thresh_x100 = gt;
        dst->sharp_thresh_x100 = st;
    }
    dst->curve_slow_enable = p->curve_slow_enable ? 1U : 0U;
    if (p->err_slow_pct == 0U) dst->err_slow_pct = 0U;
    else if (p->err_slow_pct <= 45U) dst->err_slow_pct = 30U;
    else if (p->err_slow_pct <= 80U) dst->err_slow_pct = 60U;
    else dst->err_slow_pct = 100U;
    dst->curve_min_outer_rpm  = clamp_u16(p->curve_min_outer_rpm ? p->curve_min_outer_rpm : TRACK_CORNER_MIN_OUTER_RPM, 100U, 800U);
    dst->curve_max_outer_rpm  = clamp_u16(p->curve_max_outer_rpm ? p->curve_max_outer_rpm : TRACK_CORNER_MAX_OUTER_RPM, 100U, 900U);
    if (dst->curve_min_outer_rpm > dst->curve_max_outer_rpm)
    {
        dst->curve_max_outer_rpm = dst->curve_min_outer_rpm;
    }
    dst->pure_stanley_enable = p->pure_stanley_enable ? 1U : 0U;
    dst->reserved[0] = 0U;
    dst->reserved[1] = 0U;
    dst->reserved[2] = 0U;
    dst->reserved[3] = 0U;
    dst->reserved[4] = 0U;
}

void Track_SetNavParams(TrackState *r, const TrackNavParams *p)
{
    if (!r || !p) return;
    copy_nav_clamped(&r->nav, p);
}

void Track_SetNavParamsLap2(TrackState *r, const TrackNavParams *p)
{
    if (!r || !p) return;
    copy_nav_clamped(&r->nav_lap2, p);
    r->nav_lap2_valid = 1U;
}

void Track_SetYawLap2(TrackState *r, uint8_t enable, float kp, float ki)
{
    if (!r || !isfinite(kp) || kp < 0.0f || !isfinite(ki) || ki < 0.0f || ki > 500.0f)
    {
        return;
    }
    r->yaw_enable_lap2 = enable ? 1U : 0U;
    r->yaw_kp_lap2 = kp;
    r->yaw_ki_lap2 = ki;
    r->yaw_lap2_valid = 1U;
}

static void copy_ring_clamped(TrackRingParams *dst, const TrackRingParams *p)
{
    uint16_t rpm_hi;
    if (p->rpm == 0U)
    {
        Track_RingDefaults(dst);
        return;
    }
    rpm_hi = (uint16_t)fminf((float)TRACK_MAX_RPM, BOARD_RPM_LIMIT);
    dst->rpm          = clamp_u16(p->rpm, (uint16_t)TRACK_MIN_RPM, rpm_hi);
    dst->yaw_kp_x100  = p->yaw_kp_x100;
    dst->yaw_ki_x100  = clamp_u16(p->yaw_ki_x100, 0U, 50000U);
    dst->gyro_kd_x100 = (p->gyro_kd_x100 > TRACK_GYRO_KD_MAX_X100) ? TRACK_GYRO_KD_MAX_X100 : p->gyro_kd_x100;
    dst->k_psi_x100   = p->k_psi_x100;
    dst->k_y_x100     = clamp_u16(p->k_y_x100, 0U, 1500U);
    dst->rpm_lap2     = (p->rpm_lap2 > 0U)
                      ? clamp_u16(p->rpm_lap2, (uint16_t)TRACK_MIN_RPM, rpm_hi)
                      : (uint16_t)TRACK_RING_LAP2_DEFAULT_RPM;
}

void Track_SetRingParams(TrackState *r, const TrackRingParams *p)
{
    if (!r || !p) return;
    copy_ring_clamped(&r->ring, p);
    ensure_profile_init(r);
    r->profile.lap1_ring_rpm = r->ring.rpm;
    r->profile.lap2_ring_rpm = r->ring.rpm_lap2;
}

void Track_SetRingParamsLap2(TrackState *r, const TrackRingParams *p)
{
    if (!r || !p) return;
    copy_ring_clamped(&r->ring_lap2, p);
    r->ring_lap2_valid = 1U;
}

void Track_SetSudokuPid(TrackState *r, uint32_t yaw_kp_x100, uint16_t yaw_ki_x100, uint32_t gyro_kd_x100)
{
    if (!r) return;
    if (yaw_ki_x100 > 50000U) yaw_ki_x100 = 50000U;
    if (gyro_kd_x100 > TRACK_GYRO_KD_MAX_X100) gyro_kd_x100 = TRACK_GYRO_KD_MAX_X100;
    r->sudoku_yaw_kp_x100 = yaw_kp_x100;
    r->sudoku_yaw_ki_x100 = yaw_ki_x100;
    r->sudoku_gyro_kd_x100 = gyro_kd_x100;
    r->sudoku_pid_valid = 1U;
}

uint16_t Track_ClampLookaheadPx(uint16_t px, uint16_t max_px)
{
    uint16_t hi = (max_px >= TRACK_LOOKAHEAD_MIN_PX && max_px <= TRACK_LOOKAHEAD_MAX_PX)
                ? max_px : (uint16_t)TRACK_LOOKAHEAD_MAX_PX;
    if (px < TRACK_LOOKAHEAD_MIN_PX) return (uint16_t)TRACK_LOOKAHEAD_MIN_PX;
    if (px > hi) return hi;
    return px;
}

void Track_SetLapProfile(TrackState *r, const TrackLapProfile *p)
{
    uint16_t rpm_hi;
    if (!r || !p) return;
    if (p->lap1_rpm == 0U || p->lap1_lookahead_px == 0U)
    {
        Track_LapDefaults(&r->profile);
        return;
    }
    rpm_hi = (uint16_t)fminf((float)TRACK_MAX_RPM, BOARD_RPM_LIMIT);
    r->profile.lap1_rpm               = clamp_u16(p->lap1_rpm, (uint16_t)TRACK_MIN_RPM, rpm_hi);
    r->profile.lap1_lookahead_px      = Track_ClampLookaheadPx(p->lap1_lookahead_px, TRACK_LOOKAHEAD_MAX_PX);
    r->profile.lap1_ring_rpm          = clamp_u16(p->lap1_ring_rpm, (uint16_t)TRACK_MIN_RPM, rpm_hi);
    r->profile.lap1_ring_lookahead_px = Track_ClampLookaheadPx(p->lap1_ring_lookahead_px, TRACK_RING_LOOKAHEAD_MAX_PX);
    r->profile.lap2_rpm               = clamp_u16(p->lap2_rpm, (uint16_t)TRACK_MIN_RPM, rpm_hi);
    r->profile.lap2_lookahead_px      = Track_ClampLookaheadPx(p->lap2_lookahead_px, TRACK_LOOKAHEAD_MAX_PX);
    r->profile.lap2_ring_rpm          = clamp_u16(p->lap2_ring_rpm, (uint16_t)TRACK_MIN_RPM, rpm_hi);
    r->profile.lap2_ring_lookahead_px = Track_ClampLookaheadPx(p->lap2_ring_lookahead_px, TRACK_RING_LOOKAHEAD_MAX_PX);
    r->profile.sudoku_rpm             = clamp_u16(p->sudoku_rpm, (uint16_t)TRACK_MIN_RPM, rpm_hi);
    r->profile.sudoku_lookahead_px    = Track_ClampLookaheadPx(p->sudoku_lookahead_px, TRACK_LOOKAHEAD_MAX_PX);
    r->profile.sudoku_entry_back_cm   = Track_ClampSudokuEntryBackCm(p->sudoku_entry_back_cm);
    r->profile.yellow_rpm             = clamp_u16(
        (p->yellow_rpm >= TRACK_MIN_RPM ? p->yellow_rpm : (uint16_t)TRACK_YELLOW_DEFAULT_RPM),
        (uint16_t)TRACK_MIN_RPM, rpm_hi);
    r->profile.yellow_offset_cm       = Track_ClampYellowOffsetCm(p->yellow_offset_cm);
    r->profile.gap_out_accel_x100     = Track_ClampGapOutAccelX100(p->gap_out_accel_x100);
    r->profile.ring_out_accel_x100    = Track_ClampRingOutAccelX100(p->ring_out_accel_x100);
    r->profile.gap_rpm                = (p->gap_rpm >= TRACK_MIN_RPM)
                                      ? clamp_u16(p->gap_rpm, (uint16_t)TRACK_MIN_RPM, rpm_hi)
                                      : 0U;
    {
        uint16_t d_out = clamp_u16(p->diff_out_pct, 0U, (uint16_t)TRACK_DIFF_MAX_PCT);
        uint16_t d_in  = clamp_u16(p->diff_in_pct,  0U, (uint16_t)TRACK_DIFF_MAX_PCT);
        if (d_out == 0U && d_in == 0U)
        {
            d_out = TRACK_DIFF_DEFAULT_PCT;
            d_in  = TRACK_DIFF_DEFAULT_PCT;
        }
        r->profile.diff_out_pct = d_out;
        r->profile.diff_in_pct  = d_in;
    }
    r->target_rpm = (float)r->profile.lap1_rpm;
    r->target_rpm_lap2 = (float)r->profile.lap2_rpm;
    ensure_ring_init(r);
    r->ring.rpm = r->profile.lap1_ring_rpm;
    r->ring.rpm_lap2 = r->profile.lap2_ring_rpm;
    r->ring_lap2.rpm = r->profile.lap2_ring_rpm;
    r->ring_lap2.rpm_lap2 = r->profile.lap2_ring_rpm;
}

void Track_SetCurveParams(TrackState *r, const TrackCurveParams *p)
{
    if (!r || !p) return;
    if (p->curve_limit_milli < TRACK_CURVE_LIMIT_MIN_MILLI ||
        p->curve_limit_milli > TRACK_CURVE_LIMIT_MAX_MILLI ||
        p->omega_limit_milli < TRACK_OMEGA_LIMIT_MIN_MILLI ||
        p->omega_limit_milli > TRACK_OMEGA_LIMIT_MAX_MILLI)
    {
        Track_CurveDefaults(&r->curve);
        return;
    }
    Track_CurveDefaults(&r->curve);
    r->curve.curve_limit_milli = p->curve_limit_milli;
    r->curve.omega_limit_milli = p->omega_limit_milli;
    r->curve_slot[TRACK_SLOT_LAP1_NORMAL] = r->curve;
}

void Track_SetCurveSlots(TrackState *r, const TrackCurveParams slots[TRACK_SLOT_COUNT])
{
    unsigned s;
    if (!r || !slots) return;
    for (s = 0U; s < TRACK_SLOT_COUNT; ++s)
    {
        Track_CurveDefaults(&r->curve_slot[s]);
        if (slots[s].curve_limit_milli >= TRACK_CURVE_LIMIT_MIN_MILLI &&
            slots[s].curve_limit_milli <= TRACK_CURVE_LIMIT_MAX_MILLI &&
            slots[s].omega_limit_milli >= TRACK_OMEGA_LIMIT_MIN_MILLI &&
            slots[s].omega_limit_milli <= TRACK_OMEGA_LIMIT_MAX_MILLI)
        {
            r->curve_slot[s].curve_limit_milli = slots[s].curve_limit_milli;
            r->curve_slot[s].omega_limit_milli = slots[s].omega_limit_milli;
        }
    }
    r->curve = r->curve_slot[TRACK_SLOT_LAP1_NORMAL];
    r->curve_slots_valid = 1U;
}

float Track_ClampRpm(float target_rpm)
{
    float hi = fminf((float)TRACK_MAX_RPM, BOARD_RPM_LIMIT);

    if (!isfinite(target_rpm)) return (float)TRACK_DEFAULT_RPM;
    if (target_rpm < (float)TRACK_MIN_RPM) return (float)TRACK_MIN_RPM;
    if (target_rpm > hi) return hi;
    return target_rpm;
}

void Track_StartWithRpm(TrackState *r, float target_rpm)
{
    Track_Start(r);
    r->target_rpm = Track_ClampRpm(target_rpm);
    r->target_rpm_lap2 = r->target_rpm;
}

void Track_SetLapRpms(TrackState *r, float lap1_rpm, float lap2_rpm)
{
    if (!r) return;
    r->target_rpm = Track_ClampRpm(lap1_rpm);
    r->target_rpm_lap2 = Track_ClampRpm(lap2_rpm);
}

void Track_StartAtLap(TrackState *r, float target_rpm, uint8_t start_lap)
{
    Track_StartWithRpm(r, target_rpm);
    r->lap = (start_lap >= 2U) ? 2U : 1U;
    r->zebra_cross_count = (r->lap >= 2U) ? (uint8_t)TRACK_ZEBRA_LAP2_COUNT : 0U;
    r->lap2_start_m = 0.0f;
}

static void enter(TrackState *r, TrackPhase phase, uint32_t now)
{
    r->phase = phase;
    r->entry = r->distance;
    r->entry_yaw = r->yaw;
    r->offset = 0.0f;
    r->entered_ms = now;
    r->last_road_ms = now;
    r->last_curve_ms = now;
    r->clear_frames = 0U;
    r->gap_frames = 0U;
    r->bypass_stage = TRACK_BYPASS_NONE;
    r->obs_approach = TRACK_APPROACH_NONE;
    r->anchor_valid = 0U;
    r->heading_err = 0.0f;
    r->est_pose_valid = 0U;
    r->speed_ramp_init = 0U;
    r->gap_out_hold_active = 0U;
    r->ring_out_hold_active = 0U;
    r->gap_guide_valid = 0U;
}

/* GAP 正常/超时退出时启动“出断加速限制”保持段，并保留当前断路 command speed 作为斜坡初值。
 * 不再清 speed_ramp_init，避免 GAP→TRACK 首拍直接把 speed_cmd 跳到目标车速。 */
static void begin_gap_out_hold(TrackState *r, uint32_t now)
{
    r->gap_out_hold_active = 1U;
    r->gap_out_hold_until_odom = r->distance + TRACK_GAP_OUT_HOLD_M;
    r->gap_out_hold_entry_ms = now;
    if (!isfinite(r->speed_cmd) || r->speed_cmd < 0.0f)
    {
        r->speed_cmd = fmaxf(0.0f, r->v_meas_mps);
    }
    r->speed_ramp_init = 1U;
}

/* 环岛出环（ring_active 从 1 -> 0）后启动“出环加速限制”保持段，保留当前环岛出口速度作为斜坡初值。 */
static void begin_ring_out_hold(TrackState *r, uint32_t now)
{
    r->ring_out_hold_active = 1U;
    r->ring_out_hold_until_odom = r->distance + TRACK_RING_OUT_HOLD_M;
    r->ring_out_hold_entry_ms = now;
    if (!isfinite(r->speed_cmd) || r->speed_cmd < 0.0f)
    {
        r->speed_cmd = fmaxf(0.0f, r->v_meas_mps);
    }
    r->speed_ramp_init = 1U;
}

/*
 * 陀螺 Z 轴角速度环（直出差速 PWM，左减右加）：
 *   1) 运动学前馈 FF·ω_ref：零延迟响应，陀螺离线或旁路时仍能准确转向；
 *   2) 比例项 (Kp·100)·(ω_ref - gyro)：快速跟踪角速度并抵抗万向轮侧滑扰动；
 *   3) 轻积分项 ∫(Ki·100)·e·dt：消除左右电机/轮径不对称；转向反向时立即清零，
 *      防止 S 弯和进出环岛出现积分拖尾；输出饱和时条件抗饱和冻结；
 *   4) 测量微分阻尼 -Kd_pwm·d(gyro)/dt（15 ms 低通）：无设定点冲击，强力抑制
 *      高 RPM 画龙和万向轮翻转甩尾。
 */
static float gyro_turn_pwm(TrackState *r, float ref_raw, float gyro,
                           uint8_t gyro_ok, float v, float dt)
{
    float cap = omega_limit_rad_s(r);
    float ref = limit(ref_raw, cap);
    float pwm_ff = TRACK_GYRO_FF_PWM * ref;
    float e, raw_d, d_alpha, kp_pwm, ki_pwm, kd_val, p_term, d_term, integ, raw_pwm, out_pwm;

    if (!(dt > 0.0f)) dt = 0.005f;
    r->omega_ref = ref;
    r->omega_gyro = (gyro_ok && isfinite(gyro)) ? gyro : 0.0f;

    /* 原地找线扫摆（ring_failsafe==2 && stage==2/3）或视觉恢复起步大转向（|ref|>=0.45 rad/s）时
     * 允许在低速/零速下启用 200 Hz 陀螺闭环，彻底消除恢复见线后只“微摆个头”的死区；
     * 数独倒车时 v < 0，用 fabsf(v) 保证倒车全程保持陀螺角速度闭环稳向。 */
    if (!Track_ActiveYawEnable(r) || !gyro_ok || !isfinite(gyro) ||
        (fabsf(v) < TRACK_YAW_MIN_SPEED_MPS &&
         fabsf(ref) < 0.45f &&
         !(r->ring_failsafe == 2U &&
           (r->ring_fs_recover_stage == 2U || r->ring_fs_recover_stage == 3U)) &&
         !(r->vis_fs_state == 2U &&
           (r->vis_fs_recover_stage == 2U || r->vis_fs_recover_stage == 3U))))
    {
        r->yaw_integral = 0.0f;
        r->gyro_deriv = 0.0f;
        r->gyro_last = r->omega_gyro;
        r->gyro_d_init = 0U;
        out_pwm = limit(pwm_ff, TRACK_GYRO_PWM_LIMIT);
        r->turn_pwm = out_pwm;
        r->omega_cmd = out_pwm / TRACK_GYRO_FF_PWM;
        return out_pwm;
    }

    e = ref - gyro;

    /* 真正 S 弯大幅反向（|ω_ref|>=0.45 rad/s）才清积分；直道零点附近微小噪声过零绝不硬清积分，消除直道阶跃抽搐。 */
    if (fabsf(ref) >= 0.45f && ref * r->yaw_integral < 0.0f)
    {
        r->yaw_integral = 0.0f;
    }

    raw_d = r->gyro_d_init ? ((gyro - r->gyro_last) / dt) : 0.0f;
    r->gyro_last = gyro;
    r->gyro_d_init = 1U;
    d_alpha = dt / (TRACK_GYRO_D_TAU_S + dt);
    r->gyro_deriv += d_alpha * (raw_d - r->gyro_deriv);

    ensure_nav_init(r);
    ensure_ring_init(r);
    if (r->ring_active)
    {
        const TrackRingParams *rp = active_ring_params(r);
        kp_pwm = ((float)rp->yaw_kp_x100 * 0.01f) * TRACK_GYRO_PWM_SCALE;
        ki_pwm = ((float)rp->yaw_ki_x100 * 0.01f) * TRACK_GYRO_PWM_SCALE;
        kd_val = (float)rp->gyro_kd_x100 * 0.01f;
    }
    else if (r->sudoku_zone_active && r->sudoku_pid_valid)
    {
        kp_pwm = ((float)r->sudoku_yaw_kp_x100 * 0.01f) * TRACK_GYRO_PWM_SCALE;
        ki_pwm = ((float)r->sudoku_yaw_ki_x100 * 0.01f) * TRACK_GYRO_PWM_SCALE;
        kd_val = (float)r->sudoku_gyro_kd_x100 * 0.01f;
    }
    else
    {
        const TrackNavParams *np = active_nav_params(r);
        kp_pwm = active_yaw_kp(r) * TRACK_GYRO_PWM_SCALE;
        ki_pwm = active_yaw_ki(r) * TRACK_GYRO_PWM_SCALE;
        kd_val = (float)np->gyro_kd_x100 * 0.01f;
    }

    {
        /* 角速度内环动态权重重构（满足“参数拉满、转弯拉满力、直道稳舵不打架”）：
         *   1) 带载横向摩擦速度前馈：高速过弯由零噪声前馈主动分担轮胎侧偏阻力；
         *   2) 直道微振柔化 vs 弯道满力直通：直道（|ω_ref|<0.45）底盘高频微振（|e|<0.40）采用光滑二阶压缩，
         *      消除高 Kp 在直道诱发的左右削顶掉速；一旦进入弯道或大扰动 100% 满比例释放；
         *   3) 入弯同向建角免反抽：主动入弯且角速度向目标爬升未达 90% 时，微分阻尼降至 22%，
         *      杜绝高 Kd 在入弯发力瞬间反向抽打抵消 P 项；达标或出弯立即 100% 满阻尼锁死超调；
         *   4) 弯中防微分噪声反相打架：持续转弯且未发生真实甩尾超调时，禁止单拍微分毛刺将差速扭矩
         *      反打成反向满幅（终结 10000/0 左右交替砍半轮速），真实超调甩尾则完全放开反打救车。 */
        float load_ff = (fabsf(v) > 0.60f && fabsf(ref) >= TRACK_GYRO_STRAIGHT_REF_RAD)
                      ? (TRACK_GYRO_FF_PWM * TRACK_GYRO_LOAD_FF_GAIN * fminf(fabsf(v), 3.0f) * ref)
                      : 0.0f;
        float e_p = e;
        float d_scale = 1.0f;

        if (fabsf(ref) < TRACK_GYRO_STRAIGHT_REF_RAD && fabsf(e) < 0.40f)
        {
            float ae = fabsf(e);
            e_p = e * (ae / (ae + TRACK_GYRO_STRAIGHT_KNEE));
        }
        if (fabsf(ref) >= 0.60f && (e * ref) > 0.0f &&
            (r->gyro_deriv * ref) > 0.0f && fabsf(gyro) < 0.90f * fabsf(ref))
        {
            d_scale = TRACK_GYRO_TURNIN_D_SCALE;
        }

        p_term = kp_pwm * e_p;
        d_term = limit(-kd_val * d_scale * r->gyro_deriv, TRACK_GYRO_PWM_LIMIT);
        integ = limit(r->yaw_integral + ki_pwm * e * dt, TRACK_GYRO_I_LIMIT_PWM);

        raw_pwm = pwm_ff + load_ff + p_term + integ + d_term;
        if (fabsf(ref) >= 0.55f && (gyro * ref) >= -0.15f &&
            fabsf(gyro) <= 1.25f * fabsf(ref) + 0.40f)
        {
            float floor_pwm = 0.10f * pwm_ff;
            if (ref > 0.0f && raw_pwm < floor_pwm) raw_pwm = floor_pwm;
            else if (ref < 0.0f && raw_pwm > floor_pwm) raw_pwm = floor_pwm;
        }
        out_pwm = limit(raw_pwm, TRACK_GYRO_PWM_LIMIT);

        if (raw_pwm != out_pwm && e * out_pwm > 0.0f)
        {
            float raw_hold = pwm_ff + load_ff + p_term + r->yaw_integral + d_term;
            if (fabsf(ref) >= 0.55f && (gyro * ref) >= -0.15f &&
                fabsf(gyro) <= 1.25f * fabsf(ref) + 0.40f)
            {
                float floor_pwm = 0.10f * pwm_ff;
                if (ref > 0.0f && raw_hold < floor_pwm) raw_hold = floor_pwm;
                else if (ref < 0.0f && raw_hold > floor_pwm) raw_hold = floor_pwm;
            }
            out_pwm = limit(raw_hold, TRACK_GYRO_PWM_LIMIT);
        }
        else
        {
            r->yaw_integral = integ;
        }
    }

    r->turn_pwm = out_pwm;
    r->omega_cmd = out_pwm / TRACK_GYRO_FF_PWM;
    return out_pwm;
}

/* 汇总解耦输出（target_rpm + turn_pwm）与运动学等效左右轮目标 rpm。 */
static TrackDrive make_drive(TrackState *r, float v, float omega_ref,
                             float gyro, uint8_t gyro_ok, float dt)
{
    TrackDrive out;
    float factor = 60.0f / (6.2831853f * TRACK_RADIUS_M);
    float peak;

    r->speed_cmd = v;
    out.turn_pwm = gyro_turn_pwm(r, omega_ref, gyro, gyro_ok, v, dt);

    out.target_rpm = v * factor;
    if (out.target_rpm > BOARD_RPM_LIMIT) out.target_rpm = BOARD_RPM_LIMIT;
    if (out.target_rpm < -BOARD_RPM_LIMIT) out.target_rpm = -BOARD_RPM_LIMIT;

    /* 运动学等效左右轮 rpm（同步采用外轮增速/内轮减速不对称差速系数，供速度环纯差速模式与遥测参考）。 */
    {
        float k_out = (r->profile.diff_out_pct == 0U && r->profile.diff_in_pct == 0U)
                    ? 1.0f : ((float)r->profile.diff_out_pct * 0.01f);
        float k_in  = (r->profile.diff_out_pct == 0U && r->profile.diff_in_pct == 0U)
                    ? 1.0f : ((float)r->profile.diff_in_pct * 0.01f);
        float abs_half = 0.5f * TRACK_WIDTH_M * fabsf(r->omega_ref);
        float half_out = abs_half * k_out;
        float half_in  = limit(abs_half * k_in, fabsf(v));
        if (r->omega_ref >= 0.0f)
        {
            out.rpm[0] = (v - half_in)  * factor;
            out.rpm[1] = (v + half_out) * factor;
        }
        else
        {
            out.rpm[0] = (v + half_out) * factor;
            out.rpm[1] = (v - half_in)  * factor;
        }
    }
    peak = fmaxf(fabsf(out.rpm[0]), fabsf(out.rpm[1]));
    if (peak > BOARD_RPM_LIMIT)
    {
        out.rpm[0] *= BOARD_RPM_LIMIT / peak;
        out.rpm[1] *= BOARD_RPM_LIMIT / peak;
    }
    return out;
}

/*
 * 函数名称：curve_band_speed
 * 函数功能：连续曲率限速 v_lim = min(v_cruise, sqrt(a_lat_limit / |k|))。
 * 参数说明：np —— 当前圈导航参数；r —— 巡线状态（保留参数）；k —— 曲率，1/m。
 * 返回参数：该曲率限速，m/s；近直道返回大值（由本圈巡航速度封顶）。
 * 备注信息：a_lat_limit 存在兼容字段 ay_max_x100（NAV 每圈可调 2.5..25 m/s²）；
 *           原缓弯/急弯固定速度档位字段只作 Flash/蓝牙兼容，不参与控制。
 */
static float curve_band_speed(const TrackNavParams *np, const TrackState *r, float k)
{
    const float ak = fabsf(k);
    float a_lat;
    (void)r;
    if (!np) return 1e9f;
    if (ak < 0.02f) return 1e9f; /* 近直道：由本圈巡航速度封顶 */
    a_lat = (float)(np->ay_max_x100 ? np->ay_max_x100
                                    : (uint16_t)(TRACK_LAT_ACCEL_DEFAULT_MPS2 * 100.0f + 0.5f)) * 0.01f;
    if (a_lat < TRACK_LAT_ACCEL_MIN_MPS2) a_lat = TRACK_LAT_ACCEL_MIN_MPS2;
    if (a_lat > TRACK_LAT_ACCEL_MAX_MPS2) a_lat = TRACK_LAT_ACCEL_MAX_MPS2;
    return sqrtf(a_lat / ak);
}

/*
 * 函数名称：preview_brake_limit
 * 函数功能：按前瞻距离和该点所在档位的限速计算当前允许的最高车速。
 * 参数说明：v_des —— 当前规划速度；k —— 前瞻点曲率；d_m —— 前瞻距离；np —— 导航参数。
 * 返回参数：不超过 v_des 的允许速度，m/s。
 * 备注信息：v_allow = sqrt(v_band² + 2·a_brake·max(0,d-reaction))；
 *           d=0 时退化为 v_band，用于车轴当前位置的强制档位速度。
 */
static float preview_brake_limit(float v_des, float k, float d_m, const TrackNavParams *np, const TrackState *r)
{
    const float v_band = curve_band_speed(np, r, k);
    float d_eff, v_allow;
    if (!(v_band > 0.0f) || !(v_band < v_des)) return v_des;
    d_eff = d_m - TRACK_PREVIEW_REACTION_M;
    if (d_eff < 0.0f) d_eff = 0.0f;
    v_allow = sqrtf(v_band * v_band + 2.0f * TRACK_PREVIEW_BRAKE_MPS2 * d_eff);
    return (v_allow < v_des) ? v_allow : v_des;
}

/*
 * 函数名称：precorner_brake_limit
 * 函数功能：入弯前 0.80 m 直接压到所在档位限速。
 * 参数说明：v_des —— 当前规划速度；k —— 近端/前瞻曲率；d_m —— 前瞻距离；np —— 导航参数。
 * 返回参数：不超过 v_des 的允许速度。
 * 备注信息：与 preview_brake_limit 的区别是不再扣 reaction 做开方包络；
 *           直道（|κ|<0.50）不触发；实际减速度固定为 TRACK_DECEL_DOWN_MPS2。
 */
static float precorner_brake_limit(float v_des, float k, float d_m, const TrackNavParams *np, const TrackState *r)
{
    const float v_band = curve_band_speed(np, r, k);
    if (!(v_band > 0.0f) || !(v_band < v_des)) return v_des;
    if (d_m > TRACK_PRECORNER_BRAKE_DIST_M) return v_des;
    return v_band;
}

/* 每帧最大行程限速：低帧率时先限速，避免一帧走 12 cm。
 * 未测到真实帧间隔时按 50 FPS 兜底；测得 14.8 FPS 后自动降到 ~1.18 m/s。 */
static float frame_travel_limit(const TrackState *r, float v_des)
{
    float fd = r->vision_frame_dt;
    float v_cap;
    if (!(fd > 0.008f)) fd = 1.0f / 50.0f;
    if (fd > 0.20f) fd = 0.20f;
    v_cap = TRACK_MAX_FRAME_TRAVEL_M / fd;
    return (v_cap < v_des) ? v_cap : v_des;
}

TrackDrive Track_BenchStep(TrackState *r, float v, float curvature,
                           float gyro, uint8_t gyro_ok, float dt)
{
    float k = limit(curvature, curve_limit_inv_m(r));

    r->curve_pp = curvature;
    r->curve_target = k;
    r->curve_cmd = k;
    return make_drive(r, v, v * k, gyro, gyro_ok, dt);
}

static TrackDrive gap_line_drive(TrackState *r, float speed, uint8_t explicit_gap_rpm,
                                 float gyro, uint8_t gyro_ok, float dt)
{
    const float target = explicit_gap_rpm ? speed : fminf(speed, 1.05f);
    const float v = fmaxf(target, r->v_meas_mps);
    const float look = fminf(0.68f, fmaxf(0.38f, v * 0.36f));
    /* gap_axis_yaw 是端面测量坐标轴；gap_guide_yaw 可由出口横边法向实时刷新。
     * 坐标目标 aim 仍相对 gap_axis_yaw，换算到引导轴后叠加与速度无关的航向刚度项，
     * 避免低速/gap_rpm 较小时 2*v/look 把回正压得过弱。 */
    const float guide_yaw = r->gap_guide_valid ? r->gap_guide_yaw : r->gap_axis_yaw;
    const float aim = atan2f(-r->gap_left_m, look) + (r->gap_axis_yaw - guide_yaw);
    const float heading = r->yaw - guide_yaw;
    const float err = aim - heading;
    const float omega = (2.0f * v / look + TRACK_GAP_AXIS_STIFFEN) * sinf(err);
    return make_drive(r, target, limit(omega, TRACK_GAP_OMEGA_MAX), gyro, gyro_ok, dt);
}

/*
 * 五次 C2 光滑多项式 s(u) = 10u³ - 15u⁴ + 6u⁵：
 * 起止位置、一阶斜率、二阶曲率均为 0，用于生成无折角、无曲率跳变的绕障 S 曲线横向偏移。
 * 同时返回一阶导 d1 与二阶导 d2（对 u），供航向目标与曲率前馈使用。
 */
static float bypass_quintic(float u, float *d1, float *d2)
{
    if (u < 0.0f) u = 0.0f;
    if (u > 1.0f) u = 1.0f;
    {
        float u2 = u * u;
        float om = 1.0f - u;
        if (d1 != NULL) *d1 = 30.0f * u2 * om * om;
        if (d2 != NULL) *d2 = 60.0f * u * om * (1.0f - 2.0f * u);
        return u * u2 * (10.0f + u * (-15.0f + 6.0f * u));
    }
}

/*
 * 道路系绕障横向偏移 l(s)（米，左正；右绕 offset 为负）及其对弧长的一阶导/二阶导：
 *   [0, s_p0]        : 五次 S 曲线从 0 平滑外切到 offset
 *   [s_p0, s_p1]     : 平行清尾段保持 offset
 *   [s_p1, s_end]    : 五次 S 曲线从 offset 平滑回切到 0
 *   s >= s_end       : 回到道路中线偏移 0（交回视觉前继续按中线闭环）
 */
static float bypass_offset_profile(float s, float s_p0, float s_p1, float s_end,
                                   float offset, float *dlds, float *d2lds2)
{
    float d1 = 0.0f, d2 = 0.0f;
    float out = 0.0f;
    if (s <= 0.0f) {
        out = 0.0f;
    } else if (s < s_p0) {
        float L = (s_p0 > 0.05f) ? s_p0 : 0.05f;
        float v = bypass_quintic(s / L, &d1, &d2);
        out = offset * v;
        d1 = offset * d1 / L;
        d2 = offset * d2 / (L * L);
    } else if (s <= s_p1) {
        out = offset;
    } else if (s < s_end) {
        float L = s_end - s_p1;
        float v;
        if (L < 0.15f) L = 0.15f;
        v = bypass_quintic((s - s_p1) / L, &d1, &d2);
        out = offset * (1.0f - v);
        d1 = -offset * d1 / L;
        d2 = -offset * d2 / (L * L);
    } else {
        out = 0.0f;
    }
    if (dlds != NULL) *dlds = d1;
    if (d2lds2 != NULL) *d2lds2 = d2;
    return out;
}

/* 当前圈近端预瞄距离（米）：视觉 bit5 曲率测的是车轴前方该距离处的几何曲率，
 * 绕障/速度规划按里程回查 curve_at_distance 得到车轴当前位置的曲率。 */
static float nav_near_preview_m(const TrackState *r)
{
    const uint8_t lap2 = (uint8_t)(r->lap >= 2U);
    uint16_t base_px = lap2 ? r->profile.lap2_lookahead_px : r->profile.lap1_lookahead_px;
    const uint16_t ring_px = lap2 ? r->profile.lap2_ring_lookahead_px : r->profile.lap1_ring_lookahead_px;
    float extra_px = fmaxf(0.0f, fminf((r->v_meas_mps - 1.10f) * 85.0f, 115.0f));
    const int tight_look = r->ring_active || (fabsf(r->curve_cmd) >= 2.2f && ring_px > 0U);
    float d;
    if (tight_look && ring_px > 0U)
    {
        base_px = ring_px;
        extra_px = fminf(extra_px * 0.15f, 15.0f);
    }
    if (base_px == 0U) base_px = (uint16_t)TRACK_LAP1_LOOKAHEAD_DEFAULT_PX;
    d = ((float)base_px + extra_px) * TRACK_VISION_M_PER_PX;
    if (d < 0.20f) d = 0.20f;
    return d;
}

static uint32_t obs_sample_ms(const CarVisionObservation *o, uint32_t now)
{
    uint32_t ref_ms = now;
    if (o && o->received_ms != 0U && (uint32_t)(now - o->received_ms) <= VIS_MAX_AGE_MS)
    {
        ref_ms = o->received_ms;
    }
    if (o && o->processing_age_ms > 0U)
    {
        return (ref_ms >= (uint32_t)o->processing_age_ms)
             ? (ref_ms - (uint32_t)o->processing_age_ms)
             : 0U;
    }
    return ref_ms;
}

/* 只监测首段转向响应。左正右负，实际转角由融合航向给出，不能用指令积分代替。
 * 普通直道包、重复序号和估计包都不能重新设定起点。
 * 故障条件改为“相对响应不足”而不是固定 6°：高速入环时执行器/车身滞后会让前
 * 0.4 m 内只转几度，旧逻辑（0.30 m）会误判并锁 TRACK_FAULT_RING_ENTRY 直接停车；
 * 现在要求前进 0.40 m 后实际转角仍不足期望弧长的 50%（且期望按上限 20° 封顶）
 * 才判故障。 */
static int entry_response_missed(TrackState *r, float ds)
{
    float actual, expected, need;
    if (!r->entry_watch) return 0;
    r->entry_travel_m += fmaxf(0.0f, ds);
    actual = (r->yaw - r->entry_start_yaw) * (r->entry_k > 0.0f ? 1.0f : -1.0f);
    if (actual >= TRACK_ENTRY_MIN_YAW_RAD)
    {
        r->entry_confirmed = 1U;
        r->entry_watch = r->entry_recover = 0U;
        return 0;
    }
    expected = fabsf(r->entry_k) * r->entry_travel_m;
    if (r->entry_travel_m >= TRACK_ENTRY_RESPONSE_M && actual < 0.28f * expected)
        r->entry_recover = 1U;
    need = 0.5f * expected;
    if (need > TRACK_ENTRY_MAX_YAW_RAD) need = TRACK_ENTRY_MAX_YAW_RAD;
    return (r->entry_travel_m >= TRACK_ENTRY_MAX_M) && (actual < need);
}

TrackDrive Track_Step(TrackState *r, const CarVisionObservation *o,
                      float dl, float dr, float dt,
                      float gyro, uint8_t gyro_ok, uint8_t stationary, uint32_t now)
{
    TrackDrive stop = {{0.0f, 0.0f}, 0.0f, 0.0f};
    float ds = 0.5f * (dl + dr);
    float dyaw = (dr - dl) / TRACK_WIDTH_M;
    float s, speed, heading, along;
    float v_target, base_v;
    float speed_preview_near_m, speed_preview_far_m, speed_k_current;
    int road, measured_road, new_frame, in_window;
    int pure_stanley;
    int curve_lost = 0;
    int gap_align = 0;

    if (r->phase == TRACK_SEGMENT_FINISHED || r->phase == TRACK_SEGMENT_FAULT)
    {
        reset_gyro_loop(r);
        return stop;
    }

    if (!(dt > 0.0f) || !isfinite(dt))
    {
        r->fault_reason = TRACK_FAULT_PERIOD;
        r->phase = TRACK_SEGMENT_FAULT;
        reset_gyro_loop(r);
        return stop;
    }
    /* 偶发单拍周期抖动（如 16..50 ms）钳位平滑过渡，不再莫名其妙判赛段故障锁停！ */
    if (dt < 0.001f) dt = 0.001f;
    if (dt > 0.025f) dt = 0.025f;
    ensure_nav_init(r);
    ensure_ring_init(r);
    ensure_profile_init(r);
    pure_stanley = active_nav_params(r)->pure_stanley_enable ? 1 : 0;

    /* 惯导航向解耦：陀螺在线时 100% 采用 200 Hz 纯陀螺角速度积分，
     * 彻底剥离满力过弯时外轮驱动滑转与内轮卸载造成的 15% 轮速差虚高偏航角污染；
     * 仅在陀螺离线时回退轮速差里程计航向兜底。 */
    if (gyro_ok && isfinite(gyro)) dyaw = gyro * dt;
    r->yaw += dyaw;
    r->distance += ds;
    {
        float ds_fwd = fmaxf(0.0f, ds);
        float k_cmd_prev = (r->have_curve && isfinite(r->curve_cmd))
                         ? limit(r->curve_cmd, curve_limit_inv_m(r)) : 0.0f;
        float d_near_prev = nav_near_preview_m(r);
        float k_axle_prev = (r->distance > d_near_prev && r->curve_hist_fill > 0U)
                          ? limit(curve_at_distance(r, r->distance - d_near_prev), curve_limit_inv_m(r))
                          : ((r->track_curve_valid && isfinite(r->curve_track))
                             ? limit(r->curve_track, curve_limit_inv_m(r)) : k_cmd_prev);
        r->cmd_yaw += k_cmd_prev * ds_fwd;
        r->road_yaw += k_axle_prev * ds_fwd;
    }
    if (r->phase == TRACK_SEGMENT_TRACK && entry_response_missed(r, ds))
    {
        r->fault_reason = TRACK_FAULT_RING_ENTRY;
        r->phase = TRACK_SEGMENT_FAULT;
        reset_gyro_loop(r);
        return stop;
    }
    if (r->gap_edge_samples)
    {
        const float mid = r->yaw - 0.5f * dyaw - r->gap_axis_yaw;
        r->gap_along_m += ds * cosf(mid);
        r->gap_left_m += ds * sinf(mid);
        if (r->phase != TRACK_SEGMENT_GAP && now - r->gap_edge_ms > TRACK_GAP_CONFIRM_TIMEOUT_MS)
            r->gap_edge_samples = 0U;
    }

    /* ---- 车尾完全越过斑马线最前端：纯斑马线计圈与完赛（无任何里程阈值强制切圈/完赛） ----
     * 摄像头首次确认斑马线即记录参考点到斑马线最前端的距离并锁存目标里程；
     * 5 ms 编码器递推直至车尾完全越过最前端（seen_far + 车尾 + 余量）：
     *   - 第 1 次过斑马线（起跑线）：保持第 1 圈速度与预瞄；
     *   - 第 2 次车尾越过斑马线最前端：恰好切入第 2 圈，立即启动 5 s 低速寻数独窗口；
     *   - 第 3 次车尾越过斑马线最前端：该拍立即判定完赛停车！ */
    if (r->zebra_seen_valid)
    {
        float need = r->zebra_seen_far_m + TRACK_ZEBRA_REAR_M + TRACK_ZEBRA_CROSS_MARGIN_M;
        if ((r->distance - r->zebra_seen_odom) >= need &&
            (r->zebra_cross_count == 0U ||
             (r->distance - r->zebra_cross_odom) >= TRACK_ZEBRA_CROSS_COOLDOWN_M))
        {
            r->zebra_seen_valid = 0U;
            r->zebra_active = 0U;
            r->zebra_frames = 0U;
            if (r->zebra_cross_count < 0xFFU) r->zebra_cross_count++;
            r->zebra_cross_odom = r->distance;
#if TRACK_LAP_EVENT_ENABLE
            if (r->zebra_cross_count >= TRACK_ZEBRA_FINISH_COUNT)
            {
                /* 第 3 次车尾越过斑马线最前端：正式完赛，立即停车。 */
                r->phase = TRACK_SEGMENT_FINISHED;
                r->bypass_stage = TRACK_BYPASS_NONE;
                r->obs_approach = TRACK_APPROACH_NONE;
                r->sudoku_zone_active = 0U;
                r->sudoku_stage = TRACK_SUDOKU_DONE;
                reset_gyro_loop(r);
                return stop;
            }
            if (r->lap < 2U && r->zebra_cross_count >= TRACK_ZEBRA_LAP2_COUNT)
            {
                /* 第 2 次车尾越过斑马线最前端：恰好计入第 2 圈，并立即进入 5 s 低速寻数独窗口。 */
                r->lap = 2U;
                r->lap2_start_m = r->distance;
#if TRACK_SUDOKU_ZONE_ENABLE
                if (!((r->sudoku_tile_mask & 0x0FU) == 0x0FU &&
                      r->sudoku_solve_state == (uint8_t)TRACK_SUDOKU_SOLVE_OK))
                {
                    r->sudoku_stage = TRACK_SUDOKU_SEARCH;
                    r->sudoku_zone_active = 1U;
                    r->sudoku_zone_entry_odom = r->distance;
                    r->sudoku_zone_entry_ms = now;
                    r->sudoku_stage_ms = now;
                    r->sudoku_target_tile = sudoku_next_pending(r->sudoku_tile_mask);
                    r->sudoku_skip_mask = 0U;
                    r->sudoku_retries = 0U;
                    r->sudoku_target_seen = 0U;
                    r->sudoku_first_board_valid = 0U;
                    r->sudoku_first_tile_id = 0xFFU;
                    r->sudoku_clear_req = 0U;
                    r->sudoku_floor_odom = r->distance - TRACK_SUDOKU_FLOOR_MARGIN_M;
                    r->sudoku_progress_odom = r->distance;
                    if (!r->sudoku_road_yaw_valid)
                    {
                        r->sudoku_road_yaw = r->yaw;
                        r->sudoku_road_yaw_valid = 1U;
                    }
                }
#endif
            }
#endif
        }
    }

    /* 黄障回正后的急弯入口缓冲限速到期：按里程或时间任一满足即平滑恢复巡航。 */
    if (r->yellow_post_active &&
        (r->distance >= r->yellow_post_until_odom ||
         (uint32_t)(now - r->yellow_post_entry_ms) >= TRACK_BYPASS_POST_HOLD_MS))
    {
        r->yellow_post_active = 0U;
    }
    if (r->gap_out_hold_active &&
        (r->distance >= r->gap_out_hold_until_odom ||
         (uint32_t)(now - r->gap_out_hold_entry_ms) >= TRACK_GAP_OUT_HOLD_MS))
    {
        r->gap_out_hold_active = 0U;
    }
    if (r->ring_out_hold_active &&
        (r->distance >= r->ring_out_hold_until_odom ||
         (uint32_t)(now - r->ring_out_hold_entry_ms) >= TRACK_RING_OUT_HOLD_MS))
    {
        r->ring_out_hold_active = 0U;
    }

    history_push(r);

    {
        float v_inst = ds / dt;
        r->v_meas_mps += (dt / (0.015f + dt)) * (v_inst - r->v_meas_mps);
    }
    /* 持续估计车体物理陀螺曲率 κ_gyro = ω_gyro / v_meas 与环岛累计转角，
     * 丢线瞬间即便最后一帧视觉曲率抖动归零，陀螺仍记住车正在过的真实弯道半径。 */
    if (gyro_ok && isfinite(gyro) && r->v_meas_mps >= 0.22f)
    {
        float k_g_inst = limit(gyro / r->v_meas_mps, TRACK_PRED_KAPPA_MAX_INV_M);
        float alpha_g = dt / (0.045f + dt);
        r->pred_k_gyro += alpha_g * (k_g_inst - r->pred_k_gyro);
    }
    else if (r->v_meas_mps < 0.08f)
    {
        float decay_g = fminf(1.0f, dt / 0.25f);
        r->pred_k_gyro *= (1.0f - decay_g);
    }
    if (r->ring_fs_armed && r->ring_yaw_valid)
    {
        float sgn = (r->ring_last_turn_sign != 0)
                  ? (float)r->ring_last_turn_sign
                  : ((r->pred_k_ring >= 0.0f) ? 1.0f : -1.0f);
        float turned = sgn * (r->yaw - r->ring_entry_yaw);
        if (turned > r->ring_accum_yaw) r->ring_accum_yaw = turned;
    }
    if (r->est_pose_valid)
    {
        float k_path = pure_stanley ? 0.0f
                     : ((r->track_curve_valid && isfinite(r->curve_track))
                        ? limit(r->curve_track, curve_limit_inv_m(r))
                        : (r->have_curve && isfinite(r->curve_cmd) ? limit(r->curve_cmd, curve_limit_inv_m(r)) : 0.0f));
        float prev_hdg = r->est_heading_rad;
        r->est_heading_rad = limit(prev_hdg + dyaw - k_path * ds, 1.57f);
        r->est_lateral_m = limit(r->est_lateral_m + ds * sinf(0.5f * (prev_hdg + r->est_heading_rad)), 1.0f);
    }

    /* 已彻底删除按里程判定第二圈与按里程判定完赛：仅以过斑马线次数（2 进二圈 / 3 完赛）为准。 */

    /* ---- 视觉观测解析：硬限幅直通，无曲率低通延迟 ---- */
    if (!r->have_step_time)
    {
        r->have_step_time = 1U;
        r->last_road_ms = now;
        r->last_curve_ms = now;
        r->last_rx_ms = now;
        r->last_measured_odom = r->distance;
        r->last_yellow_ms = now;
        r->last_red_ms = now;
        r->last_zebra_ms = now;
        r->last_ring_ms = now;
        r->last_gap_ms = now;
        r->ring_last_measured_ms = now;
        r->ring_last_valid_cmd_ms = now;
        r->ring_last_measured_odom = r->distance;
        r->ring_last_valid_cmd_odom = r->distance;
    }
    new_frame = 0;
    road = 0;
    measured_road = 0;
    if (pure_stanley)
    {
        /* 纯斯坦利模式：彻底屏蔽曲率接收与缓存，仅依赖视觉横向误差+航向角。 */
        r->curve_pp = 0.0f;
        r->last_curve = 0.0f;
        r->last_measured_curve = 0.0f;
        r->curve_target = 0.0f;
        r->curve_cmd = 0.0f;
        r->curve_track = 0.0f;
        r->track_curve_valid = 0U;
        r->have_curve = 0U;
        r->curve_estimated = 0U;
    }

    if (o)
    {
        uint32_t sample_ms = obs_sample_ms(o, now);
        uint8_t obs_fresh_rx = (o->processing_age_ms < TRACK_OBS_FRESH_MAX_MS) &&
                               (o->received_ms == 0U || (uint32_t)(now - o->received_ms) < TRACK_OBS_FRESH_MAX_MS);
        r->last_rx_ms = now;
        new_frame = !r->have_sequence || o->sequence != r->last_sequence;
        r->last_sequence = o->sequence;
        r->have_sequence = 1U;
        if (new_frame)
        {
            /* 实际帧间隔（含串口/处理节拍），用于每帧行程限速。 */
            if (r->have_vision_frame)
            {
                const uint32_t frame_ms = (uint32_t)(now - r->last_vision_frame_ms);
                if (frame_ms >= 8U && frame_ms <= 200U)
                {
                    const float fd = (float)frame_ms * 0.001f;
                    if (r->vision_frame_dt <= 0.0f) r->vision_frame_dt = fd;
                    else r->vision_frame_dt += 0.25f * (fd - r->vision_frame_dt);
                }
            }
            r->last_vision_frame_ms = now;
            r->have_vision_frame = 1U;
        }

        if (pure_stanley)
        {
            road = o->element != VISION_ELEMENT_GAP &&
                   ((o->valid_mask & VISION_LATERAL_VALID) != 0U) &&
                   ((o->valid_mask & VISION_HEADING_VALID) != 0U) &&
                   !(o->valid_mask & VISION_CURVATURE_ESTIMATED) &&
                   o->confidence >= 0.35f;
            measured_road = road;
            if (new_frame && road)
            {
                float ds_lag, dyaw_lag, vis_hdg_now, vis_lat_now;

                anchor_from_history(r, o->processing_age_ms);
                ds_lag = fmaxf(0.0f, r->distance - r->anchor_dist);
                dyaw_lag = r->yaw - r->anchor_yaw;
                vis_hdg_now = limit(o->heading_rad + dyaw_lag, 1.57f);
                vis_lat_now = limit(o->lateral_m + ds_lag * sinf(0.5f * (o->heading_rad + vis_hdg_now)), 1.0f);

                if (!r->est_pose_valid)
                {
                    r->est_heading_rad = vis_hdg_now;
                    r->est_lateral_m = vis_lat_now;
                    r->est_pose_valid = 1U;
                }
                else
                {
                    float vis_alpha = (float)active_nav_params(r)->vis_alpha_x100 * 0.01f;
                    r->est_heading_rad += vis_alpha * (vis_hdg_now - r->est_heading_rad);
                    r->est_lateral_m += vis_alpha * (vis_lat_now - r->est_lateral_m);
                }
                r->last_pose_ms = sample_ms;
            }
            if (new_frame && measured_road)
            {
                r->last_road_ms = sample_ms;
            }
        }
        else
        {
            road = (o->valid_mask & VISION_CURVATURE_VALID) && o->confidence >= 0.35f;
            measured_road = road && !(o->valid_mask & VISION_CURVATURE_ESTIMATED);
#if TRACK_ESTIMATED_CURVE_MAX_MS > 0
            if (measured_road || (road && r->phase == TRACK_SEGMENT_TRACK && r->ring_failsafe < 2U &&
                                  (uint32_t)(now - r->last_road_ms) < TRACK_ESTIMATED_CURVE_MAX_MS))
#else
            if (measured_road || (road && r->phase == TRACK_SEGMENT_TRACK && r->ring_failsafe < 2U))
#endif
            {
                r->curve_pp = o->curvature_inv_m;
                r->last_curve = limit(o->curvature_inv_m, curve_limit_inv_m(r));
                r->curve_estimated = (o->valid_mask & VISION_CURVATURE_ESTIMATED) ? 1U : 0U;
                r->have_curve = 1U;
                if (new_frame)
                {
                    r->last_curve_ms = sample_ms;
                    anchor_from_history(r, o->processing_age_ms);
                }
            }
            if (new_frame)
            {
                if (o->valid_mask & VISION_TRACK_CURVATURE_VALID)
                {
                    r->curve_track = o->track_curvature_inv_m;
                    r->track_curve_valid = 1U;
                }
                else
                {
                    r->track_curve_valid = 0U;
                }

                /* 远端预瞄曲率（v3）：只用于速度规划提前减速，不进入转向几何。 */
                if (o->valid_mask & VISION_FAR_CURVATURE_VALID)
                {
                    r->curve_far = limit(o->far_curvature_inv_m, curve_limit_inv_m(r));
                    r->far_curve_valid = 1U;
                }
                else
                {
                    r->far_curve_valid = 0U;
                }

                if ((o->valid_mask & VISION_LATERAL_VALID) &&
                    (o->valid_mask & VISION_HEADING_VALID) &&
                    !(o->valid_mask & VISION_CURVATURE_ESTIMATED) &&
                    o->confidence >= 0.35f)
                {
                    float ds_lag, dyaw_lag, k_path, d_road_lag, vis_hdg_now, vis_lat_now;

                    anchor_from_history(r, o->processing_age_ms);
                    ds_lag = sudoku_is_reversing(r)
                           ? (r->distance - r->anchor_dist)
                           : fmaxf(0.0f, r->distance - r->anchor_dist);
                    dyaw_lag = r->yaw - r->anchor_yaw;
                    k_path = (o->valid_mask & VISION_TRACK_CURVATURE_VALID)
                           ? limit(o->track_curvature_inv_m, curve_limit_inv_m(r))
                           : (r->have_curve && isfinite(r->last_curve) ? r->last_curve : 0.0f);
                    /* 位姿延迟外推采用拍照至当前时刻车轴真实走过的历史道路转角，
                     * 避免入弯前直道把 0.5m 前方预瞄弯曲率提前扣到当前车轴造成虚假偏航跳变。 */
                    d_road_lag = sudoku_is_reversing(r)
                               ? (k_path * ds_lag)
                               : (r->road_yaw - r->anchor_road_yaw);
                    vis_hdg_now = limit(o->heading_rad + dyaw_lag - d_road_lag, 1.57f);
                    vis_lat_now = limit(o->lateral_m + ds_lag * sinf(0.5f * (o->heading_rad + vis_hdg_now)), 1.0f);

                    if (!r->est_pose_valid)
                    {
                        r->est_heading_rad = vis_hdg_now;
                        r->est_lateral_m = vis_lat_now;
                        r->est_pose_valid = 1U;
                    }
                    else
                    {
                        float vis_alpha = (float)active_nav_params(r)->vis_alpha_x100 * 0.01f;
                        r->est_heading_rad += vis_alpha * (vis_hdg_now - r->est_heading_rad);
                        r->est_lateral_m += vis_alpha * (vis_lat_now - r->est_lateral_m);
                    }
                    r->last_pose_ms = sample_ms;
                }
                else if (road)
                {
                    r->est_pose_valid = 0U;
                }
            }
            if (new_frame && measured_road)
            {
                float k_src = (r->track_curve_valid && isfinite(r->curve_track))
                            ? limit(r->curve_track, TRACK_PRED_KAPPA_MAX_INV_M)
                            : limit(r->last_curve, TRACK_PRED_KAPPA_MAX_INV_M);
                r->last_measured_curve = r->last_curve;
                r->last_road_ms = sample_ms;
                r->last_measured_odom = r->distance;
                if (fabsf(k_src) >= 0.45f)
                {
                    r->vis_last_turn_sign = (k_src > 0.0f) ? 1 : -1;
                }
                if (r->vis_fs_state == 2U)
                {
                    if (obs_fresh_rx)
                    {
                        if (r->vis_fs_recovery_frames < 0xFFU) r->vis_fs_recovery_frames++;
                        if (r->vis_fs_recovery_frames >= TRACK_RING_FS_RECOVERY_FRAMES)
                        {
                            r->vis_fs_state = 0U;
                            r->vis_fs_recovery_frames = 0U;
                            r->vis_fs_recover_stage = 0U;
                            r->vis_fs_stop_ms = 0U;
                            r->vis_fs_recover_ms = 0U;
                            r->vis_fs_hint_ms = 0U;
                            r->vis_fs_hint_used = 0U;
                            r->vis_pred_active = 0U;
                            r->vis_pred_mode = 0U;
                            r->straight_m = 0.0f;
                            if (r->speed_cmd < TRACK_RECOVER_LAUNCH_V_MPS)
                            {
                                r->speed_cmd = TRACK_RECOVER_LAUNCH_V_MPS;
                                r->speed_ramp_init = 1U;
                            }
                            r->recover_boost_until_ms = now + TRACK_RECOVER_BOOST_MS;
                        }
                    }
                }
                else
                {
                    r->vis_fs_state = 0U;
                    r->vis_fs_recovery_frames = 0U;
                    r->vis_fs_recover_stage = 0U;
                    r->vis_fs_stop_ms = 0U;
                    r->vis_fs_recover_ms = 0U;
                    r->vis_fs_hint_ms = 0U;
                    r->vis_fs_hint_used = 0U;
                }
                if (!r->pred_k_init || r->vis_pred_active)
                {
                    r->pred_k_meas = k_src;
                    r->pred_k_init = 1U;
                    if (r->vis_pred_active)
                    {
                        /* 从视觉丢失预测平滑切回双边/实测巡线：清零 straight_m 防误入 1.6 m 断路盲冲；
                         * 若期间已降速，开启 450 ms 低速强转向对齐窗口确保车头果断回正。 */
                        r->vis_pred_active = 0U;
                        r->vis_pred_mode = 0U;
                        r->vis_pred_turn_accum = 0.0f;
                        r->straight_m = 0.0f;
                        if (r->v_meas_mps < 0.38f)
                        {
                            r->recover_boost_until_ms = now + TRACK_RECOVER_BOOST_MS;
                        }
                    }
                }
                else
                {
                    r->pred_k_meas += 0.35f * (k_src - r->pred_k_meas);
                }
                if (r->distance >= 0.20f && r->curve_hist_fill >= 6U)
                {
                    float k_prev = limit(curve_at_distance(r, r->distance - 0.16f), TRACK_PRED_KAPPA_MAX_INV_M);
                    float dk_raw = limit((r->pred_k_meas - k_prev) / 0.16f, TRACK_PRED_SLOPE_MAX_INV_M2);
                    r->pred_dk_ds += 0.30f * (dk_raw - r->pred_dk_ds);
                }
                if ((r->ring_active || o->element == VISION_ELEMENT_RING) && fabsf(k_src) >= 0.45f)
                {
                    if (r->ring_last_turn_sign == 0 || k_src * (float)r->ring_last_turn_sign > 0.0f)
                    {
                        /* 防止丢线前最后 2 帧边线塌缩把已学到的真实环岛圆弧曲率拉扁。 */
                        if (fabsf(r->pred_k_ring) < 0.20f) r->pred_k_ring = k_src;
                        else if (fabsf(k_src) >= 0.60f * fabsf(r->pred_k_ring))
                        {
                            r->pred_k_ring += 0.25f * (k_src - r->pred_k_ring);
                        }
                        if (gyro_ok && r->v_meas_mps >= 0.25f &&
                            r->pred_k_gyro * r->pred_k_ring > 0.0f &&
                            fabsf(r->pred_k_gyro) >= 0.80f * fabsf(r->pred_k_ring))
                        {
                            r->pred_k_ring += 0.15f * (r->pred_k_gyro - r->pred_k_ring);
                        }
                    }
                }
            }
            else if (new_frame && r->vis_fs_state == 2U)
            {
                r->vis_fs_recovery_frames = 0U;
                if (road && obs_fresh_rx && !r->vis_fs_hint_used)
                {
                    r->vis_fs_hint_curve = limit(o->curvature_inv_m, curve_limit_inv_m(r));
                    r->vis_fs_hint_ms = now;
                    if (r->vis_fs_recover_stage >= 4U)
                    {
                        r->vis_fs_recover_stage = 0U;
                    }
                }
            }
        }
        if (new_frame && o->element == VISION_ELEMENT_RING)
        {
            uint8_t was_armed = r->ring_fs_armed;
            r->ring_active = 1U;
            r->ring_out_hold_active = 0U; /* 重新进入环岛/环内期间不施加出环加速限制 */
            r->last_ring_ms = now;
            if (obs_fresh_rx && measured_road && (o->valid_mask & VISION_DISTANCE_VALID) &&
                o->distance_m > 0.0f && !r->entry_confirmed)
                r->entry_braking = 1U;
            /* Ring + 有效距离 0 表示已到转入点。仅新的实测曲率可启动监测。 */
            if (!r->entry_watch && !r->entry_confirmed && r->phase == TRACK_SEGMENT_TRACK &&
                obs_fresh_rx && measured_road && !pure_stanley &&
                (o->valid_mask & VISION_DISTANCE_VALID) && o->distance_m == 0.0f &&
                fabsf(o->curvature_inv_m) >= 0.65f && (r->entry_braking || ds >= TRACK_ENTRY_FAST_MPS * dt))
            {
                r->entry_watch = 1U;
                r->entry_start_yaw = r->yaw;
                r->entry_travel_m = 0.0f;
                r->entry_k = o->curvature_inv_m;
            }
            r->ring_fs_armed = 1U;
            if (!was_armed)
            {
                float anchor_d = r->anchor_valid ? r->anchor_dist : r->distance;
                r->ring_fs_recovery_frames = 0U;
                r->ring_entry_yaw = r->yaw;
                r->ring_accum_yaw = 0.0f;
                r->ring_yaw_valid = 1U;
                r->pred_k_ring = 0.0f;
                r->ring_last_measured_ms = measured_road ? sample_ms : (r->have_curve ? r->last_road_ms : sample_ms);
                r->ring_last_measured_odom = measured_road ? anchor_d : r->distance;
                r->ring_last_valid_cmd_ms = (road && obs_fresh_rx) ? now : (r->have_curve ? r->last_curve_ms : now);
                r->ring_last_valid_cmd_odom = (road && obs_fresh_rx) ? r->distance : r->distance;
            }
            /* 环岛 BEGIN 等待/封口阶段，视觉可能按策略暂不发曲率，但仍在实测下发
             * Ring(+距离)。这属于“视觉在线、元素已确认”，不是盲走；若它继续消耗
             * 260 ms 盲行预算，车会在还没开始转向前就骤停。新鲜 Ring 帧刷新盲行
             * 时钟，实测曲率预算仍由 700 ms / 0.60 m 的估计上限约束。 */
            if (obs_fresh_rx && r->ring_failsafe < 2U)
            {
                r->ring_last_valid_cmd_ms = now;
                r->ring_last_valid_cmd_odom = r->distance;
            }
        }
        if (new_frame && r->ring_fs_armed)
        {
            float anchor_d = r->anchor_valid ? r->anchor_dist : r->distance;
            if (measured_road && obs_fresh_rx)
            {
                if ((r->ring_active || o->element == VISION_ELEMENT_RING) &&
                    fabsf(o->curvature_inv_m) >= 0.35f)
                {
                    r->ring_last_turn_sign = (o->curvature_inv_m > 0.0f) ? 1 : -1;
                }
                r->ring_last_measured_ms = sample_ms;
                r->ring_last_measured_odom = anchor_d;
                r->ring_last_valid_cmd_ms = now;
                r->ring_last_valid_cmd_odom = r->distance;
                if (r->ring_failsafe == 2U)
                {
                    if (r->ring_fs_recovery_frames < 0xFFU) r->ring_fs_recovery_frames++;
                    if (r->ring_fs_recovery_frames >= TRACK_RING_FS_RECOVERY_FRAMES)
                    {
                        r->ring_failsafe = 0U;
                        r->ring_fs_recovery_frames = 0U;
                        r->ring_fs_recover_stage = 0U;
                        r->ring_fs_stop_ms = 0U;
                        r->ring_fs_recover_ms = 0U;
                        r->ring_fs_hint_ms = 0U;
                        r->ring_fs_hint_used = 0U;
                        r->vis_pred_active = 0U;
                        r->vis_pred_mode = 0U;
                        r->straight_m = 0.0f;
                        /* 刹停后重新见到实测双边线：直接给 0.24 m/s 起步初速跨过 0.12 m/s 陀螺闭环死区，
                         * 并开启 450 ms 强转向对齐窗口，杜绝起步只微摆头随后斜冲出赛道！ */
                        if (r->speed_cmd < TRACK_RECOVER_LAUNCH_V_MPS)
                        {
                            r->speed_cmd = TRACK_RECOVER_LAUNCH_V_MPS;
                            r->speed_ramp_init = 1U;
                        }
                        r->recover_boost_until_ms = now + TRACK_RECOVER_BOOST_MS;
                        if (o->element != VISION_ELEMENT_RING && !r->ring_active)
                        {
                            r->ring_fs_armed = 0U;
                            r->ring_yaw_valid = 0U;
                            r->ring_accum_yaw = 0.0f;
                            r->pred_k_ring = 0.0f;
                        }
                    }
                }
                else
                {
                    r->ring_failsafe = 0U;
                    r->ring_fs_recover_stage = 0U;
                    r->ring_fs_stop_ms = 0U;
                    r->ring_fs_recover_ms = 0U;
                    r->ring_fs_hint_ms = 0U;
                    r->ring_fs_hint_used = 0U;
                    if (o->element != VISION_ELEMENT_RING && !r->ring_active)
                    {
                        if (r->ring_fs_recovery_frames < 0xFFU) r->ring_fs_recovery_frames++;
                        if (r->ring_fs_recovery_frames >= TRACK_RING_FS_RECOVERY_FRAMES)
                        {
                            r->ring_fs_armed = 0U;
                            r->ring_fs_recovery_frames = 0U;
                            r->ring_yaw_valid = 0U;
                            r->ring_accum_yaw = 0.0f;
                            r->pred_k_ring = 0.0f;
                        }
                    }
                    else
                    {
                        r->ring_fs_recovery_frames = 0U;
                    }
                }
            }
            else
            {
                /* 估计包或无效包均不得刷新实测时钟/里程，也不得累加恢复计数。 */
                r->ring_fs_recovery_frames = 0U;
                if (road && obs_fresh_rx)
                {
                    if (r->ring_failsafe < 2U)
                    {
                        r->ring_last_valid_cmd_ms = now;
                        r->ring_last_valid_cmd_odom = r->distance;
                    }
                    else if (!r->ring_fs_hint_used)
                    {
                        /* 失效停车后收到新鲜估计方向（如 DRIFT_RECOVER/单边/SE(2)预测）：
                         * 仅允许唤醒一次受控强转向回正，杜绝坏估计帧触发无限循环前爬！ */
                        r->ring_fs_hint_curve = limit(o->curvature_inv_m, curve_limit_inv_m(r));
                        r->ring_fs_hint_ms = now;
                        if (r->ring_fs_recover_stage >= 4U)
                        {
                            r->ring_fs_recover_stage = 0U;
                        }
                    }
                }
            }
        }
        /* 使用拍摄时刻的车体航向，减去车头相对赛道的夹角。只有近期直道帧可建立基准。 */
        if (new_frame && r->phase == TRACK_SEGMENT_TRACK && measured_road)
        {
            if (o->element == VISION_ELEMENT_NONE && !r->ring_active &&
                (o->valid_mask & VISION_HEADING_VALID) && isfinite(o->heading_rad) &&
                fabsf(o->heading_rad) <= TRACK_GAP_ROAD_HEADING_MAX &&
                fabsf(r->last_measured_curve) < TRACK_GAP_STRAIGHT_CURVE_MAX &&
                (!gyro_ok || !isfinite(gyro) || fabsf(gyro) < TRACK_GAP_MAX_ENTRY_GYRO))
            {
                const float road_yaw = r->anchor_yaw - o->heading_rad;
                if (r->gap_road_samples == 0U || now - r->gap_road_ms > TRACK_GAP_CONFIRM_TIMEOUT_MS ||
                    fabsf(road_yaw - r->gap_road_yaw) > 0.10f)
                {
                    r->gap_road_yaw = road_yaw;
                    r->gap_road_samples = 1U;
                }
                else
                {
                    r->gap_road_yaw += 0.5f * (road_yaw - r->gap_road_yaw);
                    r->gap_road_samples = 2U;
                }
                r->gap_road_ms = now;
            }
            else r->gap_road_samples = 0U;
        }
        /* GAP 段：出口角点扫线同时给出出口横边法向航向（HeadingValid，实测帧）时，
         * 实时刷新引导轴向供 gyro 航向纠偏使用，且不依赖复合导航开关。 */
        if (new_frame && r->phase == TRACK_SEGMENT_GAP && measured_road &&
            (o->valid_mask & VISION_HEADING_VALID) &&
            !(o->valid_mask & VISION_CURVATURE_ESTIMATED) &&
            o->confidence >= 0.35f && isfinite(o->heading_rad) &&
            fabsf(o->heading_rad) <= 1.30f)
        {
            anchor_from_history(r, o->processing_age_ms);
            const float road_yaw = r->anchor_yaw - o->heading_rad;
            if (isfinite(road_yaw) && fabsf(road_yaw - r->yaw) <= 1.35f)
            {
                r->gap_guide_yaw = road_yaw;
                r->gap_guide_valid = 1U;
            }
        }
        if (new_frame && r->held_element != 0U && o->element != r->held_element)
        {
            float rearm_m = (r->held_element == VISION_ELEMENT_RED)
                          ? TRACK_RED_REARM_DIST_M : TRACK_OBS_REARM_DIST_M;
            if (r->distance - r->last_action > rearm_m)
            {
                r->held_element = 0U;
            }
        }
    }

    r->degraded = 0U;
    if (r->ring_active && (uint32_t)(now - r->last_ring_ms) > TRACK_RING_HOLD_MS)
    {
        const uint8_t was_ring_active = r->ring_active;
        r->ring_active = 0U;
        r->entry_confirmed = 0U;
        r->entry_braking = 0U;
        if (was_ring_active && r->phase == TRACK_SEGMENT_TRACK)
        {
            begin_ring_out_hold(r, now);
        }
    }

    /* ---- 斑马线信号确认、视觉过线计圈与低速窗口保持 ---- */
    if (r->phase == TRACK_SEGMENT_TRACK && o && new_frame)
    {
        const int sudoku_in_capture_z = sudoku_is_capturing(r);
        int zebra_el = (o->element == VISION_ELEMENT_ZEBRA ||
                        o->element == VISION_ELEMENT_FINISH);
        int zebra_dist_ok = !(o->valid_mask & VISION_DISTANCE_VALID) ||
                            o->distance_m <= TRACK_ZEBRA_TRIGGER_DIST_M;
        int zebra_hit = !sudoku_in_capture_z && zebra_el &&
                        o->confidence >= TRACK_ZEBRA_MIN_CONF && zebra_dist_ok;

        if (zebra_hit)
        {
            if ((uint32_t)(now - r->last_zebra_ms) > TRACK_ZEBRA_CONFIRM_TIMEOUT_MS)
            {
                r->zebra_frames = 0U;
            }
            r->last_zebra_ms = now;
            if (r->zebra_frames < 0xFFU) r->zebra_frames++;
            if (r->zebra_frames >= TRACK_ZEBRA_CONFIRM_FRAMES)
            {
                int cooldown_ok = (r->zebra_cross_count == 0U ||
                                   (r->distance - r->zebra_cross_odom) >= TRACK_ZEBRA_CROSS_COOLDOWN_M);
                r->zebra_active = 1U;
                r->zebra_last_dist = r->distance;
                r->zebra_last_active_ms = now;
                /* 首次确认即锁存车体到斑马线最前端（远边）的距离与世界里程坐标；
                 * 仅在斑马线仍完整处于视野中距（0.32..1.35 m）时做温和融合精修，
                 * 近距裁切（<0.32 m）或进入车底盲区后锁定目标里程不再覆盖，由 200Hz 编码器精准过线！ */
                if (cooldown_ok)
                {
                    if (o->valid_mask & VISION_DISTANCE_VALID)
                    {
                        uint32_t rx_age_ms = 0U;
                        if (o->received_ms != 0U)
                        {
                            uint32_t dt_rx = (uint32_t)(now - o->received_ms);
                            if (dt_rx <= VIS_MAX_AGE_MS) rx_age_ms = dt_rx;
                        }
                        const float lag_s = fminf(0.250f,
                            ((float)o->processing_age_ms +
                             (float)rx_age_ms +
                             (float)active_nav_params(r)->vision_lag_ms) * 0.001f);
                        const float lag_m = fmaxf(0.0f, r->v_meas_mps) * lag_s;
                        const float obs_odom = r->distance - lag_m;
                        const float new_far_odom = obs_odom + o->distance_m;
                        if (!r->zebra_seen_valid)
                        {
                            r->zebra_seen_odom = obs_odom;
                            r->zebra_seen_far_m = o->distance_m;
                            r->zebra_seen_valid = 1U;
                        }
                        else if (o->distance_m >= TRACK_ZEBRA_REFINE_MIN_M &&
                                 o->distance_m <= TRACK_ZEBRA_REFINE_MAX_M)
                        {
                            const float old_far_odom = r->zebra_seen_odom + r->zebra_seen_far_m;
                            if (fabsf(new_far_odom - old_far_odom) <= 0.45f)
                            {
                                const float fused_far_odom = 0.65f * old_far_odom + 0.35f * new_far_odom;
                                r->zebra_seen_odom = obs_odom;
                                r->zebra_seen_far_m = fmaxf(0.0f, fused_far_odom - obs_odom);
                            }
                        }
                    }
                    else if (!r->zebra_seen_valid)
                    {
                        r->zebra_seen_odom = r->distance;
                        r->zebra_seen_far_m = TRACK_ZEBRA_DEFAULT_FAR_M;
                        r->zebra_seen_valid = 1U;
                    }
                }
            }
        }
        else if (r->zebra_frames > 0U)
        {
            /* 漏桶递减：抗斑马线横条反光造成的单帧闪烁，连续非斑马线帧再退零。 */
            r->zebra_frames--;
        }
    }

    /* ---- 第二圈数独寻板 (5 s) 与乱序任意块必识 + 无解清空回物理第 1 块重扫状态机 ---- */
#if TRACK_SUDOKU_ZONE_ENABLE
    if (r->phase == TRACK_SEGMENT_TRACK)
    {
        /* 持续锚定数独区赛道世界航向：优先使用双边线实测航向误差反推，缺失时用直道实测航向平滑跟踪。 */
        if (!sudoku_is_reversing(r))
        {
            if (o && new_frame && (o->valid_mask & VISION_HEADING_VALID) &&
                !(o->valid_mask & VISION_CURVATURE_ESTIMATED) &&
                o->confidence >= 0.35f && fabsf(o->heading_rad) <= 0.35f)
            {
                float road_yaw_obs = r->yaw - o->heading_rad;
                if (!r->sudoku_road_yaw_valid)
                {
                    r->sudoku_road_yaw = road_yaw_obs;
                    r->sudoku_road_yaw_valid = 1U;
                }
                else
                {
                    r->sudoku_road_yaw += 0.25f * (road_yaw_obs - r->sudoku_road_yaw);
                }
            }
            else if (measured_road && fabsf(r->last_measured_curve) < 0.35f &&
                     (!gyro_ok || !isfinite(gyro) || fabsf(gyro) < 0.40f))
            {
                if (!r->sudoku_road_yaw_valid)
                {
                    r->sudoku_road_yaw = r->yaw;
                    r->sudoku_road_yaw_valid = 1U;
                }
                else
                {
                    r->sudoku_road_yaw += 0.10f * (r->yaw - r->sudoku_road_yaw);
                }
            }
        }

        if (r->lap >= TRACK_SUDOKU_LAP_MIN)
        {
            uint8_t tile_mask = (uint8_t)(r->sudoku_tile_mask & 0x0FU);
            uint8_t newly_confirmed = (uint8_t)(tile_mask & (uint8_t)(~r->sudoku_prev_tile_mask));
            uint8_t pending = sudoku_next_pending(tile_mask);
            int all_tiles = (pending >= 4U);
            int solve_ok = (r->sudoku_solve_state == (uint8_t)TRACK_SUDOKU_SOLVE_OK);
            int solve_failed = (r->sudoku_solve_state == (uint8_t)TRACK_SUDOKU_SOLVE_FAILED);
            int tag_hit = (o && new_frame &&
                           o->element == VISION_ELEMENT_TAG &&
                           o->tag_id <= 7U &&
                           (!(o->valid_mask & VISION_DISTANCE_VALID) ||
                            o->distance_m <= TRACK_SUDOKU_TRIGGER_DIST_M));
            uint8_t tag_tile = tag_hit ? (uint8_t)(o->tag_id / 2U) : 0xFFU;
            int has_tag_dist = tag_hit && ((o->valid_mask & VISION_DISTANCE_VALID) != 0U);
            int is_far_tag = tag_hit && ((o->tag_id & 1U) == 0U);
            int rev_zebra_seen = (o && new_frame &&
                                  (o->element == VISION_ELEMENT_ZEBRA ||
                                   o->element == VISION_ELEMENT_FINISH) &&
                                  o->confidence >= TRACK_ZEBRA_MIN_CONF &&
                                  (!(o->valid_mask & VISION_DISTANCE_VALID) ||
                                   o->distance_m <= TRACK_ZEBRA_TRIGGER_DIST_M));

            /* 持续记录物理排最前的第 1 块数独真实地面坐标（完全不依赖 Tag 0/1 编号）：
             * 只要看到任意数独 Tag，就折算该板前缘里程 near_edge_odom 取全局最小值。 */
            if (tag_hit && tag_tile < 4U)
            {
                float tag_d = has_tag_dist ? o->distance_m : TRACK_SUDOKU_DEFAULT_TAG_DIST_M;
                float near_d = fmaxf(0.0f, tag_d - (is_far_tag ? TRACK_SUDOKU_BOARD_SPAN_M : 0.0f));
                float near_edge_odom = r->distance + near_d;
                if (!r->sudoku_first_board_valid || near_edge_odom < r->sudoku_first_board_odom)
                {
                    r->sudoku_first_board_odom = near_edge_odom;
                    r->sudoku_first_tile_id = tag_tile;
                    r->sudoku_first_board_valid = 1U;
                }
            }

            /* 严格完成门禁：必须 4 块全部收齐且唯一解算通过，才允许保持/进入 DONE！ */
            if (r->sudoku_stage == TRACK_SUDOKU_DONE && !(all_tiles && solve_ok))
            {
                r->sudoku_stage = TRACK_SUDOKU_OFF;
            }

            if (solve_failed)
            {
                /* 4 块已收齐但无解/冲突/多解：双端清空 + 低速倒回物理第 1 块正前方从头重扫！ */
                if (r->sudoku_stage == TRACK_SUDOKU_OFF)
                {
                    r->sudoku_zone_entry_odom = r->distance;
                    r->sudoku_zone_entry_ms = now;
                    r->sudoku_floor_odom = fminf(r->lap2_start_m - TRACK_SUDOKU_FLOOR_MARGIN_M,
                                                 r->distance - TRACK_SUDOKU_FLOOR_MARGIN_M);
                }
                sudoku_start_rewind(r, now);
                tile_mask = 0U;
                newly_confirmed = 0U;
                pending = 0U;
                all_tiles = 0;
            }
            else if (r->sudoku_stage != TRACK_SUDOKU_OFF && r->sudoku_stage != TRACK_SUDOKU_DONE)
            {
                if (all_tiles && solve_ok)
                {
                    r->sudoku_stage = TRACK_SUDOKU_DONE;
                    r->sudoku_zone_active = 0U;
                    r->sudoku_target_tile = 4U;
                }
                else if (r->sudoku_stage != TRACK_SUDOKU_REWIND)
                {
                    r->sudoku_target_tile = pending;
                    if (r->sudoku_stage != TRACK_SUDOKU_SEARCH && newly_confirmed != 0U)
                    {
                        /* 任意乱序新块刚确认：刷新前进无板 0.5 m 里程基准；
                         * 若正在倒车短停 0.6 s 中把该漏块拍清，立刻提前结束短停继续推进。 */
                        r->sudoku_target_seen_ms = now;
                        r->sudoku_progress_odom = r->distance;
                        if (r->sudoku_stage == TRACK_SUDOKU_DWELL && !all_tiles)
                        {
                            r->sudoku_dwell_end_ms = (now != 0U) ? now : 1U;
                            r->sudoku_stage = r->sudoku_dwell_from_rev
                                            ? TRACK_SUDOKU_REVERSE : TRACK_SUDOKU_FWD;
                            r->sudoku_stage_ms = now;
                        }
                    }
                }
            }

            if (r->sudoku_stage == TRACK_SUDOKU_OFF)
            {
                /* 乱序任意块触发：无论看到哪一块/第几块数独，立即进入低速前进识别（不先倒车）！ */
                if (!(all_tiles && solve_ok) && (tag_hit || tile_mask != 0U))
                {
                    r->sudoku_zone_active = 1U;
                    r->sudoku_zone_entry_odom = r->distance;
                    r->sudoku_zone_entry_ms = now;
                    r->sudoku_target_tile = pending;
                    r->sudoku_skip_mask = 0U;
                    r->sudoku_retries = 0U;
                    r->sudoku_target_seen = tag_hit ? 1U : 0U;
                    r->sudoku_target_seen_ms = now;
                    r->sudoku_dwell_end_ms = 0U;
                    r->sudoku_progress_odom = r->distance;
                    r->sudoku_floor_odom = fminf(r->lap2_start_m - TRACK_SUDOKU_FLOOR_MARGIN_M,
                                                 r->distance - TRACK_SUDOKU_FLOOR_MARGIN_M);
                    if (!r->sudoku_road_yaw_valid)
                    {
                        r->sudoku_road_yaw = r->yaw;
                        r->sudoku_road_yaw_valid = 1U;
                    }
                    r->sudoku_stage = TRACK_SUDOKU_FWD;
                    r->sudoku_stage_ms = now;
                }
            }
            else if (r->sudoku_stage == TRACK_SUDOKU_SEARCH)
            {
                r->sudoku_zone_active = 1U;
                if (!r->sudoku_entry_back_done)
                {
                    /* 首次进入数独区域：先按菜单可调距离（数独初退距离）后退，再向前搜索/识别。 */
                    r->sudoku_entry_back_done = 1U;
                    const float back_m = active_sudoku_entry_back_m(r);
                    if (back_m > 0.01f)
                    {
                        r->sudoku_rev_start_odom = r->distance;
                        r->sudoku_entry_back_target_odom = r->distance - back_m;
                        if (r->sudoku_entry_back_target_odom - 0.05f < r->sudoku_floor_odom)
                            r->sudoku_floor_odom = r->sudoku_entry_back_target_odom - 0.05f;
                        r->sudoku_stage = TRACK_SUDOKU_ENTRY_BACK;
                        r->sudoku_stage_ms = now;
                    }
                }
                if (r->sudoku_stage == TRACK_SUDOKU_SEARCH)
                {
                    if (tag_hit || tile_mask != 0U)
                    {
                        /* 5 s 低速寻板窗内见到任意数独（不限顺序）-> 立即切低速前进识别。 */
                        r->sudoku_zone_entry_ms = now;
                        r->sudoku_target_tile = pending;
                        r->sudoku_skip_mask = 0U;
                        r->sudoku_retries = 0U;
                        r->sudoku_target_seen = tag_hit ? 1U : 0U;
                        r->sudoku_target_seen_ms = now;
                        r->sudoku_dwell_end_ms = 0U;
                        r->sudoku_progress_odom = r->distance;
                        r->sudoku_stage = TRACK_SUDOKU_FWD;
                        r->sudoku_stage_ms = now;
                    }
                    else if ((uint32_t)(now - r->sudoku_stage_ms) >= TRACK_SUDOKU_SEARCH_MS)
                    {
                        /* 5 s 低速窗口内未识别到数独：退出低速搜索恢复二圈巡航，后续见到任意数独仍立即进态。 */
                        r->sudoku_stage = TRACK_SUDOKU_OFF;
                        r->sudoku_zone_active = 0U;
                    }
                }
            }
            else if (r->sudoku_stage == TRACK_SUDOKU_ENTRY_BACK)
            {
                r->sudoku_zone_active = 1U;
                if (r->distance <= r->sudoku_entry_back_target_odom ||
                    (r->sudoku_rev_start_odom - r->distance) >= active_sudoku_entry_back_m(r) ||
                    (r->sudoku_rev_start_odom - r->distance) >= TRACK_SUDOKU_REV_MAX_M ||
                    r->distance <= r->sudoku_floor_odom ||
                    (uint32_t)(now - r->sudoku_stage_ms) >= TRACK_SUDOKU_REV_MAX_MS)
                {
                    /* 初始后退距离完成：从当前位置重新开始向前 5 s 低速寻板窗口。 */
                    r->sudoku_stage = TRACK_SUDOKU_SEARCH;
                    r->sudoku_stage_ms = now;
                    r->sudoku_target_seen = 0U;
                    r->sudoku_target_seen_ms = now;
                    r->sudoku_progress_odom = r->distance;
                }
            }
            else if (r->sudoku_stage == TRACK_SUDOKU_FWD)
            {
                r->sudoku_zone_active = 1U;
                if (tag_hit || newly_confirmed != 0U)
                {
                    /* 只要前方还能看到任意数独 Tag 或刚确认新块：刷新里程基线，继续低速往前扫！ */
                    r->sudoku_target_seen = 1U;
                    r->sudoku_target_seen_ms = now;
                    r->sudoku_progress_odom = r->distance;
                }
                else if (!all_tiles &&
                         (r->distance - r->sudoku_progress_odom) >= TRACK_SUDOKU_CLEAR_AHEAD_M)
                {
                    /* 识别不到数独且未满 4 块：不盲目后退，继续前进直到计里程超过 0.50 m 才开始倒退！ */
                    sudoku_start_reverse(r, now);
                }
            }
            else if (r->sudoku_stage == TRACK_SUDOKU_DWELL)
            {
                r->sudoku_zone_active = 1U;
                if (!all_tiles && (uint32_t)(now - r->sudoku_stage_ms) >= TRACK_SUDOKU_DWELL_MS)
                {
                    r->sudoku_dwell_end_ms = (now != 0U) ? now : 1U;
                    r->sudoku_stage = r->sudoku_dwell_from_rev ? TRACK_SUDOKU_REVERSE : TRACK_SUDOKU_FWD;
                    r->sudoku_stage_ms = now;
                }
            }
            else if (r->sudoku_stage == TRACK_SUDOKU_REVERSE)
            {
                r->sudoku_zone_active = 1U;
                if (all_tiles)
                {
                    /* 倒车过程中已凑齐第 4 块：原地刹稳等主循环完成唯一解校验（< 5 ms），
                     * 成功立刻退出，无解立刻转 REWIND 重扫。 */
                    r->sudoku_stage = TRACK_SUDOKU_DWELL;
                    r->sudoku_stage_ms = now;
                    r->sudoku_dwell_from_rev = 1U;
                }
                else if (rev_zebra_seen ||
                         (r->sudoku_rev_start_odom - r->distance) >= TRACK_SUDOKU_REV_MAX_M ||
                         r->distance <= r->sudoku_floor_odom ||
                         (uint32_t)(now - r->sudoku_stage_ms) >= TRACK_SUDOKU_REV_MAX_MS)
                {
                    /* 后退到看到斑马线（或到底界/超时兜底）：切回低速前进，重新顺路扫描。 */
                    r->sudoku_stage = TRACK_SUDOKU_FWD;
                    r->sudoku_stage_ms = now;
                    r->sudoku_target_seen = 0U;
                    r->sudoku_target_seen_ms = now;
                    r->sudoku_progress_odom = r->distance;
                    r->sudoku_dwell_end_ms = 0U;
                }
            }
            else if (r->sudoku_stage == TRACK_SUDOKU_REWIND)
            {
                r->sudoku_zone_active = 1U;
                if (rev_zebra_seen ||
                    (r->sudoku_rev_start_odom - r->distance) >= TRACK_SUDOKU_REV_MAX_M ||
                    r->distance <= r->sudoku_floor_odom ||
                    (uint32_t)(now - r->sudoku_stage_ms) >= TRACK_SUDOKU_REV_MAX_MS)
                {
                    /* 后退到看到斑马线（或到底界/超时兜底）：清空缓存并切回低速前进从头扫描。 */
                    r->sudoku_clear_req = 1U;
                    r->sudoku_tile_mask = 0U;
                    r->sudoku_prev_tile_mask = 0U;
                    r->sudoku_stage = TRACK_SUDOKU_FWD;
                    r->sudoku_stage_ms = now;
                    r->sudoku_target_seen = 0U;
                    r->sudoku_target_seen_ms = now;
                    r->sudoku_dwell_end_ms = 0U;
                    r->sudoku_progress_odom = r->distance;
                }
            }

            r->sudoku_prev_tile_mask = (r->sudoku_stage == TRACK_SUDOKU_REWIND) ? 0U : tile_mask;
        }
    }
#endif
    if (r->zebra_frames > 0U &&
        (uint32_t)(now - r->last_zebra_ms) > TRACK_ZEBRA_CONFIRM_TIMEOUT_MS)
    {
        r->zebra_frames = 0U;
    }
    if (r->zebra_active && !r->zebra_latched &&
        ((r->distance - r->zebra_last_dist) >= TRACK_ZEBRA_HOLD_DIST_M ||
         (uint32_t)(now - r->zebra_last_active_ms) >= TRACK_ZEBRA_HOLD_MS))
    {
        r->zebra_active = 0U;
    }

    /* ---- TRACK 段：多帧防抖识别黄/红路障与断路，切到 GAP / BYPASS / RED ---- */
    if (r->phase == TRACK_SEGMENT_TRACK)
    {
        along = (r->lap >= 2U) ? (r->distance - r->lap2_start_m) : r->distance;
        in_window = TRACK_GAP_ENTRY_M <= 0.0f || fabsf(along - TRACK_GAP_ENTRY_M) < 1.0f;

        /* 仅在超窗时清理路障确认计数，不在 5 ms 轮询空拍或单拍无帧时误清零。 */
        if ((r->yellow_frames > 0U || r->yellow_approach_frames > 0U) &&
            (uint32_t)(now - r->last_yellow_ms) > VIS_MAX_AGE_MS)
        {
            r->yellow_frames = 0U;
            r->yellow_approach_frames = 0U;
        }
        else if (r->yellow_approach_frames > 0U && ds > 0.0f)
        {
            /* 帧间 200 Hz 编码器距离递推：消除相机帧率与滤波带来的触发滞后。 */
            r->yellow_dist_m = fmaxf(0.0f, r->yellow_dist_m - ds);
        }
        if ((r->red_frames > 0U || r->red_approach_frames > 0U) &&
            (uint32_t)(now - r->last_red_ms) > VIS_MAX_AGE_MS)
        {
            r->red_frames = 0U;
            r->red_approach_frames = 0U;
        }
        else if (r->red_approach_frames > 0U && ds > 0.0f)
        {
            r->red_dist_m = fmaxf(0.0f, r->red_dist_m - ds);
        }

        if (o && new_frame)
        {
            int has_dist = (o->valid_mask & VISION_DISTANCE_VALID) != 0U;
            int obs_conf_ok = has_dist ? (o->confidence >= TRACK_OBS_MIN_CONF)
                                       : (o->confidence >= TRACK_OBS_NODIST_MIN_CONF);
            int yellow_seen = (o->element == VISION_ELEMENT_YELLOW) &&
                              (o->element != r->held_element) && obs_conf_ok &&
                              (!has_dist || o->distance_m <= TRACK_YELLOW_APPROACH_DIST_M);
            int red_seen = (r->lap >= 2U) && (o->element == VISION_ELEMENT_RED) &&
                           (o->element != r->held_element) && obs_conf_ok &&
                           (!has_dist || o->distance_m <= TRACK_RED_APPROACH_DIST_M);

            if (yellow_seen)
            {
                if ((uint32_t)(now - r->last_yellow_ms) > VIS_MAX_AGE_MS)
                {
                    r->yellow_frames = 0U;
                    r->yellow_approach_frames = 0U;
                }
                r->last_yellow_ms = now;
                if (has_dist)
                {
                    /* 逼近方向零滞后直跟，远跳噪声平滑抑制。 */
                    r->yellow_dist_m = (r->yellow_approach_frames == 0U ||
                                        o->distance_m <= r->yellow_dist_m)
                                     ? o->distance_m
                                     : (0.5f * o->distance_m + 0.5f * r->yellow_dist_m);
                }
                else
                {
                    r->yellow_dist_m = TRACK_YELLOW_DEFAULT_DIST_M;
                }
                if (r->yellow_approach_frames < 0xFFU) r->yellow_approach_frames++;
                if (!has_dist || r->yellow_dist_m <= TRACK_YELLOW_TRIGGER_DIST_M)
                {
                    if (r->yellow_frames < 0xFFU) r->yellow_frames++;
                }
                else
                {
                    r->yellow_frames = 0U;
                }
            }
            else
            {
                r->yellow_frames = 0U;
                r->yellow_approach_frames = 0U;
            }

            if (red_seen)
            {
                if ((uint32_t)(now - r->last_red_ms) > VIS_MAX_AGE_MS)
                {
                    r->red_frames = 0U;
                    r->red_approach_frames = 0U;
                }
                r->last_red_ms = now;
                if (has_dist)
                {
                    r->red_dist_m = (r->red_approach_frames == 0U ||
                                     o->distance_m <= r->red_dist_m)
                                  ? o->distance_m
                                  : (0.5f * o->distance_m + 0.5f * r->red_dist_m);
                }
                else
                {
                    r->red_dist_m = 0.0f;
                }
                if (r->red_approach_frames < 0xFFU) r->red_approach_frames++;
                if (r->red_frames < 0xFFU) r->red_frames++;
            }
            else
            {
                r->red_frames = 0U;
                r->red_approach_frames = 0U;
            }
        }

        if (r->gap_frames > 0U &&
            (uint32_t)(now - r->last_gap_ms) > TRACK_GAP_CONFIRM_TIMEOUT_MS)
        {
            r->gap_frames = 0U;
        }
        if (o && new_frame)
        {
            const unsigned pose_bits = VISION_HEADING_VALID | VISION_LATERAL_VALID | VISION_DISTANCE_VALID;
            const int sudoku_in_capture = sudoku_is_capturing(r);
            if (in_window && !road && !r->ring_active && !r->ring_fs_armed && !r->zebra_active &&
                !sudoku_in_capture &&
                r->distance - r->last_gap > TRACK_LAP_M * 0.75f &&
                o->element == VISION_ELEMENT_GAP && o->valid_mask == pose_bits &&
                o->confidence >= 0.8f && fabsf(o->heading_rad) <= 1.18f &&
                fabsf(o->lateral_m) <= 0.34f && o->distance_m >= 0.09f && o->distance_m <= 0.65f)
            {
                anchor_from_history(r, o->processing_age_ms);
                const float axis = r->anchor_yaw - o->heading_rad;
                const float lag = r->distance - r->anchor_dist;
                const float mid = o->heading_rad + 0.5f * (r->yaw - r->anchor_yaw);
                const float x = -o->distance_m + lag * cosf(mid);
                const float y = o->lateral_m + lag * sinf(mid);
                const int matches = r->gap_edge_samples && fabsf(axis - r->gap_axis_yaw) < 0.12f &&
                    fabsf(x - r->gap_along_m) < 0.08f && fabsf(y - r->gap_left_m) < 0.065f;
                r->gap_edge_samples = matches ? 2U : 1U;
                r->gap_edge_ms = now;
                r->gap_axis_yaw = axis;
                r->gap_along_m = x;
                r->gap_left_m = y;
                r->anchor_valid = 0U;
            }
            else if (o->element != VISION_ELEMENT_GAP ||
                     (uint32_t)(now - r->gap_edge_ms) > TRACK_GAP_EDGE_AXIS_AGE_MS)
            {
                /* 紧随端面测量之后立即进入纯蓝 GAP_BLIND 时保留单帧端面真实直道轴向（最多 350 ms），
                 * 让后续进 GAP 能直接对齐断路真实法向而不是锁死斜入时的歪车头！ */
                r->gap_edge_samples = 0U;
            }
            int gap_straight_ok = (!r->have_curve || fabsf(r->last_curve) < TRACK_GAP_MAX_ENTRY_CURVE) &&
                                  (!gyro_ok || !isfinite(gyro) || fabsf(gyro) < TRACK_GAP_MAX_ENTRY_GYRO);
            int gap_seen = !road && !r->zebra_active && !r->ring_active && !r->ring_fs_armed &&
                           !sudoku_in_capture &&
                           o->element == VISION_ELEMENT_GAP && gap_straight_ok;
            if (gap_seen)
            {
                if ((uint32_t)(now - r->last_gap_ms) > TRACK_GAP_CONFIRM_TIMEOUT_MS)
                {
                    r->gap_frames = 0U;
                }
                r->last_gap_ms = now;
                if (r->gap_frames < 0xFFU) r->gap_frames++;
            }
            else
            {
                r->gap_frames = 0U;
            }
        }

        const int gap_eligible = in_window && r->distance - r->last_gap > TRACK_LAP_M * 0.75f &&
            (TRACK_GAP_ENTRY_M > 0.0f || r->straight_m >= TRACK_GAP_MIN_STRAIGHT_M);
        gap_align = gap_eligible && !road && r->gap_frames > 0U && r->gap_road_samples >= 2U &&
            now - r->gap_road_ms <= TRACK_GAP_CONFIRM_TIMEOUT_MS &&
            fabsf(r->gap_road_yaw - r->yaw) <= TRACK_GAP_ROAD_HEADING_MAX;
        if (r->gap_edge_samples >= 2U || (r->gap_frames >= TRACK_GAP_CONFIRM_FRAMES && gap_eligible))
        {
            const uint8_t edge_samples = r->gap_edge_samples;
            const uint32_t edge_age = (now >= r->gap_edge_ms) ? (now - r->gap_edge_ms) : 0U;
            enter(r, TRACK_SEGMENT_GAP, now);
            if (edge_samples >= 2U)
            {
                r->entry_yaw = r->gap_axis_yaw;
            }
            else
            {
                /* 斜入断路：不能把入弯瞬间的歪车头锁成 GAP 参考航向。
                 * 优先用单帧高置信端面轴向，其次用近期直道采样到的道路轴向，
                 * 让 GAP 段的 -3.5*(yaw-entry_yaw) 把车头拉回道路方向。
                 * 单帧端面轴向保留给 GAP 段继续使用（≥2 帧才切端面直线跟踪）。 */
                const int edge_axis_ok = edge_samples == 1U &&
                    edge_age <= TRACK_GAP_EDGE_AXIS_AGE_MS &&
                    isfinite(r->gap_axis_yaw) &&
                    fabsf(r->gap_axis_yaw - r->yaw) <= TRACK_GAP_EDGE_AXIS_MAX_RAD;
                const int road_axis_ok = r->gap_road_samples >= 2U &&
                    (uint32_t)(now - r->gap_road_ms) <= TRACK_GAP_AXIS_HOLD_MS &&
                    fabsf(r->gap_road_yaw - r->yaw) <= TRACK_GAP_ROAD_HEADING_MAX;
                if (edge_axis_ok) r->entry_yaw = r->gap_axis_yaw;
                else if (gap_align || road_axis_ok) r->entry_yaw = r->gap_road_yaw;
                else r->entry_yaw = r->yaw;
            }
            r->gap_guide_yaw = r->entry_yaw;
            r->gap_guide_valid = 1U;
            r->gap_road_samples = 0U;
            r->last_gap = r->distance;
        }
#if TRACK_YELLOW_BYPASS_ENABLE
        else if (!sudoku_is_capturing(r) &&
                 r->yellow_frames >= TRACK_YELLOW_CONFIRM_FRAMES)
        {
            float obs_d = fmaxf(0.25f, fminf(r->yellow_dist_m, 1.00f));
            /* 弯道上的黄障也必须触发：轨迹改为道路系 (s, l(s)) 偏移 + 道路曲率
             * 前馈 + LQR 闭环，不再要求预先拉直入直道，也不锁死直行航向。 */
            float init_lat = 0.0f, init_hdg = 0.0f;
            if (r->est_pose_valid && isfinite(r->est_lateral_m) && isfinite(r->est_heading_rad))
            {
                init_lat = limit(r->est_lateral_m, 1.0f);
                init_hdg = limit(r->est_heading_rad, 1.57f);
            }
            enter(r, TRACK_SEGMENT_BYPASS, now);
            r->entry_yaw = r->yaw;
            r->offset = 0.0f;
            r->obstacle_m = obs_d;
            r->goal_m = obs_d + TRACK_BYPASS_AFTER_M;
            r->bypass_stage = TRACK_BYPASS_OUT;
            r->bypass_s_m = 0.0f;
            r->bypass_lat_m = init_lat;
            r->bypass_hdg_rad = init_hdg;
            r->bypass_road_yaw = r->yaw - init_hdg;
            r->yellow_frames = 0U;
            r->yellow_approach_frames = 0U;
            r->held_element = VISION_ELEMENT_YELLOW;
            r->last_action = r->distance;
        }
#endif
        else if (!sudoku_is_capturing(r) &&
                 r->lap >= 2U && r->red_frames >= TRACK_RED_CONFIRM_FRAMES &&
                 r->red_dist_m <= TRACK_RED_STOP_DIST_M)
        {
            enter(r, TRACK_SEGMENT_RED, now);
            r->timing_stop = 0U;
            r->red_frames = 0U;
            r->red_approach_frames = 0U;
            r->held_element = VISION_ELEMENT_RED;
            r->last_action = r->distance;
        }
    }

    s = r->distance - r->entry;

#if TRACK_CURVE_LOST_DECAY_MS > 0 || TRACK_ESTIMATED_CURVE_MAX_MS > 0
    /* 曲率长期失效兜底：按设定超时平滑回零；均为 0 时保持原有曲率运行。 */
    if (r->phase == TRACK_SEGMENT_TRACK && !measured_road && r->have_curve)
    {
        int expired = 0;
#if TRACK_CURVE_LOST_DECAY_MS > 0
        if ((uint32_t)(now - r->last_curve_ms) >= TRACK_CURVE_LOST_DECAY_MS) expired = 1;
#endif
#if TRACK_ESTIMATED_CURVE_MAX_MS > 0
        if ((uint32_t)(now - r->last_road_ms) >= TRACK_ESTIMATED_CURVE_MAX_MS) expired = 1;
#endif
        if (expired)
        {
            const float step = TRACK_CURVE_LOST_DECAY_INV_M_S * dt;
            curve_lost = 1;
            if (r->last_curve > step) r->last_curve -= step;
            else if (r->last_curve < -step) r->last_curve += step;
            else r->last_curve = 0.0f;
        }
    }
#endif

    /* 曲率直通（只做安全硬限幅，零滤波相位滞后）；
     * 若视觉丢失（!road，包括丢线或香橙派卡顿 >200 ms）且未锁入 failsafe=2，
     * 启动 200 Hz 陀螺仪 + 里程计前瞻轨迹预测（环岛圆弧/出环切线 + 急弯/S 弯回旋线 + 航向锁），
     * 替代旧版“丢失 200 ms 放弃锚点开环盲跑”与“260 ms 直接刹停摆烂”。 */
    if (road)
    {
        r->vis_pred_active = 0U;
        r->vis_pred_mode = 0U;
        r->vis_pred_turn_accum = 0.0f;
        r->curve_target = r->have_curve ? limit(r->last_curve, curve_limit_inv_m(r)) : 0.0f;
        r->curve_cmd = r->curve_target;
    }
    else if (r->phase == TRACK_SEGMENT_TRACK && !pure_stanley && r->have_curve &&
             r->ring_failsafe < 2U && r->vis_fs_state < 2U &&
             !gap_align && r->gap_edge_samples == 0U &&
             !(o && o->element == VISION_ELEMENT_GAP) &&
             r->sudoku_stage != TRACK_SUDOKU_DWELL && !sudoku_is_reversing(r) &&
             (r->vis_pred_active || o != NULL ||
              (uint32_t)(now - r->last_curve_ms) >= TRACK_PRED_ENGAGE_MS))
    {
        float pred_ds, k_pred;
        if (!r->vis_pred_active)
        {
            float k_hist_clean = clean_preloss_curve(r);
            r->vis_pred_active = 1U;
            r->vis_pred_start_ms = now;
            r->vis_pred_start_dist = r->distance;
            r->vis_pred_turn_accum = 0.0f;
            /* 直接以进入盲区瞬间的实测陀螺航向为基准，杜绝旧锚点回拉导致航向锁反向抵消转弯。 */
            r->vis_pred_ref_yaw = r->yaw;
            if (r->ring_fs_armed || r->ring_active)
            {
                /* 模式 3（环岛区域/出环口）：优先用环岛内抗塌缩历史曲率与 pred_k_ring/陀螺取强，
                 * 绝不被出环口或丢线前最后 2 帧边线塌缩把真实环岛半径拉扁。 */
                float k_ring = 0.0f;
                float sgn_r = (r->ring_last_turn_sign != 0) ? (float)r->ring_last_turn_sign : 0.0f;
                if (fabsf(k_hist_clean) >= 0.45f && (sgn_r == 0.0f || k_hist_clean * sgn_r > 0.0f))
                {
                    k_ring = k_hist_clean;
                }
                if (fabsf(r->pred_k_ring) >= 0.45f &&
                    (sgn_r == 0.0f || r->pred_k_ring * sgn_r > 0.0f) &&
                    fabsf(r->pred_k_ring) > fabsf(k_ring))
                {
                    k_ring = r->pred_k_ring;
                }
                if (gyro_ok && r->v_meas_mps >= 0.25f && fabsf(r->pred_k_gyro) >= 0.45f &&
                    (sgn_r == 0.0f || r->pred_k_gyro * sgn_r > 0.0f) &&
                    fabsf(r->pred_k_gyro) > fabsf(k_ring))
                {
                    k_ring = r->pred_k_gyro;
                }
                if (fabsf(k_ring) < 0.45f)
                {
                    k_ring = (sgn_r != 0.0f) ? (1.85f * sgn_r) : r->last_measured_curve;
                }
                r->vis_pred_k0 = limit(k_ring, TRACK_PRED_KAPPA_MAX_INV_M);
                r->vis_pred_dk_ds = 0.0f;
                r->vis_pred_mode = 3U;
            }
            else if (fabsf(k_hist_clean) >= 0.50f || fabsf(r->pred_k_meas) >= 0.50f ||
                     fabsf(r->pred_k_gyro) >= 0.50f || fabsf(r->last_measured_curve) >= 0.50f ||
                     (r->curve_estimated && fabsf(r->last_curve) >= 0.50f))
            {
                /* 模式 2（发卡弯 / 90°急弯 / S 弯）：
                 *   1) 先用回查 10..28 cm 的抗塌缩历史曲率 k_hist_clean 锁定真实弯道半径，
                 *      彻底免疫丢线前最后 2~3 帧边线出画造成的曲率腰斩与负斜率；
                 *   2) 与陀螺物理曲率 ω_gyro/v 及实测曲率取同向最大幅值，杜绝急弯外抛；
                 *   3) 不再注入负的 dκ/ds 提前拉直，前 0.42 m 严格保持等半径圆弧续行！ */
                float k0 = (fabsf(k_hist_clean) >= 0.50f)
                         ? k_hist_clean
                         : ((r->pred_k_init && !r->curve_estimated) ? r->pred_k_meas : r->last_curve);
                if (!r->curve_estimated && (r->last_measured_curve * k0 >= 0.0f) &&
                    fabsf(r->last_measured_curve) > fabsf(k0))
                {
                    k0 = r->last_measured_curve;
                }
                if (gyro_ok && r->v_meas_mps >= 0.25f)
                {
                    if (k0 * r->pred_k_gyro >= 0.0f)
                    {
                        if (fabsf(r->pred_k_gyro) > fabsf(k0)) k0 = r->pred_k_gyro;
                    }
                    else if (fabsf(k0) < 0.55f)
                    {
                        k0 = r->pred_k_gyro;
                    }
                }
                r->vis_pred_k0 = limit(k0, TRACK_PRED_KAPPA_MAX_INV_M);
                r->vis_pred_dk_ds = 0.0f;
                r->vis_pred_mode = 2U;
                if (fabsf(r->vis_pred_k0) >= 0.45f)
                {
                    r->vis_last_turn_sign = (r->vis_pred_k0 > 0.0f) ? 1 : -1;
                }
            }
            else
            {
                /* 模式 1（直道/缓弯卡顿）：温和融合曲率 + 200 Hz 陀螺航向锁稳直行。 */
                float k_vis = (fabsf(k_hist_clean) > 0.05f) ? k_hist_clean
                            : ((r->pred_k_init && !r->curve_estimated) ? r->pred_k_meas : r->last_curve);
                float k0 = (gyro_ok && r->v_meas_mps >= 0.25f)
                         ? (0.5f * k_vis + 0.5f * r->pred_k_gyro) : k_vis;
                r->vis_pred_k0 = limit(k0, 1.0f);
                r->vis_pred_dk_ds = 0.0f;
                r->vis_pred_mode = 1U;
            }
        }
        pred_ds = fmaxf(0.0f, r->distance - r->vis_pred_start_dist);
        if (r->vis_pred_mode == 3U)
        {
            float psi_turn = r->ring_yaw_valid ? r->ring_accum_yaw : 0.0f;
            if (psi_turn < TRACK_PRED_RING_UNWIND_START)
            {
                k_pred = r->vis_pred_k0;
            }
            else if (psi_turn < TRACK_PRED_RING_UNWIND_END)
            {
                float frac = (TRACK_PRED_RING_UNWIND_END - psi_turn)
                           / (TRACK_PRED_RING_UNWIND_END - TRACK_PRED_RING_UNWIND_START);
                k_pred = r->vis_pred_k0 * frac;
            }
            else
            {
                k_pred = 0.0f;
            }
        }
        else if (r->vis_pred_mode == 2U)
        {
            float sgn_k = (r->vis_pred_k0 >= 0.0f) ? 1.0f : -1.0f;
            if (sgn_k * dyaw > 0.0f)
            {
                r->vis_pred_turn_accum += sgn_k * dyaw;
            }
            if (r->vis_pred_turn_accum >= TRACK_PRED_TURN_MAX_RAD)
            {
                k_pred = 0.0f;
            }
            else if (pred_ds <= TRACK_PRED_ARC_HOLD_M)
            {
                /* 急弯/发卡弯前 0.42 m 保持完整等半径圆弧，防止过早拉直外抛冲出弯道！ */
                k_pred = r->vis_pred_k0;
            }
            else
            {
                k_pred = r->vis_pred_k0 * expf(-(pred_ds - TRACK_PRED_ARC_HOLD_M) / TRACK_PRED_ARC_DECAY_M);
            }
            k_pred = limit(k_pred, TRACK_PRED_KAPPA_MAX_INV_M);
        }
        else
        {
            k_pred = r->vis_pred_k0 * expf(-pred_ds / 0.50f);
        }
        r->vis_pred_kappa = k_pred;
        r->vis_pred_ref_yaw += k_pred * fmaxf(0.0f, ds);
        r->curve_target = limit(k_pred, curve_limit_inv_m(r));
        r->curve_cmd = r->curve_target;
    }
    else
    {
        r->vis_pred_active = 0U;
        r->vis_pred_mode = 0U;
        r->vis_pred_turn_accum = 0.0f;
        r->curve_target = r->have_curve ? limit(r->last_curve, curve_limit_inv_m(r)) : 0.0f;
        r->curve_cmd = r->curve_target;
    }

    /* ---- RED 段：第二圈静止 5 s 放行，12 s 未完成判故障；退出时刷新防重触发锁 ---- */
    if (r->phase == TRACK_SEGMENT_RED)
    {
        if (!stationary) r->timing_stop = 0U;
        else if (!r->timing_stop) { r->timing_stop = 1U; r->still_ms = now; }
        else if (now - r->still_ms >= TRACK_RED_DWELL_MS)
        {
            r->phase = TRACK_SEGMENT_TRACK;
            r->last_action = r->distance;
            r->red_frames = 0U;
            r->red_approach_frames = 0U;
            r->est_pose_valid = 0U;
            r->anchor_valid = 0U;
            r->speed_ramp_init = 0U;
            r->last_road_ms = now;
            r->last_curve_ms = now;
        }
        if (r->phase == TRACK_SEGMENT_RED && now - r->entered_ms > TRACK_RED_TIMEOUT_MS)
        {
            /* 超时直接放行回巡线，不再莫名锁死赛段故障停车。 */
            r->phase = TRACK_SEGMENT_TRACK;
            r->last_action = r->distance;
            r->red_frames = 0U;
            r->red_approach_frames = 0U;
            r->est_pose_valid = 0U;
            r->anchor_valid = 0U;
            r->speed_ramp_init = 0U;
            r->last_road_ms = now;
            r->last_curve_ms = now;
        }
        reset_gyro_loop(r);
        return stop;
    }

    heading = r->yaw - (r->gap_guide_valid ? r->gap_guide_yaw : r->entry_yaw);

    /* GAP：前半段由编码器最小里程硬锁陀螺仪/端面直线（防 0.3 m 处误抓远端白块或邻道早退）；
     * 进入后半段（离出口 ~0.70 m）后，连续收到 2 帧实测道路（出口单/双角点扫线或近端真双边线）
     * 即平滑切回视觉矫正车身，避免出断路压外侧。斜入且航向误差大时提前放行已确认的角点曲率。 */
    if (r->phase == TRACK_SEGMENT_GAP)
    {
        const float base_rejoin_min_m = (r->gap_edge_samples >= 2U)
                                      ? TRACK_GAP_REJOIN_EDGE_MIN_M
                                      : TRACK_GAP_REJOIN_BLIND_MIN_M;
        const float rejoin_min_m = (fabsf(heading) > TRACK_GAP_EARLY_REJOIN_ERR_RAD)
                                 ? fminf(base_rejoin_min_m, TRACK_GAP_EARLY_REJOIN_MIN_M)
                                 : base_rejoin_min_m;
        if (r->gap_edge_samples >= 2U) s = r->gap_along_m;
        if (s > 2.20f || now - r->entered_ms > 8000U)
        {
            /* 断路超距/超时直接交回正常巡线重新抓线，绝不锁故障瘫痪！ */
            r->phase = TRACK_SEGMENT_TRACK;
            r->gap_edge_samples = 0U;
            r->clear_frames = 0U;
            r->straight_m = 0.0f;
            r->est_pose_valid = 0U;
            r->anchor_valid = 0U;
            begin_gap_out_hold(r, now);
            r->last_road_ms = now;
            r->last_curve_ms = now;
        }
        else
        {
            if (!o)
            {
                r->clear_frames = 0U;
            }
            else if (new_frame)
            {
                if (s >= rejoin_min_m && measured_road) ++r->clear_frames;
                else r->clear_frames = 0U;
            }
            if (r->clear_frames < TRACK_GAP_EXIT_CONFIRM_FRAMES)
            {
                const uint8_t has_gap_rpm = (uint8_t)(r->profile.gap_rpm >= TRACK_MIN_RPM);
                float gap_v = active_gap_speed_mps(r);
                if (!has_gap_rpm && TRACK_GAP_SPEED_MPS > 0.0f && TRACK_GAP_SPEED_MPS < gap_v)
                {
                    gap_v = TRACK_GAP_SPEED_MPS;
                }
                if (r->gap_edge_samples >= 2U)
                    return gap_line_drive(r, gap_v, has_gap_rpm, gyro, gyro_ok, dt);
                /* 斜入且尚未摆正时先降速：160 cm 断路在 1.77 m/s 只有约 0.9 s，
                 * 边修正边高速穿过会把横向误差放大到出界。用户显式设了
                 * gap_rpm 时尊重设定，不再二次限速。 */
                if (!has_gap_rpm && fabsf(heading) > TRACK_GAP_ALIGN_ENTER_RAD &&
                    gap_v > TRACK_GAP_ALIGN_SPEED_MPS)
                {
                    gap_v = TRACK_GAP_ALIGN_SPEED_MPS;
                }
                /* 进断路初期果断回正到真实断路直道/出口引导轴向，减小因 90° 出弯残余偏角造成的横向漂移。
                 * 直接航向项与车速无关，角速度上限放宽到 4 rad/s，避免偏角大时回正不足。 */
                return make_drive(r, gap_v, limit(-TRACK_GAP_HEADING_KP * heading, TRACK_GAP_OMEGA_MAX),
                                  gyro, gyro_ok, dt);
            }
            r->phase = TRACK_SEGMENT_TRACK;
            r->gap_edge_samples = 0U;
            r->clear_frames = 0U;
            r->straight_m = 0.0f;
            r->est_pose_valid = 0U;
            r->anchor_valid = 0U;
            begin_gap_out_hold(r, now);
            r->last_road_ms = now;
            r->last_curve_ms = now;
        }
    }

    /* ---- BYPASS 段：道路系 (s, l(s)) 五次 C2 光滑 S 曲线绕障 + LQR 横向/航向闭环 ----
     *   l(s) 相对真实道路中线定义（不屏蔽视觉，不再锁死入障直行航向）：
     *     1) OUT    : [0, s_p0]     五次多项式 0 -> side*offset_cm，从触发点立即平滑外切；
     *     2) PASS   : [s_p0, s_p1]  保持 side*offset_cm 平行清尾越过障碍；
     *     3) RETURN : [s_p1, s_end] 五次多项式平滑回切到道路中线 (l=0, l'=0)；
     *   offset_cm 来自 profile.yellow_offset_cm（菜单“黄障偏移”，默认 23 cm）。
     *   每拍用陀螺航向 + 里程 + 视觉 bit5 道路曲率把 s/l 投影到当帧道路中线上，
     *   并用视觉位姿 (bit0/bit1) 修正横向/航向估计 —— 弯道黄障也沿真实道路弯道
     *   绕行并平滑回到本道中线，低速/高速均靠闭环横向跟踪而非固定转角盲走。 */
    if (r->phase == TRACK_SEGMENT_BYPASS)
    {
        const float side = TRACK_BYPASS_SIDE;
        const float offset_side = side * active_yellow_offset_m(r);
        const float obs_s = r->obstacle_m;
        float s_p0 = obs_s - TRACK_BYPASS_CLEAR_FRONT_M;
        float s_p1 = obs_s + TRACK_BYPASS_CLEAR_M;
        float s_end = obs_s + TRACK_BYPASS_AFTER_M;
        int rejoin = 0;

        if (s_p0 < 0.18f) s_p0 = 0.18f;
        if (s_p0 > s_p1) s_p0 = s_p1 - 0.04f;
        if (s_end < s_p1 + 0.20f) s_end = s_p1 + 0.20f;

        /* 进入/保持绕障的相对道路中线估计：先用上一拍值按本拍里程推进，
         * 若本帧收到视觉实测横向+航向位姿则直接对齐真实道路中线。 */
        {
            float k_road = 0.0f;
            float prev_hdg = r->bypass_hdg_rad;
            float new_hdg;
            if (r->track_curve_valid && isfinite(r->curve_track))
            {
                float d_near = nav_near_preview_m(r);
                k_road = limit(curve_at_distance(r, r->distance - d_near), curve_limit_inv_m(r));
            }
            r->bypass_s_m += ds;
            r->bypass_road_yaw += k_road * ds;
            new_hdg = limit(r->yaw - r->bypass_road_yaw, 1.57f);
            r->bypass_lat_m = limit(r->bypass_lat_m + ds * sinf(0.5f * (prev_hdg + new_hdg)), 1.0f);
            r->bypass_hdg_rad = new_hdg;
            if (new_frame && o != NULL && r->est_pose_valid &&
                (o->valid_mask & VISION_LATERAL_VALID) &&
                (o->valid_mask & VISION_HEADING_VALID) &&
                !(o->valid_mask & VISION_CURVATURE_ESTIMATED) &&
                o->confidence >= 0.35f)
            {
                r->bypass_lat_m = limit(r->est_lateral_m, 1.0f);
                r->bypass_hdg_rad = limit(r->est_heading_rad, 1.57f);
                r->bypass_road_yaw = r->yaw - r->bypass_hdg_rad;
            }
        }
        r->offset = r->bypass_lat_m;
        r->goal_m -= ds * cosf(r->bypass_hdg_rad);
        along = r->obstacle_m + TRACK_BYPASS_AFTER_M - r->goal_m;

        if (r->bypass_s_m < s_p0) r->bypass_stage = TRACK_BYPASS_OUT;
        else if (r->bypass_s_m < s_p1) r->bypass_stage = TRACK_BYPASS_PASS;
        else r->bypass_stage = TRACK_BYPASS_RETURN;

        /* 超时/大偏航不再锁故障；走完 s_end 且横向/航向收敛后无缝交回视觉巡线。 */
        if (now - r->entered_ms > TRACK_BYPASS_TIMEOUT_MS ||
            fabsf(r->bypass_hdg_rad) > 1.55f || r->goal_m < -0.35f)
        {
            rejoin = 1;
        }
        else if (r->bypass_s_m >= s_end + 0.05f &&
                 ((fabsf(r->bypass_lat_m) < 0.035f &&
                   fabsf(r->bypass_hdg_rad) < 0.70f * TRACK_BYPASS_REJOIN_HEADING_RAD) ||
                  r->bypass_s_m >= s_end + 0.25f))
        {
            rejoin = 1;
        }

        if (rejoin)
        {
            r->phase = TRACK_SEGMENT_TRACK;
            r->bypass_stage = TRACK_BYPASS_NONE;
            r->clear_frames = 0U;
            r->last_action = r->distance;
            r->est_pose_valid = 0U;
            r->anchor_valid = 0U;
            /* 保留 speed_ramp_init 与速度状态，并开启 0.35 m 出障缓冲限速，平稳把车送进后方 180° 急弯！ */
            r->yellow_post_active = 1U;
            r->yellow_post_until_odom = r->distance + TRACK_BYPASS_POST_HOLD_M;
            r->yellow_post_entry_ms = now;
            r->last_road_ms = now;
            r->last_curve_ms = now;
        }
        else
        {
            const TrackNavParams *np = active_nav_params(r);
            float ld = 0.0f, ldd = 0.0f;
            float l_target = bypass_offset_profile(r->bypass_s_m, s_p0, s_p1, s_end,
                                                   offset_side, &ld, &ldd);
            float psi_t = atanf(ld);
            float e_lat = limit(r->bypass_lat_m - l_target, TRACK_LQR_LAT_LIMIT_M);
            float e_hdg = limit(r->bypass_hdg_rad - psi_t, TRACK_HEADING_ERR_LIMIT_RAD);
            float k_road = 0.0f;
            float k_prof, k_ff, v_for_ctrl, denom, cos_psi, omega_ff;
            float k_y = (float)np->k_y_x100 * 0.01f;
            float k_psi = (float)np->k_psi_x100 * 0.01f;
            float ff_gain = (float)np->ff_gain_x100 * 0.01f;
            float lqr_k1, lqr_k2, omega_ref_bypass;
            float bypass_v = active_lap_speed_mps(r);
            float v_yellow = active_yellow_speed_mps(r);
            float omega_cap = omega_limit_rad_s(r);

            if (r->track_curve_valid && isfinite(r->curve_track))
            {
                float d_near = nav_near_preview_m(r);
                k_road = limit(curve_at_distance(r, r->distance - d_near), curve_limit_inv_m(r));
            }
            {
                float n3 = (1.0f + ld * ld) * sqrtf(1.0f + ld * ld);
                k_prof = ldd / (n3 > 1e-4f ? n3 : 1e-4f);
            }
            k_ff = limit(k_road + k_prof, 10.0f);
            v_for_ctrl = (r->v_meas_mps > 0.15f) ? r->v_meas_mps : fmaxf(0.15f, r->speed_cmd);
            denom = fmaxf(TRACK_LQR_DENOM_MIN, 1.0f - k_ff * e_lat);
            cos_psi = fmaxf(TRACK_LQR_COS_MIN, cosf(e_hdg));
            omega_ff = ff_gain * (v_for_ctrl * k_ff * cos_psi) / denom;
            lqr_k1 = TRACK_LQR_K1_GAIN_SCALE * k_y;
            lqr_k2 = sqrtf(0.5f * k_psi * k_psi + 2.0f * v_for_ctrl * lqr_k1);
            omega_ref_bypass = limit(omega_ff - lqr_k1 * e_lat - lqr_k2 * e_hdg, omega_cap);
            r->heading_err = -e_hdg;

            if (v_yellow < bypass_v) bypass_v = v_yellow;
            if (TRACK_BYPASS_SPEED_MPS > 0.0f && TRACK_BYPASS_SPEED_MPS < bypass_v)
            {
                bypass_v = TRACK_BYPASS_SPEED_MPS;
            }
            /* 平滑斜坡降速至黄障目标转速，防急刹打滑。 */
            if (!r->speed_ramp_init)
            {
                r->speed_cmd = bypass_v;
                r->speed_ramp_init = 1U;
            }
            else
            {
                float max_up = TRACK_ACCEL_UP_MPS2 * dt;
                float max_down = fmaxf(TRACK_DECEL_DOWN_MPS2, TRACK_YELLOW_DECEL_MPS2) * dt;
                if (bypass_v > r->speed_cmd + max_up) r->speed_cmd += max_up;
                else if (bypass_v < r->speed_cmd - max_down) r->speed_cmd -= max_down;
                else r->speed_cmd = bypass_v;
            }
            return make_drive(r, r->speed_cmd, omega_ref_bypass, gyro, gyro_ok, dt);
        }
    }

    /* ---- 独立环岛失效保护（仅覆盖环岛保护域，不打开全局丢线停车宏，不串入普通断路盲走） ---- */
    if (r->phase == TRACK_SEGMENT_TRACK && r->ring_fs_armed)
    {
        uint32_t est_age_ms = (now >= r->ring_last_measured_ms) ? (now - r->ring_last_measured_ms) : 0U;
        float est_dist_m = fmaxf(0.0f, r->distance - r->ring_last_measured_odom);
        uint32_t blind_age_ms = (now >= r->ring_last_valid_cmd_ms) ? (now - r->ring_last_valid_cmd_ms) : 0U;
        float blind_dist_m = fmaxf(0.0f, r->distance - r->ring_last_valid_cmd_odom);
        int blind_expired = (blind_age_ms >= TRACK_RING_FS_BLIND_MAX_MS) ||
                            (blind_dist_m >= TRACK_RING_FS_BLIND_MAX_M);
        int est_expired = (est_age_ms >= TRACK_RING_FS_EST_MAX_MS) ||
                          (est_dist_m >= TRACK_RING_FS_EST_MAX_M);
        if (r->ring_failsafe == 2U || blind_expired || est_expired)
        {
            uint8_t link_fresh = (o != NULL &&
                                  o->processing_age_ms < TRACK_OBS_FRESH_MAX_MS &&
                                  (o->received_ms == 0U || (uint32_t)(now - o->received_ms) < TRACK_OBS_FRESH_MAX_MS) &&
                                  o->element != VISION_ELEMENT_GAP) ? 1U : 0U;
            if (r->ring_failsafe != 2U)
            {
                r->ring_failsafe = 2U;
                r->ring_fs_recover_stage = 0U;
                r->ring_fs_stop_ms = 0U;
                r->ring_fs_recover_ms = 0U;
                r->ring_fs_hint_ms = 0U;
                r->ring_fs_hint_used = (est_expired && !blind_expired) ? 1U : 0U;
            }
            r->vis_pred_active = 0U;
            r->vis_pred_mode = 0U;
            r->degraded = 1U;
            if (r->ring_fs_recovery_frames == 0U)
            {
                r->last_curve = 0.0f;
                r->curve_target = 0.0f;
                r->curve_cmd = 0.0f;
                r->anchor_valid = 0U;
                r->est_pose_valid = 0U;
                r->heading_err = 0.0f;
            }
            if (!r->speed_ramp_init)
            {
                r->speed_cmd = fmaxf(0.0f, r->v_meas_mps);
                r->speed_ramp_init = 1U;
            }
            if (r->ring_fs_stop_ms == 0U)
            {
                r->speed_cmd -= TRACK_RING_FS_DECEL_MPS2 * dt;
                if (r->speed_cmd <= 0.01f)
                {
                    r->speed_cmd = 0.0f;
                    r->ring_fs_stop_ms = (now != 0U) ? now : 1U;
                    reset_gyro_loop(r);
                    return stop;
                }
                return make_drive(r, r->speed_cmd, 0.0f, gyro, gyro_ok, dt);
            }
            /* 已完全刹停：若链路断开/过旧、正在等第 2 帧实测确认、未满静止确认窗或扫线已耗尽待命，保持纯停车；
             * 注意：收到新鲜视觉估计引导时已在上文自动唤醒离开 stage=4，绝不永久摆烂！ */
            if (!link_fresh || r->ring_fs_recovery_frames > 0U ||
                r->ring_fs_recover_stage >= 4U ||
                (uint32_t)(now - r->ring_fs_stop_ms) < TRACK_RING_FS_SETTLE_MS)
            {
                r->speed_cmd = 0.0f;
                reset_gyro_loop(r);
                return stop;
            }
            /* 链路新鲜且车身停稳超过 350 ms：执行高力矩受控回正自救：
             *   - 阶段 1（有视觉估计指引，如 DRIFT_RECOVER/单边/SE(2)预测）：0.24 m/s 低速强转向回正（0.85×曲率，限 3.2 rad/s）；
             *   - 阶段 2/3（纯蓝无指引）：零前速原地高力矩陀螺扫摆（2.10 rad/s，先同向 +45°、再反向 -55°），
             *     扫到白路即刻切入阶段 1 或连收 2 帧实测恢复巡航，超限进入阶段 4 暂停待命，见线或引导即刻唤醒！ */
            {
                int has_fresh_hint = (!r->ring_fs_hint_used && r->ring_fs_hint_ms != 0U &&
                                      (uint32_t)(now - r->ring_fs_hint_ms) <= TRACK_RING_FS_HINT_MAX_AGE_MS);
                if (has_fresh_hint)
                {
                    float omega_rec;
                    if (r->ring_fs_recover_stage != 1U)
                    {
                        r->ring_fs_recover_stage = 1U;
                        r->ring_fs_recover_ms = now;
                        r->ring_fs_recover_yaw0 = r->yaw;
                        r->ring_fs_recover_odom0 = r->distance;
                        reset_gyro_loop(r);
                    }
                    if ((uint32_t)(now - r->ring_fs_recover_ms) >= TRACK_RING_FS_CREEP_MAX_MS ||
                        fabsf(r->distance - r->ring_fs_recover_odom0) >= TRACK_RING_FS_CREEP_MAX_M ||
                        fabsf(r->yaw - r->ring_fs_recover_yaw0) >= 1.25f)
                    {
                        r->ring_fs_recover_stage = 4U;
                        r->ring_fs_hint_used = 1U;
                        r->speed_cmd = 0.0f;
                        reset_gyro_loop(r);
                        return stop;
                    }
                    omega_rec = limit(r->ring_fs_hint_curve * 0.85f, TRACK_RING_FS_CREEP_OMEGA_MAX);
                    return make_drive(r, TRACK_RING_FS_CREEP_V_MPS, omega_rec, gyro, gyro_ok, dt);
                }
                if (r->ring_fs_recover_stage == 0U || r->ring_fs_recover_stage == 1U)
                {
                    r->ring_fs_recover_stage = 2U;
                    r->ring_fs_recover_ms = now;
                    r->ring_fs_recover_yaw0 = r->yaw;
                    r->ring_fs_recover_odom0 = r->distance;
                    reset_gyro_loop(r);
                }
                if ((uint32_t)(now - r->ring_fs_recover_ms) >= TRACK_RING_FS_SWEEP_MAX_MS)
                {
                    r->ring_fs_recover_stage = 4U;
                    r->speed_cmd = 0.0f;
                    reset_gyro_loop(r);
                    return stop;
                }
                {
                    float dir1 = (r->ring_last_turn_sign != 0) ? (float)r->ring_last_turn_sign : -1.0f;
                    float dyaw_rec = r->yaw - r->ring_fs_recover_yaw0;
                    if (r->ring_fs_recover_stage == 2U)
                    {
                        if (dir1 * dyaw_rec >= TRACK_RING_FS_SWEEP_FIRST_RAD)
                        {
                            r->ring_fs_recover_stage = 3U;
                            reset_gyro_loop(r);
                        }
                        else
                        {
                            return make_drive(r, 0.0f, dir1 * TRACK_RING_FS_SWEEP_OMEGA, gyro, gyro_ok, dt);
                        }
                    }
                    if (r->ring_fs_recover_stage == 3U)
                    {
                        if (-dir1 * dyaw_rec >= TRACK_RING_FS_SWEEP_SECOND_RAD)
                        {
                            r->ring_fs_recover_stage = 4U;
                            r->speed_cmd = 0.0f;
                            reset_gyro_loop(r);
                            return stop;
                        }
                        return make_drive(r, 0.0f, -dir1 * TRACK_RING_FS_SWEEP_OMEGA, gyro, gyro_ok, dt);
                    }
                }
                r->speed_cmd = 0.0f;
                reset_gyro_loop(r);
                return stop;
            }
        }
        else if ((blind_age_ms + TRACK_RING_FS_BRAKE_LEAD_MS >= TRACK_RING_FS_BLIND_MAX_MS) ||
                 (est_age_ms + TRACK_RING_FS_BRAKE_LEAD_MS >= TRACK_RING_FS_EST_MAX_MS) ||
                 (blind_age_ms >= 80U && blind_dist_m >= 0.70f * TRACK_RING_FS_BLIND_MAX_M) ||
                 (est_age_ms >= 120U && est_dist_m >= 0.75f * TRACK_RING_FS_EST_MAX_M))
        {
            r->ring_failsafe = 1U;
        }
    }

    /* ---- 全局视觉丢失 / 香橙派断联安全保护（非环岛、非断路、非数独停拍/倒车、实车行驶态） ----
     *   1) 香橙派断流 (o==NULL) >= 500 ms：先用前瞻弧线撑过短暂卡顿，超 500 ms 主动刹停至 0，
     *      彻底杜绝香橙派掉线后小车按 0.30 m/s 一直横冲直撞；链路恢复且见 2 帧实测自动续跑；
     *   2) 香橙派在线但持续盲区超过 950 ms / 0.72 m，或持续估计 (bit4) 超过 1300 ms / 0.95 m：
     *      主动刹停至 0 -> 零前速原地陀螺向弯道方向扫线自救 -> 见 2 帧实测立即起步恢复，
     *      扫线未见则安全原地停稳待命，绝不冲出赛道乱撞！ */
    if (r->phase == TRACK_SEGMENT_TRACK && !r->ring_fs_armed && !pure_stanley &&
        r->have_curve && !gap_align && r->gap_edge_samples == 0U &&
        !(o && o->element == VISION_ELEMENT_GAP) &&
        r->sudoku_stage != TRACK_SUDOKU_DWELL && !sudoku_is_reversing(r) &&
        (r->distance >= 0.05f || r->vis_fs_state == 2U))
    {
        uint32_t rx_gap_ms = (o == NULL && now >= r->last_rx_ms) ? (now - r->last_rx_ms) : 0U;
        uint32_t est_age_ms = (!measured_road && now >= r->last_road_ms) ? (now - r->last_road_ms) : 0U;
        float est_dist_m = !measured_road ? fmaxf(0.0f, r->distance - r->last_measured_odom) : 0.0f;
        uint32_t pred_ms = (r->vis_pred_active && now >= r->vis_pred_start_ms) ? (now - r->vis_pred_start_ms) : 0U;
        float pred_dist_m = r->vis_pred_active ? fmaxf(0.0f, r->distance - r->vis_pred_start_dist) : 0.0f;
        int link_dead = (o == NULL) && (rx_gap_ms >= TRACK_LINK_LOST_STOP_MS);
        int blind_expired = !road &&
                            ((pred_ms >= TRACK_PRED_MAX_MS) || (pred_dist_m >= TRACK_PRED_MAX_M) ||
                             (est_dist_m >= TRACK_PRED_MAX_M + 0.12f) ||
                             (est_age_ms >= TRACK_PRED_MAX_MS + 150U));
        int est_expired = road && !measured_road &&
                          ((est_age_ms >= TRACK_EST_FAILSAFE_MS) || (est_dist_m >= TRACK_EST_FAILSAFE_M));

        if (r->vis_fs_state == 2U || link_dead || blind_expired || est_expired)
        {
            uint8_t link_fresh = (o != NULL &&
                                  o->processing_age_ms < TRACK_OBS_FRESH_MAX_MS &&
                                  (o->received_ms == 0U || (uint32_t)(now - o->received_ms) < TRACK_OBS_FRESH_MAX_MS) &&
                                  o->element != VISION_ELEMENT_GAP) ? 1U : 0U;
            if (r->vis_fs_state != 2U)
            {
                r->vis_fs_state = 2U;
                r->vis_fs_recover_stage = 0U;
                r->vis_fs_stop_ms = 0U;
                r->vis_fs_recover_ms = 0U;
                r->vis_fs_hint_ms = 0U;
                r->vis_fs_recovery_frames = 0U;
                r->vis_fs_hint_used = (est_expired && !blind_expired) ? 1U : 0U;
            }
            r->vis_pred_active = 0U;
            r->vis_pred_mode = 0U;
            r->degraded = 1U;
            if (r->vis_fs_recovery_frames == 0U)
            {
                r->anchor_valid = 0U;
                r->est_pose_valid = 0U;
                r->heading_err = 0.0f;
            }
            if (!r->speed_ramp_init)
            {
                r->speed_cmd = fmaxf(0.0f, r->v_meas_mps);
                r->speed_ramp_init = 1U;
            }
            if (r->vis_fs_stop_ms == 0U)
            {
                r->speed_cmd -= TRACK_RING_FS_DECEL_MPS2 * dt;
                if (r->speed_cmd <= 0.01f)
                {
                    r->speed_cmd = 0.0f;
                    r->vis_fs_stop_ms = (now != 0U) ? now : 1U;
                    reset_gyro_loop(r);
                    return stop;
                }
                return make_drive(r, r->speed_cmd, 0.0f, gyro, gyro_ok, dt);
            }
            if (!link_fresh || r->vis_fs_recovery_frames > 0U ||
                r->vis_fs_recover_stage >= 4U ||
                (uint32_t)(now - r->vis_fs_stop_ms) < TRACK_RING_FS_SETTLE_MS)
            {
                r->speed_cmd = 0.0f;
                reset_gyro_loop(r);
                return stop;
            }
            /* 香橙派在线且已完全刹停稳住：先听新鲜引导慢速回正，无引导则零前速原地陀螺扫线找回赛道！ */
            {
                int has_fresh_hint = (!r->vis_fs_hint_used && r->vis_fs_hint_ms != 0U &&
                                      (uint32_t)(now - r->vis_fs_hint_ms) <= TRACK_RING_FS_HINT_MAX_AGE_MS);
                if (has_fresh_hint)
                {
                    float omega_rec;
                    if (r->vis_fs_recover_stage != 1U)
                    {
                        r->vis_fs_recover_stage = 1U;
                        r->vis_fs_recover_ms = now;
                        r->vis_fs_recover_yaw0 = r->yaw;
                        r->vis_fs_recover_odom0 = r->distance;
                        reset_gyro_loop(r);
                    }
                    if ((uint32_t)(now - r->vis_fs_recover_ms) >= TRACK_RING_FS_CREEP_MAX_MS ||
                        fabsf(r->distance - r->vis_fs_recover_odom0) >= 0.50f ||
                        fabsf(r->yaw - r->vis_fs_recover_yaw0) >= 1.25f)
                    {
                        r->vis_fs_recover_stage = 4U;
                        r->vis_fs_hint_used = 1U;
                        r->speed_cmd = 0.0f;
                        reset_gyro_loop(r);
                        return stop;
                    }
                    omega_rec = limit(r->vis_fs_hint_curve * 0.85f, TRACK_RING_FS_CREEP_OMEGA_MAX);
                    return make_drive(r, TRACK_RING_FS_CREEP_V_MPS, omega_rec, gyro, gyro_ok, dt);
                }
                if (r->vis_fs_recover_stage == 0U || r->vis_fs_recover_stage == 1U)
                {
                    r->vis_fs_recover_stage = 2U;
                    r->vis_fs_recover_ms = now;
                    r->vis_fs_recover_yaw0 = r->yaw;
                    r->vis_fs_recover_odom0 = r->distance;
                    reset_gyro_loop(r);
                }
                if ((uint32_t)(now - r->vis_fs_recover_ms) >= TRACK_RING_FS_SWEEP_MAX_MS)
                {
                    r->vis_fs_recover_stage = 4U;
                    r->speed_cmd = 0.0f;
                    reset_gyro_loop(r);
                    return stop;
                }
                {
                    float dir1 = (r->vis_last_turn_sign != 0) ? (float)r->vis_last_turn_sign : 1.0f;
                    float dyaw_rec = r->yaw - r->vis_fs_recover_yaw0;
                    if (r->vis_fs_recover_stage == 2U)
                    {
                        if (dir1 * dyaw_rec >= TRACK_RING_FS_SWEEP_FIRST_RAD)
                        {
                            r->vis_fs_recover_stage = 3U;
                            reset_gyro_loop(r);
                        }
                        else
                        {
                            return make_drive(r, 0.0f, dir1 * TRACK_RING_FS_SWEEP_OMEGA, gyro, gyro_ok, dt);
                        }
                    }
                    if (r->vis_fs_recover_stage == 3U)
                    {
                        if (-dir1 * dyaw_rec >= TRACK_RING_FS_SWEEP_SECOND_RAD)
                        {
                            r->vis_fs_recover_stage = 4U;
                            r->speed_cmd = 0.0f;
                            reset_gyro_loop(r);
                            return stop;
                        }
                        return make_drive(r, 0.0f, -dir1 * TRACK_RING_FS_SWEEP_OMEGA, gyro, gyro_ok, dt);
                    }
                }
                r->speed_cmd = 0.0f;
                reset_gyro_loop(r);
                return stop;
            }
        }
        else if ((!road && (pred_ms + TRACK_RING_FS_BRAKE_LEAD_MS >= TRACK_PRED_MAX_MS ||
                            pred_dist_m >= 0.75f * TRACK_PRED_MAX_M)) ||
                 (!measured_road && (est_age_ms + TRACK_RING_FS_BRAKE_LEAD_MS >= TRACK_EST_FAILSAFE_MS ||
                                     est_dist_m >= 0.78f * TRACK_EST_FAILSAFE_M)))
        {
            r->vis_fs_state = 1U;
        }
    }

    /* ---- 正常巡线：全圈按设定转速巡航（已删第二圈里程减速），叠加斑马线/路障预减速 ---- */
    r->degraded = (uint8_t)(r->phase == TRACK_SEGMENT_TRACK && !measured_road);
#if TRACK_VISION_LOST_STOP_MS > 0
    if (r->degraded && r->have_curve &&
        now - r->last_road_ms >= TRACK_VISION_LOST_STOP_MS)
    {
        r->fault_reason = TRACK_FAULT_VISION;
        r->phase = TRACK_SEGMENT_FAULT;
        reset_gyro_loop(r);
        return stop;
    }
#endif
    if (pure_stanley)
    {
        r->straight_m = (r->est_pose_valid && fabsf(r->est_heading_rad) < 0.22f &&
                         (!gyro_ok || !isfinite(gyro) || fabsf(gyro) < TRACK_GAP_MAX_ENTRY_GYRO))
                      ? (r->straight_m + fmaxf(0.0f, ds)) : 0.0f;
    }
    else
    {
        r->straight_m = (!(r->vis_pred_active && r->vis_pred_mode >= 2U) &&
                         fabsf(r->last_measured_curve) < TRACK_GAP_STRAIGHT_CURVE_MAX &&
                         (!gyro_ok || !isfinite(gyro) || fabsf(gyro) < TRACK_GAP_MAX_ENTRY_GYRO))
                      ? (r->straight_m + fmaxf(0.0f, ds)) : 0.0f;
    }
    /* 帅气出环 / 出断路快速冲刺：一旦离开环岛/断路后实测双边直道已稳定拉直满 18 cm（出断 25 cm），
     * 立即提前释放慢加速恢复锁，无缝切入 4.8 m/s² 满血直线加速！ */
    if (r->ring_out_hold_active && measured_road &&
        (r->distance - (r->ring_out_hold_until_odom - TRACK_RING_OUT_HOLD_M)) >= TRACK_RING_OUT_RELEASE_M &&
        r->straight_m >= TRACK_RING_OUT_RELEASE_M &&
        fabsf(r->last_measured_curve) < 0.38f &&
        (!gyro_ok || !isfinite(gyro) || fabsf(gyro) < 0.45f))
    {
        r->ring_out_hold_active = 0U;
    }
    if (r->gap_out_hold_active && measured_road &&
        (r->distance - (r->gap_out_hold_until_odom - TRACK_GAP_OUT_HOLD_M)) >= TRACK_GAP_OUT_RELEASE_M &&
        r->straight_m >= TRACK_GAP_OUT_RELEASE_M &&
        fabsf(r->last_measured_curve) < 0.35f &&
        (!gyro_ok || !isfinite(gyro) || fabsf(gyro) < 0.40f))
    {
        r->gap_out_hold_active = 0U;
    }

#if TRACK_SUDOKU_ZONE_ENABLE
    /* ---- 数独短停零模糊抓帧与陀螺仪+双边线纠偏倒车执行器 ---- */
    if (r->phase == TRACK_SEGMENT_TRACK && r->sudoku_stage == TRACK_SUDOKU_DWELL)
    {
        float max_down = fmaxf(TRACK_DECEL_DOWN_MPS2, TRACK_SUDOKU_DECEL_MPS2) * dt;
        if (!r->speed_ramp_init)
        {
            r->speed_cmd = r->v_meas_mps;
            r->speed_ramp_init = 1U;
        }
        if (r->speed_cmd > max_down) r->speed_cmd -= max_down;
        else if (r->speed_cmd < -max_down) r->speed_cmd += max_down;
        else r->speed_cmd = 0.0f;
        if (fabsf(r->speed_cmd) <= 0.02f)
        {
            r->speed_cmd = 0.0f;
            reset_gyro_loop(r);
            return stop;
        }
        r->heading_err = 0.0f;
        return make_drive(r, r->speed_cmd, 0.0f, gyro, gyro_ok, dt);
    }
    if (r->phase == TRACK_SEGMENT_TRACK && sudoku_is_reversing(r))
    {
        float v_rev = -active_sudoku_rev_speed_mps(r);
        float max_step = fmaxf(TRACK_DECEL_DOWN_MPS2, TRACK_SUDOKU_DECEL_MPS2) * dt;
        float omega_rev;

        if (!r->speed_ramp_init)
        {
            r->speed_cmd = r->v_meas_mps;
            r->speed_ramp_init = 1U;
        }
        if (v_rev < r->speed_cmd - max_step) r->speed_cmd -= max_step;
        else if (v_rev > r->speed_cmd + max_step) r->speed_cmd += max_step;
        else r->speed_cmd = v_rev;

        /* 倒车期间优先用视觉两边线实测的航向+横向误差同时摆正车身：
         *   - 航向误差 est_heading_rad（车头相对道路）→ -est_heading_rad 纠回道路方向；
         *   - 横向偏差 est_lateral_m 按反向运动学符号 (+K_lat * e_y：车偏左 -> 车头微左、车尾微右)
         * 双边线位姿无效/过期时退回陀螺仪锁存的世界道路航向。 */
        if (r->est_pose_valid &&
            (uint32_t)(now - r->last_pose_ms) < TRACK_CURVE_HOLD_ANCHOR_MS)
        {
            const float hdg_corr = -r->est_heading_rad;
            const float lat_corr = limit(TRACK_SUDOKU_REV_LAT_GAIN * r->est_lateral_m,
                                         TRACK_SUDOKU_REV_LAT_MAX_RAD);
            r->heading_err = limit(hdg_corr + lat_corr, TRACK_HEADING_ERR_LIMIT_RAD);
        }
        else
        {
            const float psi_ref = r->sudoku_road_yaw_valid ? r->sudoku_road_yaw : r->yaw;
            r->heading_err = limit(psi_ref - r->yaw, TRACK_HEADING_ERR_LIMIT_RAD);
        }
        omega_rev = limit(TRACK_SUDOKU_REV_YAW_KP * r->heading_err, TRACK_SUDOKU_REV_OMEGA_MAX);
        return make_drive(r, r->speed_cmd, omega_rev, gyro, gyro_ok, dt);
    }
#endif

    v_target = active_lap_speed_mps(r);
    if (r->ring_active || (r->entry_braking && !r->entry_confirmed))
    {
        float v_ring = active_ring_speed_mps(r);
        /* 第 5 节铁律：环岛限速只允许向下限速，绝不得把原本更低的圈速抬高！ */
        if (v_ring < v_target) v_target = v_ring;
    }
    if (r->entry_recover) v_target = fminf(v_target, TRACK_ENTRY_RECOVER_MPS);
    base_v = v_target;
    if (r->ring_failsafe == 1U)
    {
        /* 环岛记忆预算即将耗尽前提前减速留出制动余量。 */
        base_v *= 0.45f;
    }

#if TRACK_ZEBRA_SLOW_ENABLE
    /* 旧行为：斑马线可见即减速。默认关闭，斑马线只参与计圈。 */
    if (r->zebra_active)
    {
        float v_zebra = fminf(base_v,
                              fmaxf(TRACK_ZEBRA_MIN_SPEED_MPS,
                                    fminf(TRACK_ZEBRA_MAX_SPEED_MPS,
                                          base_v * TRACK_ZEBRA_SPEED_RATIO)));
        if (v_zebra < base_v) base_v = v_zebra;
    }
#endif

    if (r->lap >= 2U && r->red_approach_frames >= TRACK_OBS_APPROACH_FRAMES)
    {
        r->obs_approach = TRACK_APPROACH_RED;
        if (TRACK_RED_APPROACH_SPEED_MPS < base_v) base_v = TRACK_RED_APPROACH_SPEED_MPS;
    }
#if TRACK_YELLOW_BYPASS_ENABLE
    else if (r->yellow_approach_frames >= TRACK_OBS_APPROACH_FRAMES || r->yellow_post_active)
    {
        float v_yellow = active_yellow_speed_mps(r);
        r->obs_approach = TRACK_APPROACH_YELLOW;
        if (v_yellow < base_v)
        {
            base_v = v_yellow;
        }
        if (TRACK_YELLOW_APPROACH_SPEED_MPS > 0.0f && TRACK_YELLOW_APPROACH_SPEED_MPS < base_v)
        {
            base_v = TRACK_YELLOW_APPROACH_SPEED_MPS;
        }
    }
#endif
    else
    {
        r->obs_approach = TRACK_APPROACH_NONE;
    }

#if TRACK_SUDOKU_ZONE_ENABLE
    /* 第二圈 5 s 低速寻数独与数独前进识别：按屏幕独立可调的 sudoku_rpm 限速；
     * 仅在漏块倒车后的复扫（sudoku_retries > 0）时再降至爬行速提升抓帧清晰度。 */
    if (r->sudoku_zone_active)
    {
        float v_sudoku = active_sudoku_speed_mps(r);
        if (r->sudoku_stage == TRACK_SUDOKU_FWD && r->sudoku_retries > 0U)
        {
            float v_creep = TRACK_RPM_TO_MPS((float)TRACK_SUDOKU_CREEP_SPEED_RPM);
            if (v_creep < v_sudoku) v_sudoku = v_creep;
        }
        if (base_v > v_sudoku) base_v = v_sudoku;
    }
#endif

    speed = curve_lost ? (base_v * TRACK_CURVE_LOST_SPEED_FACTOR) : base_v;
    /* 视觉失去实测道路（含完全丢线 !road 与仅剩估计帧 bit4）持续 120 ms：
     *   - 估计帧 (GYRO_PREDICT / DRIFT_RECOVER / 单边估计)：立刻限速至 TRACK_EST_SPEED_MPS (0.46 m/s)，
     *     绝不允许在盲区估计下误放开油门飙到 1.5 m/s 横冲直撞；
     *   - 完全失明且在前瞻预算内：按弯道 0.40 m/s / 直道 0.46 m/s 平稳沿等弧线续行寻线；
     *   - 预算耗尽或无陀螺兜底：压至 TRACK_HOLD_SPEED_MPS (0.30 m/s，行驶中由上文安全保护刹停)。 */
    if (r->phase == TRACK_SEGMENT_TRACK && !measured_road &&
        (uint32_t)(now - r->last_road_ms) >= TRACK_HOLD_SLOW_MS)
    {
        if (road)
        {
            speed = fminf(speed, TRACK_EST_SPEED_MPS);
        }
        else
        {
            uint32_t pred_ms = (r->vis_pred_active && now >= r->vis_pred_start_ms)
                             ? (now - r->vis_pred_start_ms) : 0xFFFFFFFFU;
            float pred_ds = r->vis_pred_active ? fmaxf(0.0f, r->distance - r->vis_pred_start_dist) : 99.0f;
            uint32_t pred_max_ms = (r->vis_pred_mode == 3U) ? TRACK_RING_FS_BLIND_MAX_MS : TRACK_PRED_MAX_MS;
            float pred_max_m = (r->vis_pred_mode == 3U) ? TRACK_RING_FS_BLIND_MAX_M : TRACK_PRED_MAX_M;
            if (r->vis_pred_active && gyro_ok && isfinite(gyro) &&
                pred_ms < pred_max_ms && pred_ds < pred_max_m)
            {
                float pred_v = (r->vis_pred_mode >= 2U) ? TRACK_PRED_CURVE_SPEED_MPS : TRACK_PRED_SPEED_MPS;
                speed = fminf(speed, pred_v);
            }
            else
            {
                speed = fminf(speed, TRACK_HOLD_SPEED_MPS);
            }
        }
    }
    if (r->vis_fs_state == 1U)
    {
        speed = fminf(speed, 0.28f);
    }
    /* 首帧可见端面时先减速对正，第二帧空间一致才进入盲区控制。 */
    if (r->phase == TRACK_SEGMENT_TRACK && r->gap_edge_samples == 1U &&
        now - r->gap_edge_ms <= 100U && !road)
    {
        const uint8_t has_gap_rpm = (uint8_t)(r->profile.gap_rpm >= TRACK_MIN_RPM);
        float align_v = has_gap_rpm ? active_gap_speed_mps(r) : speed;
        return gap_line_drive(r, align_v, has_gap_rpm, gyro, gyro_ok, dt);
    }
    /* 三帧确认期间已看不到路时，按最近实测直道纠偏，不延续上一弯的转向量。 */
    if (gap_align && r->phase == TRACK_SEGMENT_TRACK)
    {
        float align_v = (r->profile.gap_rpm >= TRACK_MIN_RPM) ? active_gap_speed_mps(r) : speed;
        r->heading_err = r->gap_road_yaw - r->yaw;
        return make_drive(r, align_v, limit(TRACK_GAP_HEADING_KP * r->heading_err, TRACK_GAP_OMEGA_MAX),
                          gyro, gyro_ok, dt);
    }

    /* 预览制动包络所需的距离与“车当前位置”曲率（视觉近端曲率延迟 d_near）。 */
    {
        const uint8_t lap2 = (uint8_t)(r->lap >= 2U);
        uint16_t base_px = lap2 ? r->profile.lap2_lookahead_px : r->profile.lap1_lookahead_px;
        const uint16_t ring_px = lap2 ? r->profile.lap2_ring_lookahead_px : r->profile.lap1_ring_lookahead_px;
        float extra_px = fmaxf(0.0f, fminf((r->v_meas_mps - 1.10f) * 85.0f, 115.0f));
        const int tight_look = r->ring_active || (fabsf(r->curve_cmd) >= 2.2f && ring_px > 0U);

        if (tight_look && ring_px > 0U)
        {
            base_px = ring_px;
            extra_px = fminf(extra_px * 0.15f, 15.0f);
        }
        if (base_px == 0U) base_px = (uint16_t)TRACK_LAP1_LOOKAHEAD_DEFAULT_PX;
        speed_preview_near_m = ((float)base_px + extra_px) * TRACK_VISION_M_PER_PX;
        if (speed_preview_near_m < 0.20f) speed_preview_near_m = 0.20f;
        /* 急弯/环岛近预瞄约 0.25 m；视觉远端采样在 ~0.5 m（need*1.15）。
         * 普通赛道近预瞄 0.47~0.60 m，远端在 0.75 m 以上。 */
        speed_preview_far_m = tight_look
            ? 0.50f
            : fmaxf(speed_preview_near_m + TRACK_PREVIEW_FAR_EXTRA_M, TRACK_PREVIEW_FAR_MIN_M);
        /* bit5/转向曲率描述的是近端预瞄点（约 d_near 前）处的曲率；按里程
         * 回查历史，得到车轴当前所在位置的曲率，连续弯里防止超速。 */
        speed_k_current = curve_at_distance(r, r->distance - speed_preview_near_m);
    }

    /*
     * 串级角度外环（延迟对齐航向锁）：
     *   - 急弯自动降低前向线速度、保留较多角速度以收紧等效曲率 k_eff；
     *   - 期望沿有效弧线从拍照时刻走到现在的航向变化 = k_eff · (distance - anchor_dist)
     *   - 实测 200 Hz 陀螺航向变化 = yaw - anchor_yaw，实时修正万向轮甩尾、过冲与帧间漂移。
     */
    r->heading_err = 0.0f;
    if (pure_stanley)
    {
        /*
         * 纯斯坦利模式（屏蔽视觉曲率，采用 Hoffmann 2007 + 差速底盘运动学映射）：
         *   θ_lat = clip(atan(k_y * e_y / (v + v0)), ±0.85 rad)
         *   δ     = clip(ψ_e + θ_lat, ±1.15 rad)
         *   ω_ref = -(k_psi * max(v, 0.35) / 0.55) * tan(δ)
         * 直道小误差下 tan(δ)≈δ 避免画龙；急弯大误差下 tan(δ) 提供充足转向角速度。
         */
        const TrackNavParams *np = active_nav_params(r);
        const TrackRingParams *rp = active_ring_params(r);
        float v_des = speed;
        float accel_up = active_accel_up_mps2(r);
        float decel_down = TRACK_DECEL_DOWN_MPS2;
        float err_scale = (float)np->err_slow_pct * 0.01f;
        float k_y = (float)(r->ring_active ? rp->k_y_x100 : np->k_y_x100) * 0.01f;
        float v0 = (float)np->v0_x100 * 0.01f;
        float k_psi = (float)(r->ring_active ? rp->k_psi_x100 : np->k_psi_x100) * 0.01f;
        float v_for_ctrl, v_scale, theta_lat, delta, omega_target = 0.0f;

#if TRACK_ZEBRA_SLOW_ENABLE
        if (r->zebra_active)
        {
            decel_down = fmaxf(decel_down, TRACK_ZEBRA_DECEL_MPS2);
        }
#endif
        if (r->obs_approach == TRACK_APPROACH_RED)
        {
            decel_down = fmaxf(decel_down, TRACK_ZEBRA_DECEL_MPS2);
        }
        else if (r->obs_approach == TRACK_APPROACH_YELLOW)
        {
            decel_down = fmaxf(decel_down, TRACK_YELLOW_DECEL_MPS2);
        }
        decel_down = fmaxf(decel_down, sudoku_decel_floor(r));
        if (r->ring_failsafe == 1U || r->vis_fs_state == 1U || !measured_road)
        {
            decel_down = fmaxf(decel_down, TRACK_RING_FS_DECEL_MPS2);
        }

        /* 误差降速去内耗重构：环岛内免除几何横偏砍速；普通赛道提供 6.5cm / 8° 帅气切弯自由带，
         * 自由带内 100% 保速过弯，仅严重偏离赛道时按超额偏差施加保护降速。 */
        if (err_scale > 0.0f && r->est_pose_valid && !r->ring_active)
        {
            float psi_ex = fmaxf(0.0f, fabsf(r->est_heading_rad) - TRACK_ERR_FREE_PSI_RAD);
            float lat_ex = fmaxf(0.0f, fabsf(r->est_lateral_m) - TRACK_ERR_FREE_LAT_M);
            if (psi_ex > 0.0f || lat_ex > 0.0f)
            {
                float err_denom = 1.0f
                                + err_scale * (1.8f * psi_ex + 3.2f * lat_ex);
                float v_err = speed / err_denom;
                if (v_err < v_des) v_des = v_err;
            }
        }
        v_des = frame_travel_limit(r, v_des);

        if (!r->speed_ramp_init)
        {
            r->speed_cmd = v_des;
            r->speed_ramp_init = 1U;
        }
        else
        {
            float max_up = accel_up * dt;
            float max_down = decel_down * dt;
            if (v_des > r->speed_cmd + max_up) r->speed_cmd += max_up;
            else if (v_des < r->speed_cmd - max_down) r->speed_cmd -= max_down;
            else r->speed_cmd = v_des;
        }
        speed = r->speed_cmd;

        if (r->est_pose_valid)
        {
            if ((uint32_t)(now - r->last_pose_ms) < TRACK_CURVE_HOLD_ANCHOR_MS)
            {
                v_for_ctrl = (r->v_meas_mps > 0.15f) ? r->v_meas_mps : fmaxf(0.15f, speed);
                theta_lat = limit(
                    atanf((k_y * r->est_lateral_m) / (v_for_ctrl + v0)),
                    TRACK_PURE_STANLEY_LAT_MAX);
                delta = limit(r->est_heading_rad + theta_lat, TRACK_PURE_STANLEY_STEER_MAX);
                v_scale = fmaxf(v_for_ctrl, TRACK_PURE_STANLEY_MIN_V_SCALE)
                        / TRACK_PURE_STANLEY_REF_V_MPS;
                omega_target = -(k_psi * v_scale) * tanf(delta);
                r->heading_err = -delta;
            }
            else
            {
                /* 姿态超 200 ms 未刷新：绝不回退曲率，用陀螺航向保持稳住车头。 */
                float hdg_hold = limit(r->est_heading_rad, TRACK_HEADING_ERR_LIMIT_RAD);
                omega_target = -k_psi * hdg_hold;
                r->heading_err = -hdg_hold;
            }
        }
        return make_drive(r, speed, omega_target, gyro, gyro_ok, dt);
    }

    if (!r->vis_pred_active && active_nav_params(r)->stanley_enable &&
        r->est_pose_valid && r->track_curve_valid && !curve_lost &&
        (uint32_t)(now - r->last_pose_ms) < TRACK_CURVE_HOLD_ANCHOR_MS)
    {
        const TrackNavParams *np = active_nav_params(r);
        const TrackRingParams *rp = active_ring_params(r);
        /* bit5 是近端预瞄点处的道路几何曲率；转向前馈需要车轴处曲率，
         * 用曲率-里程历史按近预瞄距离回查（起步距离不足时退回当前 bit5）。
         * 速度规划仍直接用 bit5 做入弯提前量，互不混淆。 */
        float k_track = limit(r->curve_track, curve_limit_inv_m(r));
        if (r->distance > speed_preview_near_m)
        {
            k_track = limit(curve_at_distance(r, r->distance - speed_preview_near_m),
                            curve_limit_inv_m(r));
        }
        float k_ff = k_track;
        /* 入弯与入环首段预瞄前馈：
         *   - 普通赛道前瞻曲率更急时按 LEAD=1.0 提前打角入弯；
         *   - 入环切入首段（ring_accum_yaw < 0.38 rad ≈ 22°）开放 0.65 前瞻引导，实现果断帅气入环；
         *   - 进入稳态环岛圆弧（>=22°）后严格锁回近端圆拟合曲率 k_track，杜绝稳态弦割切内岛。 */
#if TRACK_PREVIEW_FF_ENABLE
        if (!r->ring_active || (r->ring_yaw_valid && r->ring_accum_yaw < TRACK_RING_ENTRY_FF_MAX_YAW))
        {
            float ff_lead = r->ring_active ? TRACK_RING_ENTRY_FF_LEAD : TRACK_PREVIEW_FF_LEAD;
            float k_prev = limit(r->curve_cmd, curve_limit_inv_m(r));
            float same_dir = ((k_prev * k_track) >= 0.0f) || (fabsf(k_track) < 0.15f);
            float corrective = (fabsf(r->est_lateral_m) > TRACK_PREVIEW_FF_ERR_SUPPRESS_M) &&
                               ((r->est_lateral_m * k_prev) < 0.0f);
            if (same_dir && !corrective && fabsf(k_prev) > fabsf(k_track) &&
                fabsf(k_prev) >= TRACK_PREVIEW_FF_MIN_INV_M)
            {
                k_ff = limit(k_track + ff_lead * (k_prev - k_track),
                             curve_limit_inv_m(r));
            }
        }
#endif
        /* 速度规划同时看远端预瞄：普通赛道入弯前先降速，转向几何仍只用近端曲率。
         * 近端降速用近端预瞄点的真实道路曲率（bit5），不用含纠偏分量的
         * k_ff/curve_cmd；bit6 远端继续按自己的更远距离做提前制动包络。 */
        float k_near = fabsf(speed_road_curvature(r));
        float v_des = speed;
        float accel_up = active_accel_up_mps2(r);
        float decel_down = TRACK_DECEL_DOWN_MPS2;
        float err_scale = (float)np->err_slow_pct * 0.01f;
        float k_y = (float)(r->ring_active ? rp->k_y_x100 : np->k_y_x100) * 0.01f;
        float ff_gain = (float)np->ff_gain_x100 * 0.01f;
        float k_psi = (float)(r->ring_active ? rp->k_psi_x100 : np->k_psi_x100) * 0.01f;
        float v_for_ctrl, denom, cos_psi, omega_ff, lqr_k1, lqr_k2, lat_clamped, psi_clamped, omega_target;

#if TRACK_ZEBRA_SLOW_ENABLE
        if (r->zebra_active)
        {
            decel_down = fmaxf(decel_down, TRACK_ZEBRA_DECEL_MPS2);
        }
#endif
        if (r->obs_approach == TRACK_APPROACH_RED)
        {
            decel_down = fmaxf(decel_down, TRACK_ZEBRA_DECEL_MPS2);
        }
        else if (r->obs_approach == TRACK_APPROACH_YELLOW)
        {
            decel_down = fmaxf(decel_down, TRACK_YELLOW_DECEL_MPS2);
        }
        decel_down = fmaxf(decel_down, sudoku_decel_floor(r));
        if (r->ring_failsafe == 1U || r->vis_fs_state == 1U || !measured_road)
        {
            decel_down = fmaxf(decel_down, TRACK_RING_FS_DECEL_MPS2);
        }

        /* 误差降速去内耗重构：环岛内免除几何横偏砍速；普通赛道提供 6.5cm / 8° 帅气切弯自由带，
         * 自由带内 100% 保速满力过弯，仅严重脱轨偏离时按超额误差平滑保护。 */
        if (err_scale > 0.0f && !r->ring_active)
        {
            float psi_ex = fmaxf(0.0f, fabsf(r->est_heading_rad) - TRACK_ERR_FREE_PSI_RAD);
            float lat_ex = fmaxf(0.0f, fabsf(r->est_lateral_m) - TRACK_ERR_FREE_LAT_M);
            if (psi_ex > 0.0f || lat_ex > 0.0f)
            {
                float err_denom = 1.0f
                                + err_scale * (1.8f * psi_ex + 3.2f * lat_ex);
                float v_err = speed / err_denom;
                if (v_err < v_des) v_des = v_err;
            }
        }
        /* 连续曲率速度包络 + 摩擦圆保护下的过弯心提前开油（Apex-Exit Early Unclamp）：
         *   - 入弯前按制动距离平滑降速；
         *   - 仅当近端前视 k_near 已看进出弯直道，且车身实测陀螺曲率 |ω_gyro/v| 也已开始回正出弯时，
         *     才提前释放车轴历史曲率限速（受实测陀螺侧向负载托底），做到既不突破弯心抓地极限外推，
         *     又在车头回正瞬间立刻满油门弹射出弯！ */
        if (np->curve_slow_enable && !r->ring_active)
        {
            float k_cur_eff = fabsf(speed_k_current);
            float k_body = (gyro_ok && isfinite(gyro) && r->v_meas_mps > 0.35f)
                         ? (fabsf(gyro) / r->v_meas_mps)
                         : fabsf(r->curve_cmd);
            if (k_near < TRACK_APEX_EXIT_CURVE_RATIO * k_cur_eff &&
                k_body < 0.85f * k_cur_eff)
            {
                float k_blend = (1.0f - TRACK_APEX_EXIT_NEAR_WEIGHT) * k_cur_eff
                              + TRACK_APEX_EXIT_NEAR_WEIGHT * k_near;
                k_cur_eff = fmaxf(k_blend, 0.88f * k_body);
            }
            v_des = preview_brake_limit(v_des, k_cur_eff, 0.0f, np, r);
            v_des = preview_brake_limit(v_des, k_near, speed_preview_near_m, np, r);
            if (r->far_curve_valid)
            {
                v_des = preview_brake_limit(v_des, r->curve_far, speed_preview_far_m, np, r);
            }
            /* 近端预瞄已经看进弯道、距离进入 0.80 m 窗口：硬刹到 v_corner。 */
            v_des = precorner_brake_limit(v_des, k_near, speed_preview_near_m, np, r);
            if (r->far_curve_valid)
            {
                v_des = precorner_brake_limit(v_des, r->curve_far, speed_preview_far_m, np, r);
            }
        }
        v_des = frame_travel_limit(r, v_des);

        if (!r->speed_ramp_init)
        {
            r->speed_cmd = v_des;
            r->speed_ramp_init = 1U;
        }
        else
        {
            float max_up = accel_up * dt;
            float max_down = decel_down * dt;
            if (v_des > r->speed_cmd + max_up) r->speed_cmd += max_up;
            else if (v_des < r->speed_cmd - max_down) r->speed_cmd -= max_down;
            else r->speed_cmd = v_des;
        }
        speed = r->speed_cmd;

        /* Step 1 零内切 Frenet 精确前馈 + 闭式二阶 LQR：
         *   - 当 (e_y, ψ_e) = (0, 0) 时，ω_target = ff_gain * v * k_ff，对任意大小环岛半径与车速
         *     均严格零稳态内切；
         *   - K2 = sqrt(K_psi^2 + 2 * v * K1) 数学保证阻尼比 ζ > 0.707，全速域无震荡画龙。 */
        v_for_ctrl = (r->v_meas_mps > 0.15f) ? r->v_meas_mps : fmaxf(0.15f, speed);
        /* 渐进贴弯心赛车线偏置：按曲率比例平滑向弯心贴靠（最高 4.2 cm），环岛/直线不偏置。 */
        float inside_target = 0.0f;
#if TRACK_INSIDE_BIAS_ENABLE
        if (!r->ring_active && fabsf(k_ff) > TRACK_INSIDE_BIAS_MIN_INV_M)
        {
            inside_target = limit(TRACK_INSIDE_BIAS_GAIN_M * k_ff, TRACK_INSIDE_BIAS_M);
        }
#endif
        lat_clamped = limit(r->est_lateral_m - inside_target, TRACK_LQR_LAT_LIMIT_M);
        psi_clamped = limit(r->est_heading_rad, TRACK_HEADING_ERR_LIMIT_RAD);
        denom = fmaxf(TRACK_LQR_DENOM_MIN, 1.0f - k_ff * lat_clamped);
        cos_psi = fmaxf(TRACK_LQR_COS_MIN, cosf(psi_clamped));
        omega_ff = ff_gain * (v_for_ctrl * k_ff * cos_psi) / denom;
        /* 相位裕度软拐点 LQR 增益重构：常态增益区 100% 线性无损直通，当菜单“参数拉满”（极高 Ky / Kpsi）时，
         * 在临界无超调带宽处平滑软饱和进入最优甜点区（K1→28, K2→17.5），既拉满过弯咬合力又零延迟震荡！ */
        {
            float fd_loop = (r->vision_frame_dt > 0.008f && r->vision_frame_dt <= 0.12f)
                          ? r->vision_frame_dt : 0.020f;
            float tau_loop = fminf(0.100f, fmaxf(0.042f, fd_loop + 0.020f));
            float k1_raw = TRACK_LQR_K1_GAIN_SCALE * k_y;
            float k1_knee = 22.0f;
            float k1_head = fmaxf(4.0f, (0.72f / (fmaxf(0.70f, v_for_ctrl) * tau_loop * tau_loop)) - k1_knee);
            float k2_cap = fmaxf(13.5f, 0.96f / tau_loop);
            if (k1_raw <= k1_knee)
            {
                lqr_k1 = k1_raw;
            }
            else
            {
                float ex = k1_raw - k1_knee;
                lqr_k1 = k1_knee + (ex * k1_head) / (ex + k1_head);
            }
            lqr_k2 = sqrtf(0.5f * k_psi * k_psi + 2.0f * v_for_ctrl * lqr_k1);
            if (lqr_k2 > k2_cap) lqr_k2 = k2_cap;
        }
        omega_target = omega_ff - lqr_k1 * lat_clamped - lqr_k2 * psi_clamped;
        r->heading_err = -psi_clamped;
        return make_drive(r, speed, omega_target, gyro, gyro_ok, dt);
    }
    {
        const TrackNavParams *np = active_nav_params(r);
        /* 转向仍用 curve_cmd；降速档位只看近端预瞄点的真实道路曲率
         * （bit5，缺失时回退 curve_cmd），bit6 远端另做提前制动包络。 */
        float abs_k = fabsf(speed_road_curvature(r));
        /* 回退分支同样用远端预瞄提前降速，但不改变 steering 使用的 curve_cmd。 */
        float v_des = speed;
        float accel_up = active_accel_up_mps2(r);
        float decel_down = TRACK_DECEL_DOWN_MPS2;
        float omega_v;
        float v_eff;
        float omega_target;

#if TRACK_ZEBRA_SLOW_ENABLE
        if (r->zebra_active)
        {
            decel_down = fmaxf(decel_down, TRACK_ZEBRA_DECEL_MPS2);
        }
#endif
        if (r->obs_approach == TRACK_APPROACH_RED)
        {
            decel_down = fmaxf(decel_down, TRACK_ZEBRA_DECEL_MPS2);
        }
        else if (r->obs_approach == TRACK_APPROACH_YELLOW)
        {
            decel_down = fmaxf(decel_down, TRACK_YELLOW_DECEL_MPS2);
        }
        decel_down = fmaxf(decel_down, sudoku_decel_floor(r));
        if (r->ring_failsafe == 1U || r->vis_fs_state == 1U || !measured_road)
        {
            decel_down = fmaxf(decel_down, TRACK_RING_FS_DECEL_MPS2);
        }

        /* 连续曲率速度包络 + 摩擦圆保护下的过弯心提前开油（与 LQR 分支严格同步）： */
        if (np->curve_slow_enable && !r->ring_active)
        {
            float k_cur_eff = fabsf(speed_k_current);
            float k_body = (gyro_ok && isfinite(gyro) && r->v_meas_mps > 0.35f)
                         ? (fabsf(gyro) / r->v_meas_mps)
                         : fabsf(r->curve_cmd);
            if (abs_k < TRACK_APEX_EXIT_CURVE_RATIO * k_cur_eff &&
                k_body < 0.85f * k_cur_eff)
            {
                float k_blend = (1.0f - TRACK_APEX_EXIT_NEAR_WEIGHT) * k_cur_eff
                              + TRACK_APEX_EXIT_NEAR_WEIGHT * abs_k;
                k_cur_eff = fmaxf(k_blend, 0.88f * k_body);
            }
            v_des = preview_brake_limit(v_des, k_cur_eff, 0.0f, np, r);
            v_des = preview_brake_limit(v_des, abs_k, speed_preview_near_m, np, r);
            if (r->far_curve_valid)
            {
                v_des = preview_brake_limit(v_des, r->curve_far, speed_preview_far_m, np, r);
            }
            /* 近端预瞄已经看进弯道、距离进入 0.80 m 窗口：硬刹到 v_corner。 */
            v_des = precorner_brake_limit(v_des, abs_k, speed_preview_near_m, np, r);
            if (r->far_curve_valid)
            {
                v_des = precorner_brake_limit(v_des, r->curve_far, speed_preview_far_m, np, r);
            }
        }
        v_des = frame_travel_limit(r, v_des);
        if (!r->speed_ramp_init)
        {
            r->speed_cmd = v_des;
            r->speed_ramp_init = 1U;
        }
        else
        {
            float max_up = accel_up * dt;
            float max_down = decel_down * dt;
            if (v_des > r->speed_cmd + max_up) r->speed_cmd += max_up;
            else if (v_des < r->speed_cmd - max_down) r->speed_cmd -= max_down;
            else r->speed_cmd = v_des;
        }
        speed = r->speed_cmd;
        /* 用实测车速计算 ω = v·κ：刹车进弯时指令速度已经先降，而车实际还在
         * 0.9 m/s 以上；若继续用 speed_cmd（旧逻辑只在 v_meas<speed 时才用
         * 实测），角速度会少 20~30%，等效曲率从 4.8 掉到 3.5，表现就是入弯
         * 转不够、外抛丢线。LQR 分支一直使用 v_meas，这里与之对齐。 */
        v_eff = (r->distance >= 0.15f && r->v_meas_mps > 0.15f)
              ? r->v_meas_mps : speed;
        /* 视觉恢复起步 450 ms 对齐窗：当车刚从低速/刹停见到双边弯道时，
         * 保证转向计算的有效速度不低于 0.34 m/s，立刻输出果断差速把车头拉回中线，
         * 杜绝起步阶段 ω=0.05*κ 软绵绵只“微微摆个头”随后斜冲出赛道！ */
        if (r->recover_boost_until_ms != 0U &&
            (int32_t)(r->recover_boost_until_ms - now) > 0 &&
            fabsf(r->curve_cmd) >= 0.40f &&
            v_eff < TRACK_RECOVER_STEER_V_MIN_MPS)
        {
            v_eff = TRACK_RECOVER_STEER_V_MIN_MPS;
        }
        /* 始终按实际线速度算 ω=v·κ（旧等效曲率保留比例已固定为 0），
         * 不再随急弯降速开关切换。 */
        omega_v = v_eff;
        omega_target = omega_v * r->curve_cmd;
#if TRACK_HEADING_LOCK_ENABLE
        if (r->vis_pred_active && Track_ActiveYawEnable(r) && gyro_ok &&
            isfinite(gyro) && speed >= TRACK_YAW_MIN_SPEED_MPS)
        {
            uint32_t pred_ms = (now >= r->vis_pred_start_ms) ? (now - r->vis_pred_start_ms) : 0U;
            float pred_ds = fmaxf(0.0f, r->distance - r->vis_pred_start_dist);
            uint32_t pred_max_ms = (r->vis_pred_mode == 3U) ? TRACK_RING_FS_BLIND_MAX_MS : TRACK_PRED_MAX_MS;
            float pred_max_m = (r->vis_pred_mode == 3U) ? TRACK_RING_FS_BLIND_MAX_M : TRACK_PRED_MAX_M;
            if (pred_ms < pred_max_ms && pred_ds < pred_max_m)
            {
                /* 200 Hz 陀螺前瞻航向闭环：沿等半径圆弧/环岛出环预测参考航向 ψ_ref 精确锁舵；
                 * 急弯/环岛模式保护转向地板 (>= 0.75 * v·κ)，防止入弯制动瞬态反推车头外抛！ */
                float heading_kp = (float)(r->ring_active ? active_ring_params(r)->k_psi_x100 : np->heading_kp_x100) * 0.01f;
                float omega_base = omega_target;
                r->heading_err = limit(r->vis_pred_ref_yaw - r->yaw, TRACK_HEADING_ERR_LIMIT_RAD);
                omega_target += heading_kp * r->heading_err;
                if (r->vis_pred_mode >= 2U && fabsf(omega_base) > 0.05f)
                {
                    if (omega_base > 0.0f && omega_target < 0.75f * omega_base)
                        omega_target = 0.75f * omega_base;
                    else if (omega_base < 0.0f && omega_target > 0.75f * omega_base)
                        omega_target = 0.75f * omega_base;
                }
            }
            else
            {
                r->anchor_valid = 0U;
            }
        }
        else if (curve_lost ||
            (!road && r->have_curve &&
             (uint32_t)(now - r->last_curve_ms) >= TRACK_CURVE_HOLD_ANCHOR_MS))
        {
            r->anchor_valid = 0U;
        }
        else if (r->anchor_valid && Track_ActiveYawEnable(r) && gyro_ok &&
                 isfinite(gyro) && speed >= TRACK_YAW_MIN_SPEED_MPS)
        {
            /* 因果历史曲率积分航向锁：
             *   Δψ_ideal = (收帧时刻已执行曲率航向 - 拍照时刻已执行曲率航向) + k_eff · 收帧后帧间续行里程
             * 彻底消除出弯收到直道新帧时用 k_new=0 回乘过去 40 ms 弯内里程引发的猛烈反向反打抽搐！ */
            float k_eff = (v_eff > 0.05f) ? (omega_v / v_eff) * r->curve_cmd : r->curve_cmd;
            float lag_cmd_dyaw = r->anchor_rx_cmd_yaw - r->anchor_cmd_yaw;
            float coast_ds = fmaxf(0.0f, r->distance - r->anchor_rx_dist);
            float ideal_dyaw = lag_cmd_dyaw + k_eff * coast_ds;
            float actual_dyaw = r->yaw - r->anchor_yaw;
            float heading_kp = (float)(r->ring_active ? active_ring_params(r)->k_psi_x100 : np->heading_kp_x100) * 0.01f;
            r->heading_err = limit(ideal_dyaw - actual_dyaw, TRACK_HEADING_ERR_LIMIT_RAD);
            omega_target += heading_kp * r->heading_err;
        }
#endif
        return make_drive(r, speed, omega_target, gyro, gyro_ok, dt);
    }
}
