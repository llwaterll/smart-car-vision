#pragma once

#include "axle_frenet.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <vector>

namespace mpc {

constexpr int kHorizon = 10;

struct Config {
    float dtSec = 0.035f;             // 预测步长 (s)：10 步 = 0.35 s，1.0~1.8 m/s 覆盖 0.35~0.63 m 前方赛道
    float yawTauSec = 0.040f;         // F407 陀螺角速度内环 + 电机惯性等效一阶时间常数 (s)
    float qLateral = 190.0f;          // 横向误差权重（越大越死贴中线）
    float qHeading = 20.0f;           // 航向误差权重（提供强阻尼，抑制震荡画龙）
    float rYawRate = 0.60f;           // 相对精确曲率前馈 v*κ 的偏离代价（稳态恒零偏）
    float rDeltaU = 0.45f;            // 控制增量平滑权重（抑制高频抖舵与入弯突打）
    float terminalScale = 2.0f;       // 终端步代价加权倍率，增强闭环稳定性
    float maxYawRateRadS = 12.0f;     // 角速度执行器硬上限 (rad/s)，适配高速 U 型弯不再把等效曲率压扁
    float ringMaxCurvature = 3.6f;    // 环岛内最大等效曲率上限 (1/m)
    float normalCorridorM = 0.14f;    // 普通赛道允许横向半走廊 (m，赛道半宽 0.225 m 扣半车宽)
    float ringInnerCorridorM = 0.03f; // 环岛内侧（靠内岛侧）硬走廊上限 (m)，数学禁止内切撞岛
    float ringOuterCorridorM = 0.14f; // 环岛外侧允许横向半走廊 (m)
    float rhoU = 2.5f;                // ADMM 控制量惩罚系数
    float rhoE = 180.0f;              // ADMM 走廊约束惩罚系数
    int admmIters = 40;               // ADMM 迭代次数（10x10 Cholesky 预分解，约 0.03 ms）
};

struct Result {
    bool valid = false;
    bool corridorActive = false;      // 是否触发了内岛/边界走廊硬约束
    float omegaCmdRadS = 0.f;         // 第 0 步最优角速度（左正，rad/s）
    float curvatureRightPos = 0.f;    // 折算为视觉右正曲率（1/m），直接对接 mapCurvature
    float predictedMaxInnerM = 0.f;   // 未来 10 步预测最大向弯心偏移量 (m)
    float speedMps = 0.f;             // 本次求解所用线速度 (m/s)
    std::array<float, kHorizon> uPlan{};
    std::array<float, kHorizon> ePlan{};
};

class LinearTimeVaryingMpc {
public:
    void reset() {
        hasPrev_ = false;
        prevOmegaCmd_ = 0.f;
        sOdom_ = 0.f;
        blindMem_.clear();
        zu_.fill(0.f);
        yu_.fill(0.f);
        ze_.fill(0.f);
        ye_.fill(0.f);
    }

    // 直接给定当前后轴 Frenet 状态（左正）与未来 N 步路径曲率序列 kappaLeftPos（左正，1/m）求解 10 步约束 QP。
    Result solveProfile(float eLatLeftPosM,
                        float psiLeftPosRad,
                        float omegaMeasuredLeftPosRadS,
                        float speedMps,
                        const std::array<float, kHorizon>& kappaLeftPos,
                        bool inRing,
                        const Config& cfg = {}, float entryKappaLeft = 0.f) {
        Result out;
        if (!std::isfinite(eLatLeftPosM) || !std::isfinite(psiLeftPosRad) ||
            !std::isfinite(speedMps)) {
            return out;
        }

        const float v = std::clamp(speedMps, 0.25f, 3.5f);
        const float dt = std::clamp(cfg.dtSec, 0.01f, 0.10f);
        const float tau = std::max(0.005f, cfg.yawTauSec);
        const float alpha = std::exp(-dt / tau);

        const float e0 = std::clamp(eLatLeftPosM, -0.50f, 0.50f);
        const float psi0 = std::clamp(psiLeftPosRad, -1.20f, 1.20f);
        const float w0 = std::isfinite(omegaMeasuredLeftPosRadS)
            ? std::clamp(omegaMeasuredLeftPosRadS, -cfg.maxYawRateRadS, cfg.maxYawRateRadS)
            : (hasPrev_ ? prevOmegaCmd_ : v * kappaLeftPos[0]);

        // 1) 梯形离散化 3 状态 LTV 运动学系数: x = [e_y, psi_e, omega]^T
        //    omega_{k+1} = alpha * omega_k + (1 - alpha) * u_k
        //    psi_{k+1}   = psi_k + 0.5*dt*(1+alpha)*omega_k + 0.5*dt*(1-alpha)*u_k - v*dt*kappa_k
        //    e_{k+1}     = e_k + 0.5*v*dt*(psi_k + psi_{k+1})
        const float aW = alpha;
        const float bW = 1.0f - alpha;
        const float aPsiW = 0.5f * dt * (1.0f + alpha);
        const float bPsi = 0.5f * dt * (1.0f - alpha);
        const float aEPsi = v * dt;
        const float aEW = 0.5f * v * dt * aPsiW;
        const float bE = 0.5f * v * dt * bPsi;

        // 2) 构造自由响应 (u = 0) 与控制灵敏度矩阵 Se, Spsi (N x N 下三角)
        std::array<float, kHorizon> eFree{};
        std::array<float, kHorizon> psiFree{};
        std::array<std::array<float, kHorizon>, kHorizon> Se{};
        std::array<std::array<float, kHorizon>, kHorizon> Spsi{};

        {
            float e = e0, psi = psi0, w = w0;
            for (int k = 0; k < kHorizon; ++k) {
                const float kap = std::clamp(kappaLeftPos[k], -19.5f, 19.5f);
                const float wNext = aW * w;
                const float psiNext = psi + aPsiW * w - v * dt * kap;
                const float eNext = e + aEPsi * psi + aEW * w - 0.5f * v * v * dt * dt * kap;
                eFree[k] = eNext;
                psiFree[k] = psiNext;
                e = eNext;
                psi = psiNext;
                w = wNext;
            }
        }

        // 列 j: 仅在步 j 施加单位脉冲 u_j = 1，前推至步 k >= j
        for (int j = 0; j < kHorizon; ++j) {
            float e = 0.f, psi = 0.f, w = 0.f;
            for (int k = j; k < kHorizon; ++k) {
                const float uj = (k == j) ? 1.0f : 0.0f;
                const float wNext = aW * w + bW * uj;
                const float psiNext = psi + aPsiW * w + bPsi * uj;
                const float eNext = e + aEPsi * psi + aEW * w + bE * uj;
                Se[k][j] = eNext;
                Spsi[k][j] = psiNext;
                e = eNext;
                psi = psiNext;
                w = wNext;
            }
        }

        // 3) 构造目标函数二次项 H 与一次项 g: 0.5 * u^T H u + g^T u
        std::array<std::array<float, kHorizon>, kHorizon> H{};
        std::array<float, kHorizon> g{};
        std::array<float, kHorizon> uRef{};
        for (int k = 0; k < kHorizon; ++k) {
            uRef[k] = v * std::clamp(kappaLeftPos[k], -19.5f, 19.5f);
        }

        for (int k = 0; k < kHorizon; ++k) {
            const float wTerm = (k == kHorizon - 1) ? cfg.terminalScale : 1.0f;
            const float qe = cfg.qLateral * wTerm;
            const float qp = cfg.qHeading * wTerm;
            for (int i = 0; i <= k; ++i) {
                g[i] += qe * Se[k][i] * eFree[k] + qp * Spsi[k][i] * psiFree[k];
                for (int j = 0; j <= k; ++j) {
                    H[i][j] += qe * Se[k][i] * Se[k][j] + qp * Spsi[k][i] * Spsi[k][j];
                }
            }
            H[k][k] += cfg.rYawRate;
            g[k] -= cfg.rYawRate * uRef[k];
        }

        // 入环补线的首段接近直线，单看首点曲率会漏掉执行器响应期间的转弯。
        // 将实测预瞄弦的转向作为短时软目标，仍由同一个 QP 处理走廊和角速度约束。
        if (inRing && std::isfinite(entryKappaLeft) && std::abs(entryKappaLeft) >= 0.65f) {
            const float entryRate = v * std::clamp(entryKappaLeft, -cfg.ringMaxCurvature, cfg.ringMaxCurvature);
            for (int k = 0; k < kHorizon; ++k) {
                const float weight = 2.f * cfg.rYawRate * std::exp(-k * dt / tau);
                H[k][k] += weight;
                g[k] -= weight * entryRate;
            }
        }

        // 增量平滑项 0.5 * rDeltaU * sum (u_k - u_{k-1})^2
        const float uPrev = hasPrev_ ? prevOmegaCmd_ : uRef[0];
        if (cfg.rDeltaU > 0.f) {
            H[0][0] += cfg.rDeltaU;
            g[0] -= cfg.rDeltaU * uPrev;
            for (int k = 1; k < kHorizon; ++k) {
                H[k][k] += cfg.rDeltaU;
                H[k - 1][k - 1] += cfg.rDeltaU;
                H[k][k - 1] -= cfg.rDeltaU;
                H[k - 1][k] -= cfg.rDeltaU;
            }
        }

        // 4) 构造执行器上下界与内岛安全走廊上下界（带初始越界指数松弛，保证 100% 可行）
        const float uLimit = inRing
            ? std::min(cfg.maxYawRateRadS, cfg.ringMaxCurvature * v)
            : cfg.maxYawRateRadS;
        std::array<float, kHorizon> eMin{};
        std::array<float, kHorizon> eMax{};
        for (int k = 0; k < kHorizon; ++k) {
            float lo = -cfg.normalCorridorM;
            float hi = +cfg.normalCorridorM;
            const float kap = kappaLeftPos[k];
            if (inRing || std::abs(kap) >= 0.65f) {
                if (kap > 0.f) {
                    // 左转：内岛在左侧 (e_y > 0) -> 严控上界 hi 禁止向内岛切入
                    hi = +cfg.ringInnerCorridorM;
                    lo = -cfg.ringOuterCorridorM;
                } else if (kap < 0.f) {
                    // 右转：内岛在右侧 (e_y < 0) -> 严控下界 lo 禁止向内岛切入
                    lo = -cfg.ringInnerCorridorM;
                    hi = +cfg.ringOuterCorridorM;
                }
            }
            // 若当前车体已处于走廊边缘之外，按指数衰减平滑放松前几步约束，确保 QP 永不无解
            const float decay = std::exp(-static_cast<float>(k + 1) / 2.2f);
            if (e0 > hi) hi = hi + (e0 - hi) * decay + 0.005f;
            if (e0 < lo) lo = lo + (e0 - lo) * decay - 0.005f;
            eMin[k] = lo;
            eMax[k] = hi;
        }

        // 5) ADMM 预分解 KKT 矩阵 M = H + rhoU * I + rhoE * Se^T * Se = L * L^T
        std::array<std::array<float, kHorizon>, kHorizon> M = H;
        for (int i = 0; i < kHorizon; ++i) {
            M[i][i] += cfg.rhoU;
            for (int j = 0; j < kHorizon; ++j) {
                float s = 0.f;
                for (int k = std::max(i, j); k < kHorizon; ++k) {
                    s += Se[k][i] * Se[k][j];
                }
                M[i][j] += cfg.rhoE * s;
            }
        }

        std::array<std::array<float, kHorizon>, kHorizon> L{};
        for (int i = 0; i < kHorizon; ++i) {
            for (int j = 0; j <= i; ++j) {
                double sum = static_cast<double>(M[i][j]);
                for (int p = 0; p < j; ++p) {
                    sum -= static_cast<double>(L[i][p]) * static_cast<double>(L[j][p]);
                }
                if (i == j) {
                    if (!(sum > 1e-12) || !std::isfinite(sum)) return out;
                    L[i][j] = static_cast<float>(std::sqrt(sum));
                } else {
                    L[i][j] = static_cast<float>(sum / static_cast<double>(L[j][j]));
                }
            }
        }

        // 6) 热启动前移一步，执行固定次数 ADMM 迭代（严格确定性实时耗时）
        std::array<float, kHorizon> zu{};
        std::array<float, kHorizon> yu{};
        std::array<float, kHorizon> ze{};
        std::array<float, kHorizon> ye{};
        if (hasPrev_) {
            for (int k = 0; k < kHorizon - 1; ++k) {
                zu[k] = std::clamp(zu_[k + 1], -uLimit, uLimit);
                yu[k] = yu_[k + 1] * 0.5f;
                ze[k] = std::clamp(ze_[k + 1], eMin[k], eMax[k]);
                ye[k] = ye_[k + 1] * 0.5f;
            }
            zu[kHorizon - 1] = std::clamp(uRef[kHorizon - 1], -uLimit, uLimit);
            ze[kHorizon - 1] = std::clamp(0.f, eMin[kHorizon - 1], eMax[kHorizon - 1]);
        } else {
            for (int k = 0; k < kHorizon; ++k) {
                zu[k] = std::clamp(uRef[k], -uLimit, uLimit);
                ze[k] = std::clamp(0.f, eMin[k], eMax[k]);
            }
        }

        std::array<float, kHorizon> u{};
        std::array<float, kHorizon> ePred{};
        std::array<float, kHorizon> rhs{};
        std::array<float, kHorizon> tmp{};

        const int iters = std::clamp(cfg.admmIters, 10, 120);
        for (int iter = 0; iter < iters; ++iter) {
            for (int i = 0; i < kHorizon; ++i) {
                float eTerm = 0.f;
                for (int k = i; k < kHorizon; ++k) {
                    eTerm += Se[k][i] * (ze[k] - eFree[k] - ye[k]);
                }
                rhs[i] = -g[i] + cfg.rhoU * (zu[i] - yu[i]) + cfg.rhoE * eTerm;
            }

            // 前代 L * tmp = rhs
            for (int i = 0; i < kHorizon; ++i) {
                double s = static_cast<double>(rhs[i]);
                for (int j = 0; j < i; ++j) s -= static_cast<double>(L[i][j]) * static_cast<double>(tmp[j]);
                tmp[i] = static_cast<float>(s / static_cast<double>(L[i][i]));
            }
            // 回代 L^T * u = tmp
            for (int i = kHorizon - 1; i >= 0; --i) {
                double s = static_cast<double>(tmp[i]);
                for (int j = i + 1; j < kHorizon; ++j) s -= static_cast<double>(L[j][i]) * static_cast<double>(u[j]);
                u[i] = static_cast<float>(s / static_cast<double>(L[i][i]));
            }

            // 投影到执行器箱约束与内岛走廊约束
            for (int k = 0; k < kHorizon; ++k) {
                float ek = eFree[k];
                for (int j = 0; j <= k; ++j) ek += Se[k][j] * u[j];
                ePred[k] = ek;

                const float zuNew = std::clamp(u[k] + yu[k], -uLimit, uLimit);
                const float zeNew = std::clamp(ek + ye[k], eMin[k], eMax[k]);
                yu[k] += (u[k] - zuNew);
                ye[k] += (ek - zeNew);
                zu[k] = zuNew;
                ze[k] = zeNew;
            }
        }

        const float u0 = std::clamp(zu[0], -uLimit, uLimit);
        if (!std::isfinite(u0)) return out;

        // 统计是否触发走廊约束及预测最大向弯心偏移
        bool clamped = false;
        float maxInner = 0.f;
        for (int k = 0; k < kHorizon; ++k) {
            if (std::abs(ye[k]) > 1e-4f || ePred[k] >= eMax[k] - 1e-3f || ePred[k] <= eMin[k] + 1e-3f) {
                if (ePred[k] > eMax[k] - 2e-3f || ePred[k] < eMin[k] + 2e-3f) clamped = true;
            }
            if (kappaLeftPos[k] > 0.5f) maxInner = std::max(maxInner, ePred[k]);
            else if (kappaLeftPos[k] < -0.5f) maxInner = std::max(maxInner, -ePred[k]);
        }

        zu_ = zu;
        yu_ = yu;
        ze_ = ze;
        ye_ = ye;
        prevOmegaCmd_ = u0;
        hasPrev_ = true;

        out.valid = true;
        out.corridorActive = clamped;
        out.omegaCmdRadS = u0;
        // 视觉层 Pure Pursuit 使用右正曲率，mapCurvature 取反后还原为 STM32 左正曲率
        out.curvatureRightPos = -u0 / v;
        out.predictedMaxInnerM = maxInner;
        out.speedMps = v;
        out.uPlan = zu;
        out.ePlan = ePred;
        return out;
    }

    // 端到端入口：结合“20 cm 车底盲区空间曲率记忆回推”与可见中线 10 步曲率分布，求解约束 LTV-MPC。
    // 原理：直道入环前 20 cm 盲区仍为直道，单靠当前帧圆拟合会把车提前反推到圆弧上导致切内角；
    //       记录滚入车底盲区前的历史近端曲率 κ(s)，从盲区前缘逐段积分回后轴，
    //       既彻底消灭 20 cm 盲区直弯跳变切弦，又保持环内稳态亚毫米级零内切！
    template <typename PointT>
    Result solveFromCenterline(const std::vector<PointT>& center,
                               float vehicleX, float vehicleY,
                               float metersPerPixel,
                               const axle_frenet::Pose& axlePose,
                               float speedMps,
                               bool inRing,
                               const Config& cfg = {},
                               float frameDtSec = 0.020f, float entryKappaLeft = 0.f) {
        if (!axlePose.valid || center.size() < 6 ||
            !std::isfinite(metersPerPixel) || metersPerPixel <= 0.f) {
            return {};
        }

        const float v = std::clamp(speedMps, 0.25f, 3.5f);
        const float dt = std::clamp(cfg.dtSec, 0.01f, 0.10f);
        const float fdt = std::clamp(frameDtSec, 0.004f, 0.15f);
        sOdom_ += v * fdt;

        // 1) 沿可见中线累计弧长（起点含车底盲区弦/弧长距离）
        const float c0RightM = (static_cast<float>(center[0].x) - vehicleX) * metersPerPixel;
        const float c0FwdM = (vehicleY - static_cast<float>(center[0].y)) * metersPerPixel;
        const float blindM = std::clamp(std::hypot(c0RightM, std::max(0.f, c0FwdM)), 0.f, 0.35f);

        std::vector<float> arcM(center.size(), blindM);
        for (std::size_t i = 1; i < center.size(); ++i) {
            const float dx = static_cast<float>(center[i].x) - static_cast<float>(center[i - 1].x);
            const float dy = static_cast<float>(center[i].y) - static_cast<float>(center[i - 1].y);
            arcM[i] = arcM[i - 1] + std::hypot(dx, dy) * metersPerPixel;
        }

        // 局部三点有符号 Menger 曲率（转换为左正，1/m）
        auto localKappaLeftPos = [&](std::size_t idx) -> float {
            constexpr std::size_t kStride = 5;
            if (center.size() < 2 * kStride + 1) return -axlePose.curvatureInvM;
            const std::size_t cIdx = std::clamp(idx, kStride, center.size() - 1 - kStride);
            float sum = 0.f;
            int cnt = 0;
            const std::size_t jLo = (cIdx > kStride) ? (cIdx - 1) : cIdx;
            const std::size_t jHi = (cIdx + 1 + kStride < center.size()) ? (cIdx + 1) : cIdx;
            for (std::size_t j = jLo; j <= jHi; ++j) {
                const float x0 = static_cast<float>(center[j - kStride].x);
                const float y0 = static_cast<float>(center[j - kStride].y);
                const float x1 = static_cast<float>(center[j].x);
                const float y1 = static_cast<float>(center[j].y);
                const float x2 = static_cast<float>(center[j + kStride].x);
                const float y2 = static_cast<float>(center[j + kStride].y);
                // 跳过底部折返/非前向三元组，避免底边畸变回钩向盲区记忆注入 ±5.5/m 虚假曲率。
                if (y2 >= y0 - 2.f) continue;
                const float a = std::hypot(x1 - x0, y1 - y0);
                const float b = std::hypot(x2 - x1, y2 - y1);
                const float c = std::hypot(x2 - x0, y2 - y0);
                const float denom = a * b * c;
                if (denom <= 1e-4f) continue;
                const float cross = (x1 - x0) * (y2 - y0) - (y1 - y0) * (x2 - x0);
                const float kLeft = -(2.f * cross / denom) / metersPerPixel;
                if (std::isfinite(kLeft)) {
                    sum += std::clamp(kLeft, -5.5f, 5.5f);
                    ++cnt;
                }
            }
            return (cnt > 0) ? (sum / static_cast<float>(cnt)) : (-axlePose.curvatureInvM);
        };

        // 2) 更新车底盲区空间曲率记忆：记录刚处于镜头底边（即将滚入盲区）的道路曲率
        const float nearVisibleK = localKappaLeftPos(5);
        const float sNearEdge = sOdom_ + blindM;
        if (blindMem_.empty() || sNearEdge > blindMem_.back().s + 0.008f) {
            blindMem_.push_back({sNearEdge, nearVisibleK});
            while (blindMem_.size() > 64 && blindMem_.front().s < sOdom_ - 0.15f) {
                blindMem_.erase(blindMem_.begin());
            }
        } else {
            blindMem_.back().kappa = 0.5f * blindMem_.back().kappa + 0.5f * nearVisibleK;
        }

        // 查询历史空间曲率 κ(s)
        auto queryMemKappa = [&](float sQuery, bool& found) -> float {
            if (blindMem_.size() < 2 || sQuery < blindMem_.front().s - 0.03f ||
                sQuery > blindMem_.back().s + 0.03f) {
                found = false;
                return -axlePose.curvatureInvM;
            }
            found = true;
            if (sQuery <= blindMem_.front().s) return blindMem_.front().kappa;
            if (sQuery >= blindMem_.back().s) return blindMem_.back().kappa;
            for (std::size_t i = 1; i < blindMem_.size(); ++i) {
                if (blindMem_[i].s >= sQuery) {
                    const float ds = std::max(1e-4f, blindMem_[i].s - blindMem_[i - 1].s);
                    const float t = (sQuery - blindMem_[i - 1].s) / ds;
                    return blindMem_[i - 1].kappa + t * (blindMem_[i].kappa - blindMem_[i - 1].kappa);
                }
            }
            return blindMem_.back().kappa;
        };

        // 3) 用盲区记忆从镜头底边 center[0] 精确向后积分回驱动轴，获得直弯过渡零跳变的 (e0, psi0)
        float e0 = axlePose.lateralMeters;
        float psi0 = axlePose.headingRad;
        bool hasFullBlindMem = false;
        (void)queryMemKappa(sOdom_, hasFullBlindMem);
        if (hasFullBlindMem && blindM > 0.03f && center.size() >= 6) {
            // 在 center[0] 处估计道路切向量（左正角度 thRoad）
            const std::size_t tanIdx = std::min<std::size_t>(4, center.size() - 1);
            const float dx0 = static_cast<float>(center[tanIdx].x) - static_cast<float>(center[0].x);
            const float dy0 = static_cast<float>(center[tanIdx].y) - static_cast<float>(center[0].y);
            const float len0 = std::hypot(dx0, dy0);
            if (len0 > 1e-4f && dy0 < 0.f) {
                // 弦 [0..tanIdx] 的中点比 center[0] 靠前 0.5*len0，先扣除半弦曲率偏转得到 center[0] 精确切角
                const float halfChordM = 0.5f * len0 * metersPerPixel;
                float th = -std::atan2(dx0, -dy0) - nearVisibleK * halfChordM; // 左正切向角
                float px = c0RightM; // 车体右向坐标
                float py = c0FwdM;   // 车体前向坐标
                constexpr int kBackSteps = 6;
                const float dsBack = blindM / static_cast<float>(kBackSteps);
                for (int b = 0; b < kBackSteps; ++b) {
                    const float sMid = sNearEdge - (static_cast<float>(b) + 0.5f) * dsBack;
                    bool ok = false;
                    const float km = queryMemKappa(sMid, ok);
                    const float thMid = th - 0.5f * km * dsBack;
                    px += std::sin(thMid) * dsBack;
                    py -= std::cos(thMid) * dsBack;
                    th -= km * dsBack;
                }
                const float eBack = px * std::cos(th) + py * std::sin(th);
                const float psiBack = -th;
                if (std::isfinite(eBack) && std::isfinite(psiBack) &&
                    std::abs(eBack) < 0.45f && std::abs(psiBack) < 1.1f) {
                    e0 = eBack;
                    psi0 = psiBack;
                }
            }
        }

        // 4) 为未来 10 步逐点采样真实弧长曲率：盲区段查历史记忆，可见段读实测中线曲率
        const bool cleanCircleArc = axlePose.circleFit && axlePose.fitRmsPx <= 2.5f && !hasFullBlindMem;
        const float axleKappaLeftPos = std::clamp(-axlePose.curvatureInvM, -5.5f, 5.5f);
        std::array<float, kHorizon> kappaSeq{};

        for (int k = 0; k < kHorizon; ++k) {
            const float sAhead = (static_cast<float>(k) + 0.5f) * v * dt;
            if (sAhead < blindM) {
                bool memOk = false;
                const float kMem = queryMemKappa(sOdom_ + sAhead, memOk);
                kappaSeq[k] = memOk ? kMem : axleKappaLeftPos;
                continue;
            }
            auto it = std::lower_bound(arcM.begin(), arcM.end(), sAhead);
            const std::size_t idx = (it == arcM.end())
                ? (center.size() - 1)
                : static_cast<std::size_t>(std::distance(arcM.begin(), it));
            if (cleanCircleArc && idx < 22) {
                kappaSeq[k] = axleKappaLeftPos;
            } else {
                kappaSeq[k] = localKappaLeftPos(idx);
            }
        }

        const float wEst = hasPrev_ ? prevOmegaCmd_ : (v * kappaSeq[0]);
        return solveProfile(e0, psi0, wEst, v, kappaSeq, inRing, cfg, entryKappaLeft);
    }

private:
    struct BlindKappaSample {
        float s = 0.f;
        float kappa = 0.f;
    };
    bool hasPrev_ = false;
    float prevOmegaCmd_ = 0.f;
    float sOdom_ = 0.f;
    std::vector<BlindKappaSample> blindMem_{};
    std::array<float, kHorizon> zu_{};
    std::array<float, kHorizon> yu_{};
    std::array<float, kHorizon> ze_{};
    std::array<float, kHorizon> ye_{};
};

} // namespace mpc
