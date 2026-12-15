#pragma once

#include <opencv2/opencv.hpp>
#include <cmath>
#include <vector>
#include <limits>
#include <iostream>
#include <algorithm>
#include "axle_frenet.hpp"
#include "track_config.hpp"

#ifdef VISION_USE_EXTERN_TABLES
extern const float UndistInverseMapH[480][640];
extern const float UndistInverseMapW[480][640];
#else
#include "calibration/UndistInverseMapH.txt"
#include "calibration/UndistInverseMapW.txt"
#endif
//本头文件中有一些鸟瞰图处理的函数，包括逆透视、绘制边线、平滑、重采样、寻找中线、寻找预瞄点、计算预瞄角度、计算转角度数、寻找角点和检测十字路口
namespace bird {

    constexpr int kInputWidth  = config::kInputWidth;
    constexpr int kInputHeight = config::kInputHeight;

    constexpr int kWidth  = 640;
    constexpr int kHeight = 480;

    // 阶段 1：将原始图像的边线点查表映射到去畸变鸟瞰坐标；标定表需匹配
    // 当前相机、分辨率与安装姿态，坐标超界或无效的点会被丢弃。
    // 原始图像边线点 -> 去畸变后的鸟瞰坐标。
    inline void transformPoints(const std::vector<cv::Point>& src, std::vector<cv::Point2f>& dst) {
        dst.clear();
        dst.reserve(src.size());
        for (const cv::Point& p : src) {
            if (p.x < 0 || p.x >= kInputWidth || p.y < 0 || p.y >= kInputHeight) continue;
            const float x = UndistInverseMapW[p.y][p.x];
            const float y = UndistInverseMapH[p.y][p.x];
            if (std::isfinite(x) && std::isfinite(y)) dst.emplace_back(x, y);
        }
    }

    // 调试用反向 LUT：把鸟瞰坐标近似映射回原图，供 maze 画面显示中线。
    // 仅用于可视化，不参与控制；第一次调用建立一次 640x480 查表。
    struct ReverseLut {
        std::vector<cv::Point2f> source;
        ReverseLut() : source(static_cast<std::size_t>(kWidth * kHeight), cv::Point2f(-1.f, -1.f)) {
            std::vector<float> quality(source.size(), std::numeric_limits<float>::infinity());
            for (int y = 0; y < kInputHeight; ++y) for (int x = 0; x < kInputWidth; ++x) {
                const float bx = UndistInverseMapW[y][x], by = UndistInverseMapH[y][x];
                if (!(bx >= 0 && bx < kWidth && by >= 0 && by < kHeight)) continue;
                const int ix = cvRound(bx), iy = cvRound(by);
                if (ix >= kWidth || iy >= kHeight) continue;
                const std::size_t index = static_cast<std::size_t>(iy * kWidth + ix);
                // 多个原图像素落到同一格时，保留离鸟瞰格心最近的一个。
                const float dx = bx - ix, dy = by - iy;
                const float error = dx * dx + dy * dy;
                if (error < quality[index]) {
                    quality[index] = error;
                    source[index] = cv::Point2f(static_cast<float>(x), static_cast<float>(y));
                }
            }
        }
    };

    inline const ReverseLut& reverseLut() { static const ReverseLut lut; return lut; }

    inline cv::Point transformBirdPointToImage(const cv::Point2f& point) {
        if (!(point.x >= 0 && point.x < kWidth && point.y >= 0 && point.y < kHeight)) return {-1, -1};
        const int x = cvRound(point.x), y = cvRound(point.y);
        if (x >= kWidth || y >= kHeight) return {-1, -1};
        const auto& lut = reverseLut().source;
        const auto& exact = lut[static_cast<std::size_t>(y * kWidth + x)];
        if (exact.x >= 0) return {cvRound(exact.x), cvRound(exact.y)};

        // 离散查表在远端会留下空格。只在 5 个鸟瞰像素内找最近的有效映射。
        constexpr int radius = 5;
        float bestError = static_cast<float>(radius * radius);
        cv::Point best(-1, -1);
        for (int iy = std::max(0, y - radius); iy <= std::min(kHeight - 1, y + radius); ++iy) {
            for (int ix = std::max(0, x - radius); ix <= std::min(kWidth - 1, x + radius); ++ix) {
                const auto& candidate = lut[static_cast<std::size_t>(iy * kWidth + ix)];
                if (candidate.x < 0) continue;
                const int sx = cvRound(candidate.x), sy = cvRound(candidate.y);
                const float dx = UndistInverseMapW[sy][sx] - point.x;
                const float dy = UndistInverseMapH[sy][sx] - point.y;
                const float error = dx * dx + dy * dy;
                if (error <= bestError) {
                    bestError = error;
                    best = {sx, sy};
                }
            }
        }
        return best;
    }

    inline bool transformBirdPointsToImage(const std::vector<cv::Point2f>& src,
                                           std::vector<cv::Point>& dst) {
        dst.clear();
        dst.reserve(src.size());
        bool foundAny = false;
        for (const auto& point : src) {
            const auto projected = transformBirdPointToImage(point);
            foundAny |= projected.x >= 0;
            // 保留无效位置，绘图时在这里断开中线。
            dst.push_back(projected);
        }
        return foundAny;
    }

    // 这里只显示边线，不生成鸟瞰背景图。
    inline void drawPoints(cv::Mat& canvas, const std::vector<cv::Point2f>& points, const cv::Scalar& color) {
        for (const cv::Point2f& p : points) {
            if (p.x < 0 || p.x >= canvas.cols || p.y < 0 || p.y >= canvas.rows) continue;
            cv::circle(canvas, cv::Point(cvRound(p.x), cvRound(p.y)), 1, color, cv::FILLED);
        }
    }

    // 阶段 2：对鸟瞰边线做邻域加权平滑，压制像素抖动而尽量保留整体形状。
    inline std::vector<cv::Point2f> smoothPoints(const std::vector<cv::Point2f>& src, int radius = 2) {
        if (src.empty() || radius <= 0) return src;
        const int count = static_cast<int>(src.size());
        std::vector<cv::Point2f> dst;
        dst.reserve(src.size());
        for (int i = 0; i < count; ++i) {
            cv::Point2f sum(0.f, 0.f);
            float weightSum = 0.f;
            for (int offset = -radius; offset <= radius; ++offset) {
                const int index = std::clamp(i + offset, 0, count - 1);
                const float weight = static_cast<float>(radius + 1 - std::abs(offset));
                sum += src[index] * weight;
                weightSum += weight;
            }
            dst.push_back(sum * (1.f / weightSum));
        }
        return dst;
    }

    // 普通赛道入弯内切赛车线：按局部几何曲率把中线向弯内平移
    //   d(s) = clamp(gain * kappa_smooth(s), +-maxOffset)
    // 曲率和偏移都用约 smoothRadiusM 的半窗平滑，避免入/出弯跳变。
    // 坐标系：鸟瞰图 y 向下，前方为 -y；右转曲率为正，右法向 n=(-ty,tx) 指向弯内。
    inline std::vector<cv::Point2f> buildInsideRacingCenter(const std::vector<cv::Point2f>& src,
                                                            float metersPerPixel,
                                                            float curvatureGainM2 = 0.042f,
                                                            float maxOffsetM = 0.085f,
                                                            float smoothRadiusM = 0.15f) {
        if (src.size() < 7 || !std::isfinite(metersPerPixel) || metersPerPixel <= 0.f ||
            !std::isfinite(curvatureGainM2) || !std::isfinite(maxOffsetM) ||
            maxOffsetM <= 0.f || !std::isfinite(smoothRadiusM) || smoothRadiusM < 0.f) {
            return src;
        }
        const std::size_t n = src.size();
        auto wrap = [](float a) {
            while (a > static_cast<float>(CV_PI)) a -= 2.f * static_cast<float>(CV_PI);
            while (a < -static_cast<float>(CV_PI)) a += 2.f * static_cast<float>(CV_PI);
            return a;
        };
        std::vector<float> s(n, 0.f);
        for (std::size_t i = 1; i < n; ++i) {
            const float step = static_cast<float>(cv::norm(src[i] - src[i - 1]));
            if (!std::isfinite(step)) return src;
            s[i] = s[i - 1] + step;
        }
        if (!(s.back() > 4.f)) return src;

        // 路径切向角（沿近端->远端递增），展开后差分得到右正曲率。
        std::vector<float> theta(n, 0.f);
        for (std::size_t i = 0; i < n; ++i) {
            const std::size_t i0 = (i == 0) ? 0 : i - 1;
            const std::size_t i1 = (i + 1 < n) ? i + 1 : n - 1;
            const cv::Point2f t = src[i1] - src[i0];
            theta[i] = std::atan2(t.y, t.x);
            if (i > 0) theta[i] = theta[i - 1] + wrap(theta[i] - theta[i - 1]);
        }
        std::vector<float> kappa(n, 0.f);
        for (std::size_t i = 0; i < n; ++i) {
            const std::size_t i0 = (i == 0) ? 0 : i - 1;
            const std::size_t i1 = (i + 1 < n) ? i + 1 : n - 1;
            if (i0 == i1) continue;
            const float ds = s[i1] - s[i0];
            if (ds > 1e-4f) {
                const float dth = theta[i1] - theta[i0];
                kappa[i] = dth / ds / metersPerPixel;
            }
        }
        const float avgStep = s.back() / static_cast<float>(n - 1);
        int half = static_cast<int>(std::lround(smoothRadiusM / std::max(avgStep, 1e-4f)));
        if (half < 1) half = 1;
        if (half > static_cast<int>(n / 2)) half = static_cast<int>(n / 2);
        auto boxSmooth = [&](const std::vector<float>& in) {
            std::vector<float> out(n, 0.f);
            std::vector<double> prefix(n + 1, 0.0);
            for (std::size_t i = 0; i < n; ++i) prefix[i + 1] = prefix[i] + in[i];
            for (std::size_t i = 0; i < n; ++i) {
                const long lo = std::max(0L, static_cast<long>(i) - half);
                const long hi = std::min(static_cast<long>(n) - 1L, static_cast<long>(i) + half);
                out[i] = static_cast<float>((prefix[static_cast<std::size_t>(hi) + 1] -
                                             prefix[static_cast<std::size_t>(lo)]) /
                                            static_cast<double>(hi - lo + 1));
            }
            return out;
        };
        const std::vector<float> kappaSmooth = boxSmooth(kappa);
        std::vector<float> offsetM(n, 0.f);
        for (std::size_t i = 0; i < n; ++i) {
            const float d = std::clamp(curvatureGainM2 * kappaSmooth[i], -maxOffsetM, maxOffsetM);
            offsetM[i] = std::isfinite(d) ? d : 0.f;
        }
        offsetM = boxSmooth(offsetM);
        std::vector<cv::Point2f> out = src;
        for (std::size_t i = 0; i < n; ++i) {
            const std::size_t i0 = (i == 0) ? 0 : i - 1;
            const std::size_t i1 = (i + 1 < n) ? i + 1 : n - 1;
            cv::Point2f t = src[i1] - src[i0];
            const float len = static_cast<float>(cv::norm(t));
            if (!std::isfinite(len) || len <= 1e-5f) continue;
            t *= 1.f / len;
            const cv::Point2f rightNormal(-t.y, t.x);
            const float d = std::clamp(offsetM[i], -maxOffsetM, maxOffsetM);
            out[i] = src[i] + rightNormal * (d / metersPerPixel);
        }
        return out;
    }

    // 阶段 2b：只对横向孤立尖峰做小窗口中值去抖，纵坐标保持不变。
    // 这比整段大窗口平均更少抹掉角点；deviation 是超过阈值才替换的横向偏差。
    inline std::vector<cv::Point2f> suppressLateralSpikes(const std::vector<cv::Point2f>& src,
                                                           int radius, float deviation) {
        if (src.size() < 3 || radius <= 0 || !std::isfinite(deviation) || deviation <= 0.f) return src;
        const int count = static_cast<int>(src.size());
        std::vector<cv::Point2f> dst = src;
        for (int i = radius; i + radius < count; ++i) {
            std::vector<float> xs;
            xs.reserve(static_cast<std::size_t>(radius * 2 + 1));
            for (int j = i - radius; j <= i + radius; ++j) xs.push_back(src[j].x);
            auto middle = xs.begin() + xs.size() / 2;
            std::nth_element(xs.begin(), middle, xs.end());
            const float medianX = *middle;
            if (std::abs(src[i].x - medianX) > deviation) dst[i].x = medianX;
        }
        return dst;
    }

    // 阶段 3：把不等间距的边线点改为近似等距采样，便于几何判定。
    inline std::vector<cv::Point2f> resamplePoints(const std::vector<cv::Point2f>& src, float spacing = 5.f) {
        std::vector<cv::Point2f> dst;
        if (src.empty() || !std::isfinite(spacing) || spacing <= 0.f) return dst;
        dst.push_back(src.front());
        float remaining = spacing;
        for (std::size_t i = 1; i < src.size(); ++i) {
            cv::Point2f start = src[i - 1];
            const cv::Point2f end = src[i];
            float length = static_cast<float>(cv::norm(end - start));
            if (length <= 1e-6f) continue;
            while (length >= remaining) {
                const float ratio = remaining / length;
                const cv::Point2f sample = start + (end - start) * ratio;
                dst.push_back(sample);
                start = sample;
                length = static_cast<float>(cv::norm(end - start));
                remaining = spacing;
            }
            remaining -= length;
        }
        return dst;
    }

    // 阶段 3a：剔除底部畸变角处 mazeWalk 向下回钩（dy > 0）的伪起段，防止后轴位姿/曲率反推与 MPC 盲区记忆被 -149° 假切向污染。
    // 对正常由近到远（y 递减）的边线完全无操作；仅当起段向下或折返且后续存在 >= 8 点连续向前延伸时裁剪。
    inline std::vector<cv::Point2f> trimBackwardStartHook(const std::vector<cv::Point2f>& edge) {
        if (edge.size() < 12) return edge;
        const std::size_t scanLimit = std::min<std::size_t>(edge.size() - 8, 20);
        std::size_t cutIdx = 0;
        for (std::size_t i = 0; i < scanLimit; ++i) {
            const float dy = edge[i + 1].y - edge[i].y;
            const float dx = std::abs(edge[i + 1].x - edge[i].x);
            if (dy > 0.5f || (dy >= -0.5f && (cutIdx > 0 || dx > 2.5f))) {
                cutIdx = i + 1;
            } else if (cutIdx > 0) {
                if (cutIdx + 5 < edge.size() && edge[cutIdx].y - edge[cutIdx + 5].y >= 10.f) {
                    break;
                }
            } else {
                break;
            }
        }
        if (cutIdx == 0 || edge.size() - cutIdx < 8) return edge;
        return std::vector<cv::Point2f>(edge.begin() + static_cast<std::ptrdiff_t>(cutIdx), edge.end());
    }

    // 阶段 3b：十字补线。路口内左右边线会在拐点处中断或向外张开，
    // 若直接用它们推算中线，中线会在路口内变短，预瞄点退化到线的末端，
    // 转向随之突然变急。通行做法是以拐点为起点、按拐点前（靠车一侧）的
    // 走向把边线继续向前延长，使路口内仍有一条足够长的参考边线。
    //   cornerY    拐点的鸟瞰纵坐标；没有可信拐点时传边线远端的 y。
    //   targetY    希望延长到的纵坐标，比拐点更靠前（数值更小）。
    //   fitPoints  用拐点前多少个采样点估计走向，避免用上拐点处的突变。
    //   maxExtendPx 最长延长距离，防止边线方向异常时无限延伸。
    // 注意：鸟瞰图中 y 向下增大，车辆在下方、前方在上方，所以"向前"= y 减小。
    inline std::vector<cv::Point2f> extendEdgeFromCorner(const std::vector<cv::Point2f>& edge,
                                                          float cornerY, float targetY,
                                                          int fitPoints = 10,
                                                          float maxExtendPx = 300.f,
                                                          float spacing = 5.f) {
        if (edge.size() < 4 || !std::isfinite(cornerY) || !std::isfinite(targetY)) return edge;
        if (!(targetY < cornerY)) return edge;  // 边线已经够长，不需要补线
        if (fitPoints < 2 || !std::isfinite(maxExtendPx) || maxExtendPx <= 0.f || spacing <= 0.f) return edge;

        // 只保留拐点及靠车一侧的点，丢掉拐点之外已经向外张开的那段。
        std::vector<cv::Point2f> kept;
        kept.reserve(edge.size());
        for (const auto& p : edge) if (p.y >= cornerY) kept.push_back(p);
        if (kept.size() < 3) return edge;  // 拐点前几乎没有边线，无法估计走向

        // 用紧邻拐点的一段估计走向：避开远端噪声，也避开拐点本身的突变。
        const int last = static_cast<int>(kept.size()) - 1;
        const int base = std::max(0, last - fitPoints);
        cv::Point2f dir = kept[last] - kept[base];
        const float length = static_cast<float>(cv::norm(dir));
        if (length < 1e-3f) return edge;
        dir *= 1.f / length;
        if (dir.y > -0.2f) return edge;  // 走向不够"向前"，宁可不补，避免把边线补歪

        std::vector<cv::Point2f> out = kept;
        cv::Point2f point = kept[last];
        float travelled = 0.f;
        while (point.y > targetY && travelled < maxExtendPx) {
            point += dir * spacing;
            travelled += spacing;
            out.push_back(point);
        }
        return out;
    }

    struct CrossFillSides { bool left = false, right = false; };

    // 每侧独立补线。与角点比较前伸量，而不是和原线外张段的末端比较；
    // 即使原线外张段更长，也应优先使用方向可信的补线。
    inline CrossFillSides fillCrossCorners(const std::vector<cv::Point2f>& left,
                                           const std::vector<cv::Point2f>& right,
                                           bool hasLeft, const cv::Point2f& leftCorner,
                                           bool hasRight, const cv::Point2f& rightCorner,
                                           float targetY, std::vector<cv::Point2f>& filledLeft,
                                           std::vector<cv::Point2f>& filledRight) {
        const auto fill = [targetY](const auto& edge, bool hasCorner, const auto& corner, auto& out) {
            if (!hasCorner || edge.empty()) return false;
            // 角点后可能有一段同 y 的横边；按点序截断，不能把它算进来路方向。
            const auto at = std::find(edge.begin(), edge.end(), corner);
            if (at == edge.end()) return false;
            const std::vector<cv::Point2f> incoming(edge.begin(), at + 1);
            out = extendEdgeFromCorner(incoming, corner.y, targetY);
            return !out.empty() && out.back().y < corner.y - 1.f;
        };
        return {fill(left, hasLeft, leftCorner, filledLeft), fill(right, hasRight, rightCorner, filledRight)};
    }

    // 沿边线末端的局部圆弧方向延长：用末端若干采样点定圆，按同一曲率继续向前推。
    // 单边可见长度不足时，用它补出"模拟边线"，使预瞄点/曲率仍能算出来。
    // 曲率过小退化为直线延长；曲率异常（噪声/半径过小）时截断到最小半径，避免乱甩。
    inline std::vector<cv::Point2f> extendEdgeAlongArc(const std::vector<cv::Point2f>& edge,
                                                       float targetY, int fitPoints = 8,
                                                       float maxExtendPx = 220.f,
                                                       float spacing = 5.f) {
        if (edge.size() < 4 || !std::isfinite(targetY) || spacing <= 0.f) return edge;
        if (!(targetY < edge.back().y)) return edge;
        const int last = static_cast<int>(edge.size()) - 1;
        const int span = std::max(3, fitPoints);
        const int base = std::max(0, last - span);
        const int mid = (base + last) / 2;
        const cv::Point2f p0 = edge[static_cast<std::size_t>(base)];
        const cv::Point2f p1 = edge[static_cast<std::size_t>(mid)];
        const cv::Point2f p2 = edge[static_cast<std::size_t>(last)];
        const cv::Point2f u = p1 - p0, v = p2 - p1;
        const float la = static_cast<float>(cv::norm(u));
        const float lb = static_cast<float>(cv::norm(v));
        const float lc = static_cast<float>(cv::norm(p2 - p0));
        if (la <= 1e-3f || lb <= 1e-3f || lc <= 1e-3f) return edge;
        // 有符号曲率 1/px：三点定圆，符号决定向哪一侧弯。
        float kappa = 2.f * (u.x * v.y - u.y * v.x) / (la * lb * lc);
        if (!std::isfinite(kappa)) return edge;
        // 半径小于 25 px（≈6 cm）认为不可信，按该下限继续，避免原地打圈。
        const float kappaLimit = 1.f / 25.f;
        kappa = std::max(-kappaLimit, std::min(kappaLimit, kappa));

        cv::Point2f heading = p2 - p1;
        heading *= 1.f / lb;
        cv::Point2f point = p2;
        std::vector<cv::Point2f> out = edge;
        float travelled = 0.f;
        while (point.y > targetY && travelled < maxExtendPx) {
            const float dth = kappa * spacing;
            const float c = std::cos(dth), s = std::sin(dth);
            heading = cv::Point2f(heading.x * c - heading.y * s, heading.x * s + heading.y * c);
            point += heading * spacing;
            travelled += spacing;
            out.push_back(point);
        }
        return out;
    }

    // 角点之后那段边线是否向外张开（左侧变小、右侧变大）。
    // 只有向外张开才是十字口特征；普通弯道的单侧角点不会张开，不能补线拉直。
    inline bool edgeOpensOutward(const std::vector<cv::Point2f>& edge,
                                 const cv::Point2f& corner, bool isLeft) {
        const auto at = std::find(edge.begin(), edge.end(), corner);
        if (at == edge.end()) return false;
        const std::size_t idx = static_cast<std::size_t>(std::distance(edge.begin(), at));
        if (idx + 4 >= edge.size()) return false;
        return isLeft ? (edge[idx + 4].x < corner.x - 8.f) : (edge[idx + 4].x > corner.x + 8.f);
    }

    // 阶段 4：沿边线局部法向向赛道内部偏移半个路宽，得到候选中线。
    // side=+1 从左边线向内，side=-1 从右边线向内；halfWidth 单位为鸟瞰像素。
    // tangentSpan 是切向估计跨度（采样点数，每点 kSampleSpacing≈5 px）：
    //   2 点跨度贴角更紧，但掩膜上 1~3 px 的黑胶带/接缝小缺口会把切向扭转 10°+，
    //   内推 96 px 后放大成 15~20 px 的沿车道跳变（PP 曲率尖峰、预瞄点沿折线回卷）；
    //   6 点跨度（±30 px）在圆弧上与 2 点跨度等价（弦平行于中点切线），却能把
    //   胶带缺口引起的法向抖动压到约 1/3。控制中线使用 config::kCenterTangentSpan。
    inline std::vector<cv::Point2f> offsetToCenter(const std::vector<cv::Point2f>& edge,
                                                    float halfWidth, int side,
                                                    int tangentSpan = 2) {
        std::vector<cv::Point2f> center;
        if (edge.size() < 2 || !std::isfinite(halfWidth) || halfWidth <= 0.f || (side != 1 && side != -1)) return center;
        center.reserve(edge.size());
        const int count = static_cast<int>(edge.size());
        if (tangentSpan < 1) tangentSpan = 1;
        for (int i = 0; i < count; ++i) {
            const int before = (i >= tangentSpan) ? i - tangentSpan : 0;
            const int after = (i + tangentSpan < count) ? i + tangentSpan : count - 1;
            const cv::Point2f tangent = edge[after] - edge[before];
            const float length = static_cast<float>(cv::norm(tangent));
            if (length <= 1e-6f) continue;
            const float tx = tangent.x / length, ty = tangent.y / length;
            const cv::Point2f inward(-ty * static_cast<float>(side), tx * static_cast<float>(side));
            center.push_back(edge[i] + inward * halfWidth);
        }
        return center;
    }

    // 阶段 5：从调用方给出的车辆参考点定位最近采样点；参考点可在画布外，不覆盖它。
    inline bool findPreviewPoint(const std::vector<cv::Point2f>& center, const cv::Point2f& vehiclePoint,
                                 cv::Point2f& previewPoint, float lookahead) {
        if (center.size() < 2 || !std::isfinite(lookahead) || lookahead <= 0.f ||
            !std::isfinite(vehiclePoint.x) || !std::isfinite(vehiclePoint.y)) return false;
        std::size_t nearest = 0;
        float nearestDistance = std::numeric_limits<float>::max();
        for (std::size_t i = 0; i < center.size(); ++i) {
            const cv::Point2f delta = center[i] - vehiclePoint;
            const float distance = delta.dot(delta);
            if (distance < nearestDistance) { nearestDistance = distance; nearest = i; }
        }
        float accumulated = 0.f;
        for (std::size_t i = nearest + 1; i < center.size(); ++i) {
            accumulated += static_cast<float>(cv::norm(center[i] - center[i - 1]));
            if (accumulated >= lookahead) { previewPoint = center[i]; return true; }
        }
        previewPoint = center.back();
        return true;
    }

    // 车辆朝鸟瞰图上方行驶；返回预瞄点相对车辆的方向角，右偏为正，单位度。
    inline float calculatePreviewAngle(const cv::Point2f& vehiclePoint, const cv::Point2f& previewPoint) {
        const float dx = previewPoint.x - vehiclePoint.x;
        const float dy = vehiclePoint.y - previewPoint.y;
        return std::atan2(dx, dy) * 180.f / static_cast<float>(CV_PI);
    }

    // 计算单个点附近两段向量的夹角，用于寻找边线角点。
    inline float turnAngleDegrees(const std::vector<cv::Point2f>& points, std::size_t index, int window) {
        if (points.size() < 2 * static_cast<std::size_t>(window) + 1 || index < static_cast<std::size_t>(window) ||
            index + static_cast<std::size_t>(window) >= points.size()) return 0.f;
        const cv::Point2f before = points[index] - points[index - window];
        const cv::Point2f after = points[index + window] - points[index];
        const float beforeLength = static_cast<float>(cv::norm(before));
        const float afterLength = static_cast<float>(cv::norm(after));
        if (beforeLength <= 1e-6f || afterLength <= 1e-6f) return 0.f;
        float cosine = before.dot(after) / (beforeLength * afterLength);
        cosine = std::max(-1.f, std::min(1.f, cosine));
        return std::acos(cosine) * 180.f / static_cast<float>(CV_PI);
    }

    // 在边线近端搜索符合角度区间的最大转折点；outwardSide != 0 时强制向外张开（-1 左边向左，+1 右边向右）。
    inline bool findCorner(const std::vector<cv::Point2f>& points, cv::Point2f& corner, float& bestAngle,
                           int window = 4, float minAngle = 55.f, float maxAngle = 135.f,
                           int outwardSide = 0) {
        if (points.size() < 2 * static_cast<std::size_t>(window) + 1) return false;
        bestAngle = 0.f;
        std::size_t bestIndex = 0;
        const auto w = static_cast<std::size_t>(window);
        const std::size_t searchEnd = std::min(points.size() - w - 1, static_cast<std::size_t>(100));
        for (std::size_t i = w; i <= searchEnd; ++i) {
            const float angle = turnAngleDegrees(points, i, window);
            if (!(angle >= minAngle && angle <= maxAngle && angle > bestAngle)) continue;
            if (outwardSide != 0) {
                const cv::Point2f before = points[i] - points[i - w];
                const cv::Point2f after = points[i + w] - points[i];
                const float cross = before.x * after.y - before.y * after.x;
                if (static_cast<float>(outwardSide) * cross <= 0.f) continue;
            }
            bestAngle = angle;
            bestIndex = i;
        }
        if (bestAngle <= 0.f) return false;
        corner = points[bestIndex];
        return true;
    }

    // 左右边线都出现纵向位置接近且各自向外张开的角点时，判定为直入十字候选（排除普通急弯同向拐弯误判）。
    // 兼顾锐角十字（window=4, 60°..120°）与真实 PVC 赛道圆角十字（window=8, 36°..125° 且两侧路宽显著外张），
    // 防止在 H 方案两个带圆角的四岔十字口提前被一侧圆角带偏转进岔道。
    constexpr float kCrossAngleMinDeg = 60.f;
    constexpr float kCrossAngleMaxDeg = 120.f;
    inline bool detectCross(const std::vector<cv::Point2f>& leftEdge, const std::vector<cv::Point2f>& rightEdge,
                            cv::Point2f& leftCorner, cv::Point2f& rightCorner) {
        float leftAngle = 0.f, rightAngle = 0.f;
        const bool leftFound = findCorner(leftEdge, leftCorner, leftAngle, 4,
                                          kCrossAngleMinDeg, kCrossAngleMaxDeg, -1);
        const bool rightFound = findCorner(rightEdge, rightCorner, rightAngle, 4,
                                           kCrossAngleMinDeg, kCrossAngleMaxDeg, +1);
        if (leftFound && rightFound && std::abs(leftCorner.y - rightCorner.y) <= 80.f) return true;

        // 真实 PVC 圆角十字口兜底：左右两壁同时向相反外侧弯折 >= 36° 且拐点后路宽外张 >= 30 px，
        // 数学上不可能出现在直道、普通弯道、发卡弯（双壁同向）或单侧环岛口（仅一侧张开）。
        float wideLA = 0.f, wideRA = 0.f;
        cv::Point2f wideLC, wideRC;
        const bool wL = findCorner(leftEdge, wideLC, wideLA, 8, 36.f, 125.f, -1);
        const bool wR = findCorner(rightEdge, wideRC, wideRA, 8, 36.f, 125.f, +1);
        if (!wL || !wR || std::abs(wideLC.y - wideRC.y) > 85.f) return false;
        const float nearWidth = rightEdge.front().x - leftEdge.front().x;
        const float farWidth = rightEdge.back().x - leftEdge.back().x;
        if (farWidth < nearWidth + 30.f) return false;
        leftCorner = wideLC;
        rightCorner = wideRC;
        return true;
    }

    struct RoadPoseError {
        bool valid = false;
        float lateralMeters = 0.f;   // 车在中线左侧为正，单位 m（对齐 STM32 TYPE=1 v2 lateral_m）
        float headingRad = 0.f;      // 车头相对中线切向逆时针为正，单位 rad（对齐 heading_rad）
    };

    // 计算后轴参考点在道路 Frenet 坐标系下的横向偏差与航向误差（供 TYPE=1 v2 bit0/bit1）。
    inline RoadPoseError calculateRoadPoseError(const std::vector<cv::Point2f>& center,
                                                const cv::Point2f& vehiclePoint,
                                                float metersPerPixel) {
        RoadPoseError out;
        if (center.size() < 4 || !std::isfinite(metersPerPixel) || metersPerPixel <= 0.f ||
            !std::isfinite(vehiclePoint.x) || !std::isfinite(vehiclePoint.y)) {
            return out;
        }
        const std::size_t searchEnd = std::max<std::size_t>(2, (center.size() * 2) / 5);
        std::size_t nearest = 0;
        float bestDistSq = std::numeric_limits<float>::max();
        for (std::size_t i = 0; i < searchEnd; ++i) {
            const cv::Point2f d = center[i] - vehiclePoint;
            const float d2 = d.dot(d);
            if (d2 < bestDistSq) { bestDistSq = d2; nearest = i; }
        }
        const std::size_t i0 = (nearest >= 2) ? (nearest - 2) : 0;
        const std::size_t i1 = std::min(center.size() - 1, nearest + 4);
        if (i1 <= i0) return out;
        const cv::Point2f chord = center[i1] - center[i0];
        const float chordLen = static_cast<float>(cv::norm(chord));
        if (chordLen <= 1e-5f) return out;
        const float tx = chord.x / chordLen;
        const float ty = chord.y / chordLen;
        // 拒绝明显反向或横向折叠的异常切向（如底部回钩导致的 -149°），防止底盘 LQR 满舵冲墙。
        if (ty > -0.25f) return out;
        out.headingRad = std::atan2(tx, -ty);
        const cv::Point2f delta = center[nearest] - vehiclePoint;
        const float lateralPx = delta.x * (-ty) + delta.y * tx;
        out.lateralMeters = lateralPx * metersPerPixel;
        out.valid = std::isfinite(out.lateralMeters) && std::isfinite(out.headingRad) &&
                    std::abs(out.headingRad) <= 1.25f && std::abs(out.lateralMeters) <= 0.65f;
        return out;
    }

    // 计算中线前方窗口的有符号 Menger 曲率（单位 1/px；右转为正，供 TYPE=1 v2 bit5 trackCurvature）。
    inline float estimateSignedPathCurvaturePx(const std::vector<cv::Point2f>& center,
                                               std::size_t startIdx,
                                               std::size_t stride = 6,
                                               std::size_t maxSamples = 20,
                                               bool* validOut = nullptr) {
        if (validOut) *validOut = false;
        if (stride == 0 || center.size() < startIdx + 2 * stride + 1) return 0.f;
        float sumKappa = 0.f, maxAbsKappa = 0.f, signedPeak = 0.f;
        int count = 0;
        const std::size_t endIdx = std::min(center.size() - 1 - stride, startIdx + maxSamples);
        for (std::size_t i = startIdx + stride; i <= endIdx; ++i) {
            const cv::Point2f& p0 = center[i - stride];
            const cv::Point2f& p1 = center[i];
            const cv::Point2f& p2 = center[i + stride];
            const float a = static_cast<float>(cv::norm(p1 - p0));
            const float b = static_cast<float>(cv::norm(p2 - p1));
            const float c = static_cast<float>(cv::norm(p2 - p0));
            const float denom = a * b * c;
            if (denom <= 1e-5f) continue;
            const float cross = (p1.x - p0.x) * (p2.y - p0.y) - (p1.y - p0.y) * (p2.x - p0.x);
            const float kappa = 2.f * cross / denom;
            if (!std::isfinite(kappa)) continue;
            sumKappa += kappa;
            ++count;
            if (std::abs(kappa) > maxAbsKappa) { maxAbsKappa = std::abs(kappa); signedPeak = kappa; }
        }
        if (count == 0) return 0.f;
        if (validOut) *validOut = true;
        return 0.5f * (sumKappa / static_cast<float>(count)) + 0.5f * signedPeak;
    }

    // Step 1 零盲区后轴反推位姿与精确圆拟合曲率封装（彻底消除车底盲区 -κ·d_blind 虚假航向与 50% 峰噪曲率高估）。
    inline axle_frenet::Pose calculateAxleProjectedPose(const std::vector<cv::Point2f>& center,
                                                        const cv::Point2f& vehiclePoint,
                                                        float metersPerPixel,
                                                        std::size_t maxPoints = 36) {
        return axle_frenet::estimatePose(center, vehiclePoint.x, vehiclePoint.y, metersPerPixel, maxPoints);
    }

} // namespace bird
