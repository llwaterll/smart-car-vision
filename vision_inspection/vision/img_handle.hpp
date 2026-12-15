#pragma once
#include <opencv2/opencv.hpp>
#include "track_frontend.hpp"
#include "img_show.hpp"
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <iterator>
#include <limits>
#include <string>
#include <utility>
#include <vector>
#include "TcpImshowServer.hpp"
#include "bird_view.hpp"
#include "cross_state.hpp"
#include "center_select.hpp"
#include "track_config.hpp"
#include "debug_draw.hpp"
#include "pure_pursuit.hpp"
#include "mpc_controller.hpp"
#include "ring_state.hpp"
#include "ring_geometry.hpp"
#include "gap_state.hpp"
#include "obstacle_detector.hpp"
#include "obstacle_bezier.hpp"
#include "obstacle_task.hpp"
#include "zebra_detector.hpp"
#include "virtual_edge.hpp"
#include "ring_motion.hpp"
#include "vision_link.hpp"
#include "curvature_observation.hpp"
#include "global.hpp"
// 方向：0=上，1=右，2=下，3=左
static const int kDir[4][2] = {{0, -1}, {1, 0}, {0, 1}, {-1, 0}};

// 取当前点附近 blockSize × blockSize 的平均亮度，作为局部判定依据。
// 局部阈值 = 平均亮度 - clipValue。
// 像素亮度低于局部阈值时视为墙；效果仍需结合光照验证。
// 迷宫巡线：side=+1 贴左墙，side=-1 贴右墙。
inline std::vector<cv::Point> mazeWalk(const cv::Mat& img, int startX, int startY, int side,
                                     bool binaryInput = false)
{   
    const int blockSize  = config::kMazeBlockSize;    // 局部阈值窗口，必须为大于 1 的奇数
    const int clipValue  = config::kMazeClipValue;   // 阈值偏移；越大越不容易判为墙
    const int startDir   = config::kMazeStartDirection;    // 初始方向，0 表示向上
    const int stallLimit = config::kMazeStallLimit;   // 连续若干步未向画面上方推进时退出

    std::vector<cv::Point> pts;
    if (img.empty() || img.type() != CV_8UC1) return pts;
    if (blockSize <= 1 || blockSize % 2 == 0) return pts;
    if (side != 1 && side != -1) return pts;

    const int maxPts = img.rows * 2;
    const int half   = blockSize / 2;
    const int W = img.cols, H = img.rows;

    // 左手：斜前方 = 正前 + 左(d+3)，撞墙右转(d+1)
    // 右手：斜前方 = 正前 + 右(d+1)，撞墙左转(d+3)
    const int diagTurn  = (side > 0) ? 3 : 1;
    const int blockTurn = (side > 0) ? 1 : 3;

    pts.reserve(maxPts);

    int x = startX, y = startY, dir = startDir, turn = 0;
    int bestY = y, sinceProgress = 0;

    while((int)pts.size() < maxPts && turn < 4 &&
           x > half && x < W - half - 1 &&
           y > half && y < H - half - 1)
    {
        if (sinceProgress > stallLimit) break;

        // Binary masks use an explicit threshold: a black neighborhood must
        // never become traversable just because its local average is zero.
        int localThres = 128;
        if (!binaryInput) {
            int sum = 0;
            for (int dy = -half; dy <= half; ++dy)
                for (int dx = -half; dx <= half; ++dx)
                    sum += img.at<uchar>(y + dy, x + dx);
            localThres = sum / (blockSize * blockSize) - clipValue;
        }

        const int fx = kDir[dir][0], fy = kDir[dir][1];
        const int diagDir = (dir + diagTurn) % 4;
        const int dx2 = kDir[dir][0] + kDir[diagDir][0];
        const int dy2 = kDir[dir][1] + kDir[diagDir][1];

        const int front = img.at<uchar>(y + fy, x + fx);
        const int diag  = img.at<uchar>(y + dy2, x + dx2);

        if (front < localThres) {
            // 正前方是墙：原地转向，不移动。
            dir = (dir + blockTurn) % 4;
            ++turn;
        } else if (diag < localThres) {
            // 正前方通、斜前方是墙：直走，贴着墙。
            x += fx;  y += fy;
            pts.emplace_back(x, y);
            turn = 0;
        } else {
            // 斜前方也通：斜走一步，并调整方向。
            x += dx2; y += dy2;
            dir = (dir + diagTurn) % 4;
            pts.emplace_back(x, y);
            turn = 0;
        }

        // 停滞保护：防止在丢线处反复摆动耗尽搜索步数。
        if (y < bestY) { bestY = y; sinceProgress = 0; }
        else           { ++sinceProgress; }
    }
    return pts;
}

// 环岛上拐点二次搜边：从下拐点上方的白路沿列向前找边，再沿入口方向展开。
// 一段连续的弧形上沿可以作为引导依据，单条直边和零散黑点不确认环岛。
inline std::vector<cv::Point> findRingUpperRim(const cv::Mat& road, cv::Point mouth, bool leftRing) {
    if (road.empty() || mouth.x < 0 || mouth.x >= road.cols ||
        mouth.y < road.rows / 5 || mouth.y >= road.rows) return {};
    constexpr std::size_t span = 14;
    const int direction = leftRing ? -1 : 1;
    const int firstX = std::clamp(mouth.x - direction * (road.cols / 5), 5, road.cols - 6);
    const int startY = mouth.y - 12;
    const int minY = road.rows / 10;
    std::vector<cv::Point> rim;
    bool curved = false;
    for (int x = firstX; x >= 5 && x < road.cols - 5; x += 4 * direction) {
        int y = startY;
        while (y >= minY && road.at<uchar>(y, x)) --y;
        if (startY - y < 18 || y < minY + 7 ||
            cv::countNonZero(road(cv::Rect(x, y - 7, 1, 8))) > 2 ||
            (!rim.empty() && std::abs(y + 1 - rim.back().y) > 24)) {
            if (curved) break;
            rim.clear();
            continue;
        }
        rim.emplace_back(x, y + 1);
        if (rim.size() > span) {
            const auto first = rim.size() - span - 1;
            curved = curved || rim[first + span / 2].y -
                0.5f * (rim[first].y + rim.back().y) >= 6.f;
        }
    }
    if (!curved) return {};
    // 只用朝入口方向连续的近端可见段，接着沿圆弧向远处。
    const auto nearest = std::max_element(rim.begin(), rim.end(),
        [](const cv::Point& a, const cv::Point& b) { return a.y < b.y; });
    return {std::make_reverse_iterator(nearest + 1), rim.rend()};
}

// 用近端的实测走向接到远端实测点，替代突变成斜直线。参数均为本车鸟瞰坐标。
inline std::vector<cv::Point2f> joinRingLandmarks(const cv::Point2f& start,
                                                 const cv::Point2f& nearDirection,
                                                 const cv::Point2f& target,
                                                 const cv::Point2f& farDirection = {},
                                                 float handleRatio = 0.34f) {
    const float ahead = start.y - target.y;
    if (ahead < 20.f || ahead > 520.f || std::abs(target.x - start.x) > 300.f) return {};
    const float slope = nearDirection.y < -1.f
        ? std::clamp(nearDirection.x / -nearDirection.y, -1.f, 1.f) : 0.f;
    const float hr = std::clamp(handleRatio, 0.18f, 0.48f);
    const float lead = hr * ahead;
    const cv::Point2f control(std::clamp(start.x + slope * lead,
        std::min(start.x, target.x), std::max(start.x, target.x)), start.y - lead);
    const bool alignExit = farDirection.y < -1.f;
    const cv::Point2f exitControl = alignExit
        ? target + farDirection * (lead / farDirection.y) : target;
    std::vector<cv::Point2f> guide;
    for (int i = 0; i <= 24; ++i) {
        const float t = static_cast<float>(i) / 24.f;
        const float u = 1.f - t;
        if (alignExit) {
            guide.push_back(start * (u*u*u) + control * (3.f*u*u*t) +
                            exitControl * (3.f*u*t*t) + target * (t*t*t));
        } else {
            guide.push_back(start * (u*u) + control * (2.f*u*t) + target * (t*t));
        }
    }
    return guide;
}

inline std::vector<cv::Point2f> guideToRingUpperRim(const std::vector<cv::Point>& rim,
                                                    const std::vector<cv::Point2f>& outerCenter,
                                                    const cv::Point2f& vehicle, bool leftRing) {
    if (rim.size() < 4 || outerCenter.size() < 2) return {};
    std::vector<cv::Point2f> mapped;
    bird::transformPoints(rim, mapped);
    const auto edge = bird::resamplePoints(bird::smoothPoints(mapped), config::kSampleSpacing);
    const auto inside = bird::offsetToCenter(edge, config::kRoadHalfWidth, leftRing ? +1 : -1);
    const auto& start = outerCenter.front();
    const float toward = leftRing ? -1.f : 1.f;
    for (const auto& target : inside) {
        const float nearDistance = vehicle.y - target.y;
        if (nearDistance < 40.f || nearDistance > 2.8f * config::kRoadHalfWidth ||
            start.y - target.y < 30.f ||
            (target.x - vehicle.x) * toward < 0.12f * config::kRoadHalfWidth)
            continue;
        const auto direction = outerCenter[std::min<std::size_t>(6, outerCenter.size() - 1)] - start;
        const auto guide = joinRingLandmarks(start, direction, target);
        if (!guide.empty()) return bird::resamplePoints(guide, config::kSampleSpacing);
    }
    return {};
}

struct RingEdgeGuide {
    std::vector<cv::Point2f> edge;
    std::vector<cv::Point2f> center;
};

// 校验外侧长直边前方是否真的有白色直道延续：环岛口外侧直道继续往前通，
// 而 U 型弯/S 弯正前方很快会撞上弯道外墙（非白色），据此过滤图3类急弯误判。
inline bool hasStraightOuterCorridor(const cv::Mat& road,
                                     const std::vector<cv::Point2f>& outer,
                                     bool leftRing, float halfWidth) {
    if (road.empty() || outer.size() < 12) return true;
    const std::size_t tip = std::min(outer.size() - 1, std::size_t(24));
    const cv::Point2f chord = outer[tip] - outer.front();
    const float chordLen = static_cast<float>(cv::norm(chord));
    if (chordLen < 35.f || chord.y >= -15.f) return false;
    const cv::Point2f dir = chord / chordLen;
    // 从外侧边线向车道中心偏移半个路宽。
    const float toCenter = leftRing ? -1.f : +1.f;
    const cv::Point2f inward(-dir.y * toCenter, dir.x * toCenter);
    int checked = 0, whiteCount = 0;
    for (float ahead : {95.f, 140.f, 185.f}) {
        const cv::Point2f probe = outer.front() + dir * ahead + inward * (0.55f * halfWidth);
        const cv::Point imgPt = bird::transformBirdPointToImage(probe);
        if (imgPt.x < 2 || imgPt.x >= road.cols - 2 || imgPt.y < 2 || imgPt.y >= road.rows - 2) continue;
        ++checked;
        if (cv::countNonZero(road(cv::Rect(imgPt.x - 1, imgPt.y - 1, 3, 3))) >= 5) ++whiteCount;
    }
    return checked == 0 || whiteCount * 2 >= checked;
}

// 阶段 1（图1 水平红线）与阶段 4（图2 左侧绿色横线）的强制直线封口补线：
// 只要外侧边线可用，直接沿外侧边线走向向环岛侧平移一个整车宽（2*halfWidth）生成封口线，
// 不再依赖脆弱的上沿圆弧或单帧下角点，做到早出现、稳持续、不闪断。
inline RingEdgeGuide buildForcedRingMouthSeal(const std::vector<cv::Point2f>& outer,
                                              bool leftRing, float halfWidth,
                                              bool hasLowerCorner = false,
                                              const cv::Point2f& lowerCorner = {}) {
    if (outer.size() < 8) return {};
    const std::size_t fitEnd = std::min(outer.size() - 1, std::size_t(30));
    const cv::Point2f chord = outer[fitEnd] - outer.front();
    const float chordLen = static_cast<float>(cv::norm(chord));
    if (chordLen < 25.f || chord.y >= -12.f || chord.y / chordLen > -0.40f) return {};
    const cv::Point2f dir = chord / chordLen;
    const float towardSign = leftRing ? -1.f : +1.f;
    const cv::Point2f toward(-dir.y * towardSign, dir.x * towardSign);
    const float roadWidth = 2.f * halfWidth;

    cv::Point2f startPt = outer.front() + toward * roadWidth;
    if (hasLowerCorner && std::isfinite(lowerCorner.x) && std::isfinite(lowerCorner.y)) {
        const float lat = (lowerCorner - outer.front()).dot(toward);
        if (lat >= 0.55f * roadWidth && lat <= 1.45f * roadWidth &&
            std::abs(lowerCorner.y - outer.front().y) <= 220.f) {
            startPt = lowerCorner;
        }
    }
    const float outerAdvance = std::max(chordLen, outer.front().y - outer.back().y);
    const float sealLen = std::clamp(outerAdvance, 140.f, 2.8f * halfWidth);
    const cv::Point2f endPt = startPt + dir * sealLen;
    auto edge = bird::resamplePoints({startPt, endPt}, config::kSampleSpacing);
    auto center = bird::offsetToCenter(outer, halfWidth, leftRing ? -1 : +1);
    if (edge.size() < 2 || center.size() < 2) return {};
    return {std::move(edge), bird::smoothPoints(center)};
}

inline RingEdgeGuide sealRingMouth(const cv::Point& lower, const std::vector<cv::Point>& rim,
                                  const std::vector<cv::Point2f>& outer, bool left, float halfWidth) {
    if (lower.x < 0 || rim.empty() || !bird::isLongStraight(outer)) return {};
    const cv::Point2f corner(UndistInverseMapW[lower.y][lower.x], UndistInverseMapH[lower.y][lower.x]);
    const auto chord = outer[20] - outer.front();
    const float direction = left ? -1.f : 1.f;
    const auto toward = cv::Point2f(-chord.y, chord.x) * (direction / static_cast<float>(cv::norm(chord)));
    const float width = 2.f * halfWidth;
    cv::Point2f end;
    float best = 0.34f * width;
    for (const auto& pixel : rim) {
        const cv::Point2f point(UndistInverseMapW[pixel.y][pixel.x], UndistInverseMapH[pixel.y][pixel.x]);
        const float ahead = corner.y - point.y;
        const float error = std::abs((point - outer.front()).dot(toward) - width);
        if (ahead >= 30.f && ahead <= 3.2f * halfWidth && error < best) {
            best = error;
            end = point;
        }
    }
    if (best >= 0.34f * width || std::abs((corner - outer.front()).dot(toward) - width) > 0.34f * width)
        return {};
    auto center = bird::offsetToCenter(outer, halfWidth, left ? -1 : +1);
    if (center.size() != outer.size()) return {};
    for (std::size_t i = 0; i < outer.size(); ++i) {
        const float fraction = (corner.y - outer[i].y) / (corner.y - end.y);
        if (fraction >= 0.f && fraction <= 1.f) {
            const auto sealedEdge = corner + (end - corner) * fraction;
            const float ramp = std::min({1.f, fraction * 5.f, (1.f - fraction) * 5.f});
            center[i] += (((sealedEdge + outer[i]) * 0.5f) - center[i]) * ramp;
        }
    }
    return {bird::resamplePoints({corner, end}, config::kSampleSpacing), bird::smoothPoints(center)};
}

inline RingEdgeGuide buildRingOuterBridge(const cv::Mat& road,
                                            const std::vector<cv::Point2f>& inner,
                                            const std::vector<cv::Point2f>& outer,
                                            bool leftRing, float halfWidth,
                                            bool requireStraightOuter = true) {
    if (road.empty() || outer.size() < 6) return {};
    if (requireStraightOuter && (inner.size() < 12 || !bird::isLongStraight(outer))) return {};
    // 扩大纵向搜索区域到画面 4/5，避开 120° 广角顶部极端畸变区（y<24）的远处相邻赛道角点，
    // 并按近到远排序优先匹配当前环岛外角。
    const int searchTop = 24;
    const int searchH = std::max(20, (requireStraightOuter ? road.rows * 3 / 5 : road.rows * 4 / 5) - searchTop);
    const cv::Rect search(12, searchTop, road.cols - 24, searchH);
    std::vector<cv::Point2f> corners;
    cv::goodFeaturesToTrack(road(search), corners, 32, 0.02, 10.0);
    std::sort(corners.begin(), corners.end(),
              [](const cv::Point2f& a, const cv::Point2f& b) { return a.y > b.y; });
    const float width = 2.f * halfWidth;
    const int toward = leftRing ? -1 : +1;
    const auto start = outer.front();
    const auto patchWhite = [&](int cx, int cy) {
        if (cx < 1 || cx >= road.cols - 1 || cy < 1 || cy >= road.rows - 1) return false;
        return cv::countNonZero(road(cv::Rect(cx - 1, cy - 1, 3, 3))) >= 5;
    };
    for (const auto& corner : corners) {
        const cv::Point p(cvRound(corner.x) + search.x, cvRound(corner.y) + search.y);
        if (patchWhite(p.x + 8 * toward, p.y - 8) ||
            !patchWhite(p.x + 8 * toward, p.y + 8) ||
            !patchWhite(p.x - 8 * toward, p.y + 4)) continue;
        const cv::Point2f target(UndistInverseMapW[p.y][p.x], UndistInverseMapH[p.y][p.x]);
        const float ahead = start.y - target.y;
        const float minAhead = requireStraightOuter ? halfWidth : 35.f;
        if (ahead < minAhead || ahead > 4.6f * halfWidth ||
            toward * (target.x - start.x) < (requireStraightOuter ? 0.6f * width : 0.35f * width)) continue;
        const auto closest = [&](const cv::Point2f& point) {
            cv::Point2f match;
            float distance = std::numeric_limits<float>::max();
            for (const auto& sample : inner) {
                const auto delta = sample - point;
                const float squared = delta.dot(delta);
                if (squared < distance) {
                    match = sample;
                    distance = squared;
                }
            }
            return std::make_pair(match, distance);
        };
        if (inner.size() >= 8) {
            const float separation = closest(target).second;
            if (separation < 0.45f * width * width || separation > 2.2f * width * width) continue;
        }
        const auto nearDir = outer[std::min<std::size_t>(6, outer.size() - 1)] - start;
        auto edge = bird::resamplePoints(joinRingLandmarks(start, nearDir, target),
                                        config::kSampleSpacing);
        auto center = bird::offsetToCenter(edge, halfWidth, toward);
        if (center.size() != edge.size() || center.size() < 8) continue;
        int paired = 0, visible = 0, dark = 0;
        const float tolerance = 0.65f * halfWidth;
        for (std::size_t i = 0; i < center.size(); ++i) {
            if (inner.size() >= 8) {
                const auto expectedInner = 2.f * center[i] - edge[i];
                const auto [match, distance] = closest(expectedInner);
                if (distance <= tolerance * tolerance) {
                    center[i] = (edge[i] + match) * 0.5f;
                    ++paired;
                }
            }
            const auto pixel = bird::transformBirdPointToImage(center[i]);
            if (pixel.x >= 0) {
                ++visible;
                if (!road.at<uchar>(pixel)) ++dark;
            }
        }
        const int minPaired = requireStraightOuter ? 12 : (inner.size() >= 8 ? 5 : 0);
        if (paired >= minPaired && visible >= 8 && dark * 10 <= visible * 2)
            return {std::move(edge), bird::smoothPoints(center)};
    }
    return {};
}

// 阶段 2（图1 弧形红线）三层强制入环外边线补线：
// 层1：实测远端外角连线；层2：实测内环弧向外推 2*halfWidth 接续外沿弧线；
// 层3：外角/内弧短暂遮挡时按外边线近端切向生成向环内弯曲的弧线；
// 全部层级严格遵守“不穿暗色圆岛/不离白路”铁律，杜绝图1/图3穿岛补线。
inline RingEdgeGuide buildForcedRingEntryBridge(const cv::Mat& road,
                                                const std::vector<cv::Point2f>& inner,
                                                const std::vector<cv::Point2f>& outer,
                                                const cv::Point2f& vehicle,
                                                bool leftRing, float halfWidth,
                                                bool seedFound,
                                                const ring_geo::RingIslandInfo& island = {}) {
    if (auto measured = buildRingOuterBridge(road, inner, outer, leftRing, halfWidth, false);
        !measured.center.empty() && ring_geo::isPathCollisionFree(road, measured.center, island, halfWidth)) {
        return measured;
    }
    if (!seedFound) return {};
    (void)vehicle;

    const int toward = leftRing ? -1 : +1;
    const float roadWidth = 2.f * halfWidth;

    // 层2：用内环实测弧外推 2*halfWidth 生成对应外边线弧，贴合真实入环几何。
    if (inner.size() >= 8) {
        const auto inferredOuter = bird::offsetToCenter(inner, roadWidth, -toward);
        if (inferredOuter.size() >= 8) {
            const cv::Point2f start = (outer.size() >= 2 &&
                cv::norm(outer.front() - inferredOuter.front()) <= 1.25f * halfWidth)
                ? outer.front() : inferredOuter.front();
            const cv::Point2f nearDir = outer.size() >= 6
                ? (outer[5] - outer.front())
                : (inferredOuter[5] - inferredOuter.front());
            std::size_t bestIdx = 0;
            float bestAhead = 0.f;
            for (std::size_t i = 4; i < inferredOuter.size(); ++i) {
                const float ahead = start.y - inferredOuter[i].y;
                const float bend = static_cast<float>(toward) * (inferredOuter[i].x - start.x);
                if (ahead >= 45.f && ahead <= 340.f && bend >= 16.f && ahead > bestAhead) {
                    bestAhead = ahead;
                    bestIdx = i;
                }
            }
            if (bestIdx > 0) {
                auto edge = joinRingLandmarks(start, nearDir, inferredOuter[bestIdx]);
                if (!edge.empty()) {
                    for (std::size_t i = bestIdx + 1; i < inferredOuter.size(); ++i) {
                        if (inferredOuter[i].y < edge.back().y + 5.f) edge.push_back(inferredOuter[i]);
                    }
                    edge = bird::resamplePoints(edge, config::kSampleSpacing);
                    auto center = bird::offsetToCenter(edge, halfWidth, toward);
                    if (center.size() >= 8 && ring_geo::isPathCollisionFree(road, center, island, halfWidth))
                        return {std::move(edge), bird::smoothPoints(center)};
                }
            }
        }
    }

    // 层3：严禁无实测边线或面对水平横墙（如视频 #42 红蓝横条）时凭空硬套固定半径圆弧；
    // 必须有真实向前延伸的外侧边线（纵深 >= 30 px 且近端切向明确朝前），且通过零穿岛/白路校验才允许生成。
    if (outer.size() < 6 || (outer.front().y - outer.back().y) < 30.f) return {};
    if (outer.size() < 4 && inner.size() >= 8) return {};
    const cv::Point2f start = outer.front();
    const cv::Point2f d0 = outer[5] - outer.front();
    const float len0 = static_cast<float>(cv::norm(d0));
    if (len0 <= 1e-3f || d0.y / len0 > -0.35f) return {};
    cv::Point2f heading = d0 / len0;
    const float radius = 2.55f * halfWidth;
    const float spacing = config::kSampleSpacing;
    const float dth = static_cast<float>(toward) * (spacing / radius);
    const float c = std::cos(dth), s = std::sin(dth);
    std::vector<cv::Point2f> edge;
    edge.reserve(44);
    cv::Point2f pt = start;
    edge.push_back(pt);
    for (int i = 0; i < 42; ++i) {
        heading = cv::Point2f(heading.x * c - heading.y * s, heading.x * s + heading.y * c);
        if (heading.y > -0.15f) break;
        pt += heading * spacing;
        edge.push_back(pt);
    }
    auto center = bird::offsetToCenter(edge, halfWidth, toward);
    if (center.size() < 8) return {};
    if (!ring_geo::isPathCollisionFree(road, center, island, halfWidth)) return {};
    return {std::move(edge), bird::smoothPoints(center)};
}

struct RingExitBridge {
    std::vector<cv::Point2f> left;
    std::vector<cv::Point2f> right;
    std::vector<cv::Point2f> center;
    bool fromMeasuredCorridor = false; // true=层1/层2 实测下游直道，false=层3 局部过渡桥
};

// 第 4 节统一出口朝向与曲率验证（实测出口与虚拟出口严格共用同一套门禁）：
//   1) 预瞄点须在车前方 >= 38 px 且 |k| <= 3.8 1/m；
//   2) 朝向原入口反弯的候选（即使近端曲率同号！）一律以 exit_reverse_branch 拒绝；
//   3) 出口已锁且切向与下游走廊对齐时，放行 0、±0.03 1/m 近零微调（下限 -0.06 1/m），
//      杜绝车头对正时把好出口误拒回环内二次绕圈！
inline bool validateRingExitCandidate(const std::vector<cv::Point2f>& center,
                                      const cv::Point2f& vehicle,
                                      const cv::Point2f& preview,
                                      const control::PurePursuitResult& pp,
                                      int exitDir,
                                      bool exitLockedOrAligned,
                                      bool allowAlignedZeroExit,
                                      std::string& rejectReason) {
    if (!pp.valid || !std::isfinite(pp.curvature) || center.size() < 4) {
        rejectReason = "exit_pp_invalid";
        return false;
    }
    const float forwardPx = vehicle.y - preview.y;
    if (forwardPx < 38.f) {
        rejectReason = "exit_preview_close";
        return false;
    }
    if (std::abs(pp.curvature) > 3.8f) {
        rejectReason = "exit_k_excessive";
        return false;
    }
    // 朝向校验：检查整段弦向与后半段切向，严禁桥向反方向（原入口直道）或回卷！
    const cv::Point2f fullChord = center.back() - center.front();
    const float fullLen = static_cast<float>(cv::norm(fullChord));
    const std::size_t midIdx = center.size() / 2;
    const cv::Point2f farChord = center.back() - center[midIdx];
    const float farLen = static_cast<float>(cv::norm(farChord));
    if (fullLen < 20.f || fullChord.y > -10.f) {
        rejectReason = "exit_reverse_branch";
        return false;
    }
    const float fullLatNorm = static_cast<float>(exitDir) * (fullChord.x / fullLen);
    const float farLatNorm = (farLen > 8.f) ? (static_cast<float>(exitDir) * (farChord.x / farLen)) : fullLatNorm;
    // 即使 near preview 曲率同号，只要远端主干显著折向反侧（<-0.28，即拐回原入口支路）或向下回卷，必须拒绝！
    if (fullLatNorm < -0.28f || farLatNorm < -0.32f || (farLen > 8.f && farChord.y > 4.f)) {
        rejectReason = "exit_reverse_branch";
        return false;
    }
    const bool tangentAligned = (std::abs(fullChord.x / fullLen) <= 0.38f && fullChord.y / fullLen <= -0.85f);
    const bool zeroAllowed = allowAlignedZeroExit && (exitLockedOrAligned || tangentAligned);
    const float minExitK = zeroAllowed ? -0.06f : 0.10f;
    if (static_cast<float>(exitDir) * pp.curvature < minExitK) {
        rejectReason = zeroAllowed ? "exit_reverse_k" : "exit_k_below_0p10";
        return false;
    }
    rejectReason.clear();
    return true;
}

struct RingExitMemory {
    bird::RingState phase = bird::RingState::None;
    RingExitBridge bridge;
    control::PurePursuitResult pursuit;
    std::chrono::steady_clock::time_point measuredAt{};
    int missedFrames = 0;

    bool canHold(bird::RingState current, std::chrono::steady_clock::time_point now) const {
        return current == phase && pursuit.valid && missedFrames <= 2 &&
               now - measuredAt <= std::chrono::milliseconds(100);
    }
};

inline RingExitBridge buildMeasuredRingExit(const std::vector<cv::Point2f>& inner,
                                            const std::vector<cv::Point2f>& outer,
                                            const cv::Point2f& corner, bool leftRing,
                                            float roadHalfWidth = config::kRoadHalfWidth,
                                            float handleRatio = 0.34f) {
    const auto at = std::find(outer.begin(), outer.end(), corner);
    if (at == outer.end() || inner.size() < 2) return {};
    const int towardOuter = leftRing ? +1 : -1;
    const float roadWidth = 2.f * roadHalfWidth;
    const auto inferredOuter = bird::offsetToCenter(inner, roadWidth, towardOuter);
    if (inferredOuter.size() < 2) return {};
    const auto& nearOuter = cv::norm(outer.front() - inferredOuter.front()) <= 0.5f * roadHalfWidth
        ? outer : inferredOuter;
    const auto nearDirection = [](const std::vector<cv::Point2f>& edge) {
        return edge[std::min<std::size_t>(6, edge.size() - 1)] - edge.front();
    };
    constexpr std::ptrdiff_t span = 16;
    const float towardExit = leftRing ? -1.f : +1.f;
    for (auto start = at + 1; outer.end() - start > span && start - at <= 18; ++start) {
        const auto chord = start[span] - *start;
        const float length = static_cast<float>(cv::norm(chord));
        if (-chord.y < 55.f || length < 60.f) continue;
        // 严禁桥接到反向弯回原入口的直道（如右环岛转至 260° 时朝左拐回入口！）。
        if (towardExit * (chord.x / length) < -0.22f) continue;
        bool straight = true;
        for (auto pt = start + 1; pt != start + span; ++pt) {
            const auto delta = *pt - *start;
            if (std::abs(chord.x * delta.y - chord.y * delta.x) > 7.f * length) {
                straight = false;
                break;
            }
        }
        if (!straight) continue;
        const std::vector<cv::Point2f> farOuter(start, start + span + 1);
        const auto farInner = bird::offsetToCenter(farOuter, roadWidth, -towardOuter);
        if (farInner.size() != farOuter.size()) continue;
        auto innerBridge = joinRingLandmarks(inner.front(), nearDirection(inner), farInner.front(), chord, handleRatio);
        auto outerBridge = joinRingLandmarks(nearOuter.front(), nearDirection(nearOuter), farOuter.front(), chord, handleRatio);
        if (innerBridge.empty() || outerBridge.empty()) continue;
        innerBridge.insert(innerBridge.end(), farInner.begin() + 1, farInner.end());
        outerBridge.insert(outerBridge.end(), farOuter.begin() + 1, farOuter.end());
        RingExitBridge bridge;
        bridge.left = leftRing ? std::move(innerBridge) : std::move(outerBridge);
        bridge.right = leftRing ? std::move(outerBridge) : std::move(innerBridge);
        std::vector<cv::Point2f> midpoints;
        for (std::size_t i = 0; i < bridge.left.size(); ++i)
            midpoints.push_back((bridge.left[i] + bridge.right[i]) * 0.5f);
        bool laneOpen = true;
        for (std::size_t i = 0; i < midpoints.size(); ++i) {
            const auto forward = midpoints[std::min(i + 1, midpoints.size() - 1)] -
                                 midpoints[i > 0 ? i - 1 : 0];
            const auto across = bridge.right[i] - bridge.left[i];
            const float segLen = static_cast<float>(cv::norm(forward));
            if (forward.y >= -0.1f || across.dot({-forward.y, forward.x}) < roadHalfWidth * segLen ||
                cv::norm(across) > 1.4f * roadWidth) {
                laneOpen = false;
                break;
            }
        }
        if (!laneOpen) continue;
        bridge.center = bird::resamplePoints(midpoints, config::kSampleSpacing);
        bridge.fromMeasuredCorridor = true;
        return bridge;
    }
    return {};
}

// 阶段 3（出环双边补线，根除 Smoking Gun #2 层3死卷二次绕圈 BUG）：
// 层1：实测双边出口（buildMeasuredRingExit）；
// 层2：跨出环缺口扫描远端主直道外沿，按 handleRatio 双边三次 Bézier 桥接；
// 层3：仅在尚未绕满 300° 且有真实锚点/前向内弧时构造有限转角平滑汇出桥（严禁无限常半径回卷进第二圈！）。
inline RingExitBridge buildForcedRingExitBridge(const cv::Mat& road, const cv::Mat& blue, int seedY,
                                                const std::vector<cv::Point2f>& inner,
                                                const std::vector<cv::Point2f>& outer,
                                                const cv::Point2f& outerCorner, bool outerCornerFound,
                                                const cv::Point2f& vehicle, bool leftRing,
                                                float roadHalfWidth, bool seedFound, bool allowForced,
                                                const ring_geo::RingIslandInfo& island = {},
                                                float handleRatio = 0.34f,
                                                float accumYawDeg = 0.f,
                                                bool yawTracked = false) {
    if (outerCornerFound) {
        if (auto measured = buildMeasuredRingExit(inner, outer, outerCorner, leftRing, roadHalfWidth, handleRatio);
            !measured.center.empty()) {
            return measured;
        }
    }

    const int towardExit = leftRing ? -1 : +1; // 从外侧指向环岛/出环转向方向
    const float roadWidth = 2.f * roadHalfWidth;
    const auto nearDirection = [](const std::vector<cv::Point2f>& edge) {
        return edge.size() >= 2
            ? edge[std::min<std::size_t>(6, edge.size() - 1)] - edge.front()
            : cv::Point2f(0.f, -30.f);
    };

    // 层2：跨出环缺口在掩膜上搜寻远端主直道外沿，解决迷宫巡线拐入侧向直道的问题。
    if (outerCornerFound && !road.empty() && !blue.empty() && seedY > 30 &&
        bird::edgeOpensOutward(outer, outerCorner, !leftRing)) {
        const int rows = road.rows, cols = road.cols;
        const int firstY = std::min(static_cast<int>(rows * 0.72f), seedY - 18);
        const int side = leftRing ? -1 : +1; // leftRing 外侧在右(-1)，rightRing 外侧在左(+1)
        const auto toBird = [](int x, int y) {
            return cv::Point2f(UndistInverseMapW[y][x], UndistInverseMapH[y][x]);
        };
        for (int y = firstY; y >= rows / 6; y -= 3) {
            const auto* white = road.ptr<uchar>(y);
            const auto* outside = blue.ptr<uchar>(y);
            for (int x = 0; x < cols;) {
                if (!white[x]) { ++x; continue; }
                const int l = x;
                while (x < cols && white[x]) ++x;
                const int r = x - 1;
                if (r - l < cols / 10) continue;
                const int edgeX = leftRing ? r : l;
                if (edgeX < 9 || edgeX >= cols - 9) continue;
                if (!outside[edgeX + (leftRing ? 4 : -4)]) continue;
                const auto farPt = toBird(edgeX + (leftRing ? -1 : 1), y);
                const float gap = outerCorner.y - farPt.y;
                if (!std::isfinite(gap) || gap < 30.f || gap > 270.f) continue;
                // 严禁向右环岛左侧/左环岛右侧的反方向入口直道跨接！
                if (static_cast<float>(towardExit) * (farPt.x - outerCorner.x) < -12.f) continue;
                std::vector<cv::Point2f> mapped;
                bird::transformPoints(mazeWalk(road, edgeX + (leftRing ? -1 : 1), y, side, true), mapped);
                const auto farOuter = bird::resamplePoints(bird::smoothPoints(mapped), config::kSampleSpacing);
                if (farOuter.size() < 10) continue;
                const auto farChord = farOuter[9] - farOuter.front();
                const float farLen = static_cast<float>(cv::norm(farChord));
                if (-farChord.y < 30.f || farLen < 30.f ||
                    static_cast<float>(towardExit) * (farChord.x / farLen) < -0.18f) continue;
                const auto farInner = bird::offsetToCenter(farOuter, roadWidth, towardExit);
                if (farInner.size() != farOuter.size()) continue;
                const cv::Point2f nearOuterStart = outer.size() >= 2
                    ? outer.front()
                    : (inner.size() >= 2 ? inner.front() - cv::Point2f(static_cast<float>(towardExit) * roadWidth, 0.f)
                                         : cv::Point2f(vehicle.x - static_cast<float>(towardExit) * roadHalfWidth, vehicle.y - 45.f));
                const cv::Point2f nearInnerStart = inner.size() >= 2
                    ? inner.front()
                    : nearOuterStart + cv::Point2f(static_cast<float>(towardExit) * roadWidth, 0.f);
                auto outerBridge = joinRingLandmarks(nearOuterStart, nearDirection(outer), farOuter.front(), farChord, handleRatio);
                auto innerBridge = joinRingLandmarks(nearInnerStart, nearDirection(inner), farInner.front(), farChord, handleRatio);
                if (outerBridge.empty() || innerBridge.empty()) continue;
                outerBridge.insert(outerBridge.end(), farOuter.begin() + 1, farOuter.end());
                innerBridge.insert(innerBridge.end(), farInner.begin() + 1, farInner.end());
                RingExitBridge bridge;
                bridge.left = leftRing ? std::move(innerBridge) : std::move(outerBridge);
                bridge.right = leftRing ? std::move(outerBridge) : std::move(innerBridge);
                std::string rej;
                if (ring_geo::validateAndPairDualEdge(bridge.left, bridge.right, road, island, roadHalfWidth,
                                                      bridge.left, bridge.right, bridge.center, rej) &&
                    bridge.center.size() >= 8) {
                    bridge.fromMeasuredCorridor = true;
                    return bridge;
                }
            }
        }
    }

    // 层3：修复 Smoking Gun #2（不再把车卷回第二圈、不再在 >=295° 阻断 OUT->END！）：
    //   1) 已转满 >= 295° 时不再生成强制弯曲出环弧，交由出环直道/封口接管；
    //   2) 必须有真实出环角点或前向内弧；
    //   3) 有限转角平滑汇出：弧线在转向出环方向后自动拉直，绝不无限死卷回环内！
    if (!allowForced || !seedFound) return {};
    if (yawTracked && accumYawDeg >= 295.f) return {};

    std::vector<cv::Point2f> prefixOuter;
    cv::Point2f startOuter;
    cv::Point2f heading(0.f, 0.f);
    bool hasValidHeading = false;
    bool anchoredAtCorner = false;
    if (outerCornerFound && outer.size() >= 4) {
        const auto at = std::find(outer.begin(), outer.end(), outerCorner);
        if (at != outer.end()) {
            const std::size_t idx = static_cast<std::size_t>(std::distance(outer.begin(), at));
            if (idx >= 3 && (outer.front().y - outer[idx].y) >= 20.f) {
                const std::size_t anchor = idx > 1 ? idx - 1 : idx;
                const std::size_t backIdx = anchor >= 6 ? anchor - 6 : 0;
                const cv::Point2f d = outer[anchor] - outer[backIdx];
                const float len = static_cast<float>(cv::norm(d));
                if (len > 1e-3f && d.y / len <= -0.35f) {
                    prefixOuter.assign(outer.begin(), outer.begin() + static_cast<std::ptrdiff_t>(anchor + 1));
                    startOuter = prefixOuter.back();
                    heading = d / len;
                    hasValidHeading = true;
                    anchoredAtCorner = true;
                }
            }
        }
    }
    const bool innerValidForward = inner.size() >= 8 && (inner.front().y - inner.back().y) >= 40.f;
    if (!anchoredAtCorner) {
        // 无真实出环角点且无真实前向内环弧（如视频 #42 仅剩底边水平红蓝横线），直接拒绝硬补线！
        if (!innerValidForward) return {};
        const bool outerValidForward = outer.size() >= 6 && (outer.front().y - outer.back().y) >= 30.f;
        if (outerValidForward) {
            const cv::Point2f d = outer[5] - outer.front();
            const float len = static_cast<float>(cv::norm(d));
            if (len > 1e-3f && d.y / len <= -0.35f) {
                startOuter = outer.front();
                heading = d / len;
                hasValidHeading = true;
            }
        }
        if (!hasValidHeading) {
            const auto inf = bird::offsetToCenter(inner, roadWidth, -towardExit);
            if (inf.size() < 6) return {};
            const cv::Point2f d = inner[5] - inner.front();
            const float len = static_cast<float>(cv::norm(d));
            if (len <= 1e-3f || d.y / len > -0.35f) return {};
            startOuter = inf.front();
            heading = d / len;
            hasValidHeading = true;
        }
    }
    if (!hasValidHeading) return {};
    // 限制起弧切向不偏过 48°（修复实车视频 #4/#12 因 55°~81° 侧向起弧把内推中线砸到车轮旁导致 k=-10.95 1/m）。
    if (heading.y > -0.66f) {
        const float sx = heading.x >= 0.f ? 1.f : -1.f;
        heading = cv::Point2f(sx * 0.751f, -0.66f);
    }

    std::vector<cv::Point2f> tailArc;
    if (inner.size() >= 8) {
        const auto inferredOuter = bird::offsetToCenter(inner, roadWidth, -towardExit);
        if (inferredOuter.size() >= 8) {
            std::size_t bestIdx = 0;
            float bestAhead = 0.f;
            for (std::size_t i = 4; i < inferredOuter.size(); ++i) {
                const float ahead = startOuter.y - inferredOuter[i].y;
                if (ahead >= 45.f && ahead <= 300.f && ahead > bestAhead) {
                    bestAhead = ahead;
                    bestIdx = i;
                }
            }
            if (bestIdx > 0) {
                tailArc = joinRingLandmarks(startOuter, heading * 30.f, inferredOuter[bestIdx]);
                if (!tailArc.empty()) tailArc = bird::resamplePoints(tailArc, config::kSampleSpacing);
            }
        }
    }
    if (tailArc.size() < 8) {
        tailArc.clear();
        // 自适应大小环岛真实外径：优先使用实测圆岛半径 + 路宽（小环 ~309 px，大环 ~352 px），
        // 避免写死单一小半径导致大环岛出环过早内切或弯折。
        const bool alreadyAngled = static_cast<float>(towardExit) * heading.x >= 0.42f;
        const float measuredOuterR = (island.valid && island.radius >= 60.f && island.radius <= 240.f)
            ? std::clamp(island.radius + roadWidth, 2.75f * roadHalfWidth, 4.10f * roadHalfWidth)
            : (alreadyAngled ? 3.80f : 2.75f) * roadHalfWidth;
        const float radius = alreadyAngled ? std::max(measuredOuterR, 3.80f * roadHalfWidth) : measuredOuterR;
        const float spacing = config::kSampleSpacing;
        const float dth = static_cast<float>(towardExit) * (spacing / radius);
        const float c = std::cos(dth), s = std::sin(dth);
        cv::Point2f pt = startOuter;
        cv::Point2f h = heading;
        tailArc.push_back(pt);
        // 限制最大累计偏转角（接近 270..295° 出口段时最多微调 ~20° 后平滑拉直出环，绝不卷回第二圈！）
        const float maxTurnRad = (yawTracked && accumYawDeg >= 260.f) ? 0.35f : 0.72f;
        float turnedRad = 0.f;
        const int maxSteps = anchoredAtCorner ? 28 : 34;
        for (int i = 0; i < maxSteps; ++i) {
            if (turnedRad < maxTurnRad) {
                const cv::Point2f nextH(h.x * c - h.y * s, h.x * s + h.y * c);
                if (nextH.y <= -0.60f) {
                    h = nextH;
                    turnedRad += std::abs(dth);
                }
            }
            pt += h * spacing;
            tailArc.push_back(pt);
        }
    }
    std::vector<cv::Point2f> outerArc;
    if (!prefixOuter.empty()) {
        outerArc = std::move(prefixOuter);
        if (tailArc.size() > 1) outerArc.insert(outerArc.end(), tailArc.begin() + 1, tailArc.end());
        // 在内推中线前先平滑拼接角处切向，避免 offsetToCenter 在出环拐点处产生波纹。
        outerArc = bird::resamplePoints(bird::smoothPoints(outerArc, 3), config::kSampleSpacing);
    } else {
        outerArc = bird::resamplePoints(bird::smoothPoints(tailArc, 2), config::kSampleSpacing);
    }
    auto innerArc = bird::offsetToCenter(outerArc, roadWidth, towardExit);
    auto center = bird::offsetToCenter(outerArc, roadHalfWidth, towardExit);
    if (center.size() < 8 || innerArc.size() != outerArc.size()) return {};
    // 若实测内环弧仍可见，在合理距离内融合真实内边，避免中线偏向内岛。
    if (inner.size() >= 8) {
        const float tolSq = (0.65f * roadHalfWidth) * (0.65f * roadHalfWidth);
        for (std::size_t i = 0; i < center.size(); ++i) {
            cv::Point2f bestMatch;
            float bestDist = tolSq;
            bool matched = false;
            for (const auto& s : inner) {
                const auto delta = s - innerArc[i];
                const float d2 = delta.dot(delta);
                if (d2 < bestDist) { bestDist = d2; bestMatch = s; matched = true; }
            }
            if (matched) {
                innerArc[i] = bestMatch;
                center[i] = (outerArc[i] + bestMatch) * 0.5f;
            }
        }
    }
    RingExitBridge bridge;
    bridge.left = leftRing ? std::move(innerArc) : std::move(outerArc);
    bridge.right = leftRing ? std::move(outerArc) : std::move(innerArc);
    bridge.center = bird::resamplePoints(bird::smoothPoints(center, 3), config::kSampleSpacing);
    // 铁律校验：在真实掩膜下，强制出环中线必须 80%+ 落在白色路面且绝不切穿暗区（彻底根治视频 #36~#85 黑地画假弧）。
    if (!road.empty() && !ring_geo::isPathCollisionFree(road, bridge.center, island, roadHalfWidth)) {
        return {};
    }
    return bridge;
}

// 参考 icar-pd：用同侧上下端点补线。远端双边须位于驶入方向且宽度合理。
inline bool bridgeMeasuredCross(const cv::Mat& road, const cv::Mat& blue, int seedY,
                                const std::vector<cv::Point2f>& left,
                                const std::vector<cv::Point2f>& right,
                                const cv::Point2f& lowerLeft, const cv::Point2f& lowerRight,
                                std::vector<cv::Point2f>& fillLeft, std::vector<cv::Point2f>& fillRight) {
    if (road.empty() || blue.empty() || left.empty() || right.empty()) return false;
    const auto leftAt = std::find(left.begin(), left.end(), lowerLeft);
    const auto rightAt = std::find(right.begin(), right.end(), lowerRight);
    if (leftAt == left.end() || rightAt == right.end()) return false;
    const auto mouth = (lowerLeft + lowerRight) * 0.5f;
    const auto approach = mouth - (left.front() + right.front()) * 0.5f;
    const float width = lowerRight.x - lowerLeft.x;
    if (approach.y > -15.f || width < 60.f || width > 360.f) return false;
    const float slope = approach.x / approach.y;
    const int rows = road.rows;
    const int cols = road.cols;
    const int firstY = std::min(static_cast<int>(rows * 0.65f), seedY - 24);
    auto toBird = [](int x, int y) {
        return cv::Point2f(UndistInverseMapW[y][x], UndistInverseMapH[y][x]);
    };
    auto follow = [&](int x, int y, int side) {
        std::vector<cv::Point2f> mapped;
        bird::transformPoints(mazeWalk(road, x, y, side, true), mapped);
        return bird::resamplePoints(bird::smoothPoints(mapped), config::kSampleSpacing);
    };
    for (int y = firstY; y >= rows / 6; y -= 3) {
        const auto* white = road.ptr<uchar>(y);
        const auto* outside = blue.ptr<uchar>(y);
        for (int x = 0; x < cols;) {
            if (!white[x]) { ++x; continue; }
            const int l = x;
            while (x < cols && white[x]) ++x;
            const int r = x - 1;
            if (l < 9 || r >= cols - 9 || r - l < cols / 10 ||
                !outside[l - 4] || !outside[r + 4]) continue;
            const auto farL = toBird(l + 1, y), farR = toBird(r - 1, y);
            const auto mid = (farL + farR) * 0.5f;
            const float gap = mouth.y - mid.y;
            const float farWidth = farR.x - farL.x;
            if (!std::isfinite(gap) || !std::isfinite(farWidth) ||
                gap < 30.f || gap > 390.f || farWidth < 0.55f * width || farWidth > 1.65f * width ||
                std::abs(mid.x - (mouth.x - slope * gap)) > 0.32f * width ||
                farL.y > lowerLeft.y - 20.f || farR.y > lowerRight.y - 20.f) continue;
            const auto farEdgeL = follow(l + 1, y, +1), farEdgeR = follow(r - 1, y, -1);
            if (farEdgeL.size() < 12 || farEdgeR.size() < 12) continue;
            const auto followsApproach = [slope](const std::vector<cv::Point2f>& edge) {
                const auto d = edge[10] - edge.front();
                return d.y < -25.f && std::abs(d.x - slope * d.y) < 28.f;
            };
            if (!followsApproach(farEdgeL) || !followsApproach(farEdgeR)) continue;
            fillLeft = ring_geo::connectCrossEdge({left.begin(), leftAt + 1}, lowerLeft, farEdgeL, slope);
            fillRight = ring_geo::connectCrossEdge({right.begin(), rightAt + 1}, lowerRight, farEdgeR, slope);
            if (fillLeft.size() < 4 || fillRight.size() < 4) continue;
            return true;
        }
    }
    return false;
}

// 入环只用车前目标。可测到的局部圆弧提供转弯前馈，避免近端预瞄刚好贴着车头时给出过小曲率。
inline control::PurePursuitResult calculateRingInPursuit(
    const std::vector<cv::Point2f>& center, const cv::Point2f& vehicle, float lookahead,
    int turnDirection, bool requireMeasuredArc, cv::Point2f& target,
    bool useArcFeedforward = true, float extraLookahead = 0.f) {
    if (center.size() < 2) return {};
    const float aheadY = vehicle.y - 14.f;
    const auto first = std::find_if(center.begin(), center.end(),
        [aheadY](const cv::Point2f& p) { return p.y < aheadY; });
    if (first == center.end()) return {};
    auto last = first;
    float distance = 0.f;
    for (auto next = std::next(first); next != center.end() && next->y < aheadY; ++next) {
        distance += static_cast<float>(cv::norm(*next - *last));
        last = next;
        if (distance >= lookahead) break;
    }
    if (distance < 10.f) return {};
    target = *last;
    auto pp = control::calculatePurePursuit(vehicle, target, config::kMetersPerPixel,
                                             config::kWheelBaseMeters);
    if (!pp.valid) return {};

    // 两组三点圆须给出方向一致、接近的曲率，排除折角或孤立跳点。
    float arc = 0.f;
    constexpr std::ptrdiff_t stride = 4;
    if (useArcFeedforward && center.end() - first >= 2 * stride + 3) {
        const auto curvatureAt = [](auto i) {
            const auto ab = i[stride] - i[0];
            const auto bc = i[2 * stride] - i[stride];
            const double length = cv::norm(ab) * cv::norm(bc) * cv::norm(ab + bc);
            return length > 1e-3 ? static_cast<float>(
                2.0 * (ab.x * bc.y - ab.y * bc.x) / (length * config::kMetersPerPixel)) : 0.f;
        };
        const float k1 = turnDirection * curvatureAt(first);
        const float k2 = turnDirection * curvatureAt(first + 2);
        if (std::min(k1, k2) >= 0.65f && std::max(k1, k2) <= 5.f &&
            std::max(k1, k2) <= 2.f * std::min(k1, k2))
            arc = 0.5f * (k1 + k2);
    }
    if (requireMeasuredArc && arc <= 0.f) return {};
    const float pursuit = turnDirection * pp.curvature;
    // 真实弧度可以补足小曲率。目标已明显在反方向时，交给丢帧处理。
    if (pursuit < -0.25f || std::max(pursuit, arc) < 0.65f) return {};
    float curvature = std::max(pursuit, arc);
    if (extraLookahead > 0.f && pursuit < arc && curvature < 5.f) {
        // 仅用实际可见中线加预瞄。量到更强的同向转弯时，把预瞄增量加到原曲率上。
        const float extendedLookahead = lookahead + extraLookahead;
        float extendedDistance = distance;
        auto farther = last;
        for (auto next = std::next(last); next != center.end() && next->y < aheadY; ++next) {
            extendedDistance += static_cast<float>(cv::norm(*next - *farther));
            farther = next;
            if (extendedDistance >= extendedLookahead) break;
        }
        if (farther != last && extendedDistance >= extendedLookahead) {
            const auto extended = control::calculatePurePursuit(vehicle, *farther,
                config::kMetersPerPixel, config::kWheelBaseMeters);
            const float inward = turnDirection * extended.curvature;
            if (extended.valid && inward > std::max(0.f, pursuit)) {
                curvature += inward - pursuit;
                pp = extended;
                target = *farther;
            }
        }
    }
    pp.curvature = turnDirection * std::min(5.f, curvature);
    pp.steeringDegrees = std::atan(config::kWheelBaseMeters * pp.curvature) * 180.f / static_cast<float>(CV_PI);
    return pp;
}

// 精确欧氏预瞄圆交点：求路径 center 与以 vehicle 为圆心、lookahead 为半径的圆的线性插值交点，
// 确保实际预瞄弦长精确等于标定 lookahead（消除补线起点靠前时按弧长累加把 L_d 拉长 1.5x~2x 导致的曲率失真）。
inline bool findEuclideanPreviewPoint(const std::vector<cv::Point2f>& center,
                                      const cv::Point2f& vehicle,
                                      cv::Point2f& previewPoint,
                                      float lookahead) {
    if (center.size() < 2 || !std::isfinite(lookahead) || lookahead <= 0.f) return false;
    const float aheadY = vehicle.y - 12.f;
    std::size_t startIdx = 0;
    float bestD2 = std::numeric_limits<float>::max();
    bool foundAhead = false;
    for (std::size_t i = 0; i < center.size(); ++i) {
        if (center[i].y >= aheadY) continue;
        const auto d = center[i] - vehicle;
        const float d2 = d.dot(d);
        if (d2 < bestD2) { bestD2 = d2; startIdx = i; foundAhead = true; }
    }
    if (!foundAhead) return false;
    if (bestD2 >= lookahead * lookahead) {
        previewPoint = center[startIdx];
        return true;
    }
    for (std::size_t i = startIdx + 1; i < center.size(); ++i) {
        if (center[i].y >= aheadY) continue;
        const cv::Point2f a = center[i - 1];
        const cv::Point2f b = center[i];
        const float da = static_cast<float>(cv::norm(a - vehicle));
        const float db = static_cast<float>(cv::norm(b - vehicle));
        if (db >= lookahead) {
            const float denom = db - da;
            const float t = denom > 1e-4f ? std::clamp((lookahead - da) / denom, 0.f, 1.f) : 1.f;
            previewPoint = a + (b - a) * t;
            return true;
        }
    }
    previewPoint = center.back();
    return previewPoint.y < aheadY;
}

// 诚实精确的补线弯道 Pure Pursuit：
// 1) 始终以精确欧氏预瞄圆求交，保证 k === 2*Δx / L_d^2 与画面 PREVIEW 严格几何一致（绝不偷改 k 脱离预瞄点）；
// 2) 若当前短预瞄刚好被车身微小侧偏抵消、且长弦圆拟合（非噪点三点圆）确认前方为真实弯道时，
//    仅把 PREVIEW 沿中线适度前推到 lookahead + extraLookahead，再按该真实 PREVIEW 点严格计算 Pure Pursuit！
inline control::PurePursuitResult calculateCurvedPathPursuit(
    const std::vector<cv::Point2f>& center, const cv::Point2f& vehicle, float lookahead,
    int turnDirection, cv::Point2f& target, float extraLookahead = 40.f) {
    if (center.size() < 2) return {};
    if (!findEuclideanPreviewPoint(center, vehicle, target, lookahead)) return {};
    auto pp = control::calculatePurePursuit(vehicle, target, config::kMetersPerPixel,
                                            config::kWheelBaseMeters);
    if (!pp.valid || turnDirection == 0 || extraLookahead <= 0.f) return pp;

    // 仅当远端欧氏预瞄点（lookahead + extraLookahead）给出更明确、同向的真实 Pure Pursuit 曲率，
    // 且当前短预瞄偏小（如车身微偏抵消弯道起弧）时，平滑推进预瞄点——但曲率始终 100% 等于该预瞄点的精确 Pure Pursuit！
    const float kNear = turnDirection * pp.curvature;
    if (kNear >= -0.35f && kNear < 1.2f) {
        cv::Point2f farTarget;
        if (findEuclideanPreviewPoint(center, vehicle, farTarget, lookahead + extraLookahead)) {
            const auto ppFar = control::calculatePurePursuit(vehicle, farTarget,
                config::kMetersPerPixel, config::kWheelBaseMeters);
            const float kFar = turnDirection * ppFar.curvature;
            if (ppFar.valid && kFar > kNear + 0.25f) {
                target = farTarget;
                pp = ppFar;
            }
        }
    }
    return pp;
}

// 入口处内弧可能先靠近车，再向外展开。在原距离转不进去时，只试更近的实测弧点。
inline control::PurePursuitResult calculateVisibleRingArc(
    const std::vector<cv::Point2f>& center, const cv::Point2f& vehicle, float lookahead,
    int direction, cv::Point2f& target) {
    for (float scale : {1.f, 0.75f, 0.625f}) {
        const float range = scale == 1.f ? lookahead : std::max(40.f, lookahead * scale);
        if (scale < 1.f && range >= lookahead) continue;
        const auto pp = calculateRingInPursuit(center, vehicle, range, direction, true, target,
                                               true, scale == 1.f ? 20.f : 0.f);
        if (pp.valid) return pp;
    }
    return {};
}

enum class RingInAction { Measured, Estimated, Wait, Abandon };

// 只存最后一帧可信的入环转向和参与该转向的补边。
class RingInContinuity {
public:
    RingInAction update(int direction, control::PurePursuitResult& pp,
                        std::chrono::steady_clock::time_point now, bool requireInwardTurn = true,
                        const std::vector<cv::Point2f>* bridge = nullptr, float travelM = 0.f) {
        if (direction_ != direction) {
            *this = {};
            direction_ = direction;
        }
        if (pp.valid && std::isfinite(pp.curvature) &&
            (!requireInwardTurn || direction * pp.curvature >= 0.65f)) {
            last_ = pp;
            lastTime_ = now;
            misses_ = 0;
            blindTravelM_ = 0.f;
            if (bridge) lastBridge_ = *bridge;
            else lastBridge_.clear();
            return RingInAction::Measured;
        }
        pp = {};
        blindTravelM_ += std::max(0.f, travelM);
        if (blindTravelM_ > 0.20f || (++misses_ > 4 && lastBridge_.empty()) ||
            (last_.valid && now - lastTime_ > std::chrono::milliseconds(160)))
            return RingInAction::Abandon;
        if (!last_.valid) return RingInAction::Wait;
        pp = last_;
        return RingInAction::Estimated;
    }
    const std::vector<cv::Point2f>& lastBridge() const { return lastBridge_; }
    bool hasLast() const { return last_.valid; }
    std::chrono::steady_clock::time_point lastMeasuredAt() const { return lastTime_; }
    void rememberAppliedCommand(const control::PurePursuitResult& command) {
        if (last_.valid && misses_ == 0 && command.valid) last_ = command;
    }

private:
    int direction_ = 0;
    int misses_ = 0;
    float blindTravelM_ = 0.f;
    control::PurePursuitResult last_;
    std::vector<cv::Point2f> lastBridge_;
    std::chrono::steady_clock::time_point lastTime_{};
};


// 寻找起始行。
// 从底部向上寻找第一个满足以下条件的候选行：
// 1. 有一段足够宽的连续亮区；
// 2. 亮区两端都在画面内，并保留 margin 边缘余量；
// 3. 两端外侧平均亮度小于赛道平均亮度的 wallRatio 倍。

inline bool findMazeStartRow(const cv::Mat& gray, int& seedY, int& leftX, int& rightX)
{
    const int margin      = 5;   // 边缘安全余量；调整巡线窗口时需同步检查
    const int minRunRatio = 6;   // 亮区宽度至少为图像宽度的 1/6
    const int probe       = 4;   // 亮区外侧探测像素数
    const double wallRatio = 0.55;   // 外侧像素与赛道平均亮度的比例上限

    if (gray.empty() || gray.type() != CV_8UC1) return false;

    const int W = gray.cols, H = gray.rows;
    const int minRun = W / minRunRatio;

    // 起始行保留底边余量，避免被巡线函数的边界条件拒绝。
    cv::Mat thresholdScratch; // 仅复用一行阈值输出，不生成整幅二值图。
    for (int y = H - margin; y >= H / 6; --y) {
        const int brightThres = static_cast<int>(cv::threshold(gray.row(y), thresholdScratch,
            0, 255, cv::THRESH_BINARY | cv::THRESH_OTSU));
        const uchar* row = gray.ptr<uchar>(y);
        int bestLen = 0, bestL = -1, bestR = -1, runStart = -1;

        for (int x = 0; x < W; ++x) {
            const bool bright = row[x] > brightThres;
            if (bright && runStart < 0) runStart = x;
            if ((!bright || x == W - 1) && runStart >= 0) {
                const int end = bright ? x : x - 1;
                const int len = end - runStart + 1;
                if (len > bestLen) 
                { bestLen = len; bestL = runStart; bestR = end; }
                runStart = -1;
            }
        }

        if (bestLen < minRun) continue;
        if (bestL < margin || bestR > W - 1 - margin) continue;

        // 估计候选亮区的平均亮度。
        double trackSum = 0;
        int trackCnt = 0;
        for (int x = bestL; x <= bestR; x += 7) { trackSum += row[x]; ++trackCnt; }
        if (trackCnt == 0) continue;
        const double trackMean = trackSum / trackCnt;

        // 检查两端外侧是否足够暗，过滤亮度渐变等造成的假边界。
        double lSum = 0, rSum = 0;
        for (int k = 1; k <= probe; ++k) {
            lSum += row[bestL - k];
            rSum += row[bestR + k];
        }
        const double wallMax = trackMean * wallRatio;
        if (lSum / probe < wallMax && rSum / probe < wallMax) {
            seedY = y; leftX = bestL; rightX = bestR;
            return true;
        }
    }
    return false;
}

// 断口横边在鸟瞰图中横跨一条车道，法向给出跨越方向。拒绝裁切边、横墙和侧方邻道。
inline bool measureGapEnd(const cv::Mat& road, const cv::Mat& blue, const cv::Point2f& vehicle,
                          vision_link::TrackObservation& observation) {
    if (road.empty() || blue.empty()) return false;
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(road, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE);
    for (const auto& contour : contours) {
        if (cv::boundingRect(contour).br().y < road.rows - 12 || cv::contourArea(contour) < 3000) continue;
        std::vector<cv::Point2f> mapped, polygon;
        bird::transformPoints(contour, mapped);
        cv::approxPolyDP(mapped, polygon, 5.f, true);
        for (std::size_t i = 0; i < polygon.size(); ++i) {
            auto a = polygon[i], b = polygon[(i + 1) % polygon.size()];
            if (a.x > b.x) std::swap(a, b);
            const float width = static_cast<float>(cv::norm(b - a));
            if (!(width > 1.50f * config::kRoadHalfWidth && width < 2.22f * config::kRoadHalfWidth)) continue;
            const auto right = (b - a) / width;
            if (right.x < 0.38f) continue;
            const cv::Point2f forward(right.y, -right.x);
            const auto measuredMid = (a + b) * 0.5f;
            auto mid = measuredMid;
            const auto outside = [&](float sign) {
                const auto tip = bird::transformBirdPointToImage(sign < 0.f ? a : b);
                return tip.x < 8 || tip.x >= road.cols - 8 ||
                       bird::transformBirdPointToImage(mid + right * (sign * width * 0.59f) - forward * 15.f).x < 0;
            };
            const bool clipLeft = outside(-1.f), clipRight = outside(1.f);
            if (clipLeft && clipRight) continue;
            if (width < 1.78f * config::kRoadHalfWidth) {
                if (!clipLeft && !clipRight) continue;
                mid = clipLeft ? b - right * config::kRoadHalfWidth : a + right * config::kRoadHalfWidth;
            }
            const float distance = (mid - vehicle).dot(forward) * config::kMetersPerPixel;
            const float offset = (mid - vehicle).dot(right) * config::kMetersPerPixel;
            if (distance < 0.09f || distance > 0.60f || std::abs(offset) > 0.34f) continue;
            auto seen = [&](const cv::Mat& mask, float x, float y) {
                const auto p = bird::transformBirdPointToImage(measuredMid + right * (width * x) + forward * y);
                return p.x > 2 && p.y > 2 && p.x < mask.cols - 3 && p.y < mask.rows - 3 &&
                       cv::countNonZero(mask(cv::Rect(p.x - 2, p.y - 2, 5, 5))) >= 16;
            };
            int paired = 0, clear = 0;
            for (int j = -4; j <= 4; ++j) {
                const float u = j * 0.1f;
                if (seen(road, u, -12.f) && seen(blue, u, 12.f)) ++paired;
                if (seen(blue, u, 85.f)) ++clear;
            }
            if (paired < 7 || clear < (clipLeft || clipRight ? 4 : 6) || (!clipLeft && !seen(blue, -0.59f, -15.f)) ||
                (!clipRight && !seen(blue, 0.59f, -15.f))) continue;
            observation = {};
            observation.element = vision_link::Element::Gap;
            observation.validMask = vision_link::HeadingValid | vision_link::LateralValid | vision_link::DistanceValid;
            observation.confidence = 900;
            observation.headingMrad = std::lround(std::atan2(right.y, right.x) * 1000.f);
            observation.lateralMm = std::lround(offset * 1000.f);
            observation.distanceMm = std::lround(distance * 1000.f);
            return true;
        }
    }
    return false;
}

static bird::CrossStateMachine crossMachine;
static bird::CenterLineSelector centerSelector;
static bird::RingStateMachine ringMachine;
struct RingMouthCandidate {
    int side = 0;  // -1 左，+1 右
    cv::Point lower{-1, -1};
    std::chrono::steady_clock::time_point expiresAt{};
    std::vector<cv::Point2f> lastSeal;
    std::chrono::steady_clock::time_point sealAt{};

    bool active(std::chrono::steady_clock::time_point now) const {
        return side != 0 && now < expiresAt;
    }
};
static RingMouthCandidate ringMouth;
static virtual_edge::RingApproachMemory approachMemory;
static RingInContinuity ringInContinuity;
static RingExitMemory ringExitMemory;
// 借鉴 icar-pd 帧间时序记忆：抑制 120° 远端分叉角点与十字远端出口的单帧闪烁/反光跳变。
struct SpurroadCornerMemory {
    bool valid = false;
    int side = 0; // -1 左环岛，+1 右环岛
    cv::Point2f corner{0.f, 0.f};
    std::chrono::steady_clock::time_point updatedAt{};
    int missedFrames = 0;
};
struct CrossBridgeMemory {
    bool valid = false;
    cv::Point2f upperL{0.f, 0.f}, upperR{0.f, 0.f};
    std::chrono::steady_clock::time_point updatedAt{};
};
static SpurroadCornerMemory ringCornerMemory;
static CrossBridgeMemory crossBridgeMemory;
static virtual_edge::VirtualTrack virtualCrossTrack;
static virtual_edge::VirtualTrack cornerTrack;
static int pendingExitBend = 0;
static virtual_edge::VirtualTrack virtualRingInTrack;
static virtual_edge::VirtualTrack virtualRingOutTrack;
static virtual_edge::VirtualTrack virtualYellowTrack;
static obstacle_nav::FrenetYellowBypass frenetYellowBypass;
static int ringRetryCooldown = 0;
static int departedRingSide = 0;
static float ringAntiReentryRemainM = 0.f;
static float ringAntiReentryRemainSec = 0.f;
static int ringIslandSide = 0;
static int ringIslandStreak = 0;
// 处理连续帧时复用状态机，保留断路阶段和路障轨迹；resetVisionState 会清空它们。
static task::GapStateMachine gapMachine;
static obstacle::Stabilizer obstacleStabilizer;
// 路障隔帧检测的跨帧缓存：只在检测帧推进稳定器，跳帧帧复用上一帧结果。
static obstacle::Observation lastObstacleObservation;
static int obstacleFrameCounter = 0;
static int framesSinceMeasuredTrack = 1000;
static float recentTurnSeconds = 0.f;
static float recentTurnDirection = 0.f;
static float lastRingTurnKappa = 0.f;
static float ringMeasuredIslandRadiusPx = 0.f;
static int offTrackRingLostFrames = 0;
static float offTrackRingLostSec = 0.f;
static std::vector<cv::Point2f> ringExitHandoffCenter;
static float ringExitHandoffRemainM = 0.f;
static float ringExitHandoffTotalM = 0.20f;
static std::int64_t lastRingMotionImageUs = -1;
static bool hasLastRingMeasured = false;
static std::chrono::steady_clock::time_point lastRingMeasuredAt{};
static float ringMemoryTravelM = 0.f;
static obstacle_task::Machine obstacleTaskMachine;
static zebra::Stabilizer zebraStabilizer;
static mpc::LinearTimeVaryingMpc ltvMpc;
// 图像处理入口可选择原灰度算法或新增 HSV 前端，便于同一数据集对比。
enum class TrackMode { Gray, Hsv };
struct ProcessOptions {
    bool renderDiagnostics = true; // 兼容旧调用；主程序根据显示、存图和 TCP 订阅按需关闭绘图。
    TrackMode mode = TrackMode::Gray; // retain the old behavior for old callers
    track::FrontendConfig frontend;
    cv::Point2f vehiclePoint{config::kVehicleX, config::kVehicleY}; // 鸟瞰坐标系中的车辆参考点。
    float lookaheadPx = config::kLookahead; // 预瞄距离（鸟瞰像素）；场上可用 --lookahead 覆盖。
    float ringLookaheadPx = 95.f; // 环岛专用近预瞄距离（鸟瞰像素，默认 95 px，防止 135 px 弦割内切/进不去出不来）；--ring-lookahead 覆盖。
    float ringSpeedMps = 0.f; // 真实车速（来自 F407 STATUS v2/v3）；用于入环提前量及虚拟边线 SE(2) 推进。
    bool ringSpeedKnown = false; // true 表示 ringSpeedMps 来自 F407 实测（含停车 0.0 m/s），禁止虚拟边线用假车速盲推抽风。
    float speedCmdMps = 0.f; // F407 规划车速（STATUS v5）；远端预瞄按它而非瞬时车速计算刹车距离。
    bool speedCmdKnown = false;
    float frameDtSec = 0.f;   // 可选固定帧间隔（秒）；0 表示使用 steady_clock 实测墙钟间隔。
    std::int64_t imageTimestampUs = -1; // 可注入单调图像时间戳（微秒）；<0 时使用 steady_clock::now()。
    float gyroRateRadSec = 0.f; // 可选实测偏航角速度（rad/s，左正右负）；有效时直接供环岛积分角门禁使用。
    bool gyroRateValid = false;
    ring_motion::RingMotionDelta ringMotion; // STATUS v5 实测运动增量缓存插值输出（优先于 gyroRate / speed*kappa）。
    float ringEntryLeadMs = 65.f;        // 入环提前量补偿（ms），首轮可调参数 0..120 ms。
    float ringBezierHandleRatio = 0.34f; // 入/出环双边三次贝塞尔控制柄比例，首轮可调参数 0.20..0.45。
    float ringExitHandoffM = 0.20f;      // 出环交接衰减距离（m），首轮可调参数 0.10..0.35 m。
    float ringEntryTargetSpeedMps = 0.75f; // 可达入环目标速度 u（用于 BEGIN 阶段 d_brake 制动距离计算）。
    float ringConservativeDecelMps2 = 3.2f; // 保守减速度 a > 0（m/s²），供 d_brake = max(0,(v^2-u^2)/(2a)) + v*T + m。
    float ringLatencyP95Sec = 0.065f;      // 感知到执行 P95 延迟 T（s）。
    float ringBrakeMarginM = 0.12f;        // 制动距离安全余量 m（m）。
    bool ringAllowAlignedZeroExit = true;  // 第 4 节：已锁定且切向对齐的出口允许近零曲率（0、±0.03 1/m）。
    // 路障检测默认**关闭**：当前只调巡线/元素，不做路障绕行，省下每帧约 2 ms。
    // 需要路障时用 --obstacle（或 --obstacle-every N）打开。
    bool enableObstacle = false;
    bool enableZebra = true; // 斑马线起终点/计圈检测（耗时 <0.25ms），仅在 HSV 普通直道上报 FinishCandidate(7)
    // 打开后每隔 N 帧做一次（N>=1）。跳帧时沿用上一帧候选，稳定器不被推进，
    // 因此确认延迟按 N 放大：N=2 时 3 次命中约需 5-6 帧而不是 3 帧。
    int obstacleEvery = 1;
    // true 时，视觉识别到黄色路障后直接用三阶贝塞尔绕障中心线接管 Pure Pursuit 曲率；
    // 默认 false：保留直道中线让 F407 控制端在触发距离内以零偏航初值切入 200 Hz 贝塞尔惯导绕障，
    // 同时视觉画面仍绘制贝塞尔绕障预览曲线与距离标定。
    bool yellowBezierSteer = false;
    bool singleEdgePreview = false; // HSV 双边检测失败时，允许用可信单边生成调试预瞄。
    // true：单边推算曲率按“实测”发布（mask=bit2、置信度 1000，不带 bit4）。
    // 这是控制端安全语义的变更：控制端将不再对它做 200 ms 衰减兜底。
    bool singleEdgeTrusted = false;
    // true：单边可见长度不足时，沿末端圆弧延长出模拟边线再推中线/预瞄。
    bool singleEdgeArcExtend = false;
    bool crossFill = true; // 十字路口按拐点前走向延长左右边线再推算中线。
    bool enableMpc = false; // Step 2：启用 10 步盲区记忆约束 LTV-MPC（含内岛走廊硬约束）；main.cpp 默认开启，--no-mpc 回退 Step 1 LQR。
    bool enableRacingLine = true; // 普通双边赛道按曲率向弯内偏移 0..10.0 cm 的赛车线（缩短路径/降低圈速）；环岛/十字/单边/补线禁用。
    mpc::Config mpcConfig;
    vision_link::CurvatureOptions curvature; // 默认关闭；确认几何标定后才允许曲率进入通信观测。
    task::GapInput gapInput; // 由路线/编码器/IMU/控制接口提供的断路输入。
    bool gapInputProvided = false; // 测试或实际集成层已提供本帧断路数据时设为 true。
    int lap = 0; // 当前圈数；由控制/路线层提供，未知时保持 0 并暂停路障策略。
    std::uint32_t obstacleAckEventId = 0; // 控制层正在确认的路障事件编号。
    obstacle_task::Ack obstacleAck = obstacle_task::Ack::None; // 控制层对事件的接收/完成/拒绝反馈。
    bool obstacleTaskInputProvided = false; // 收到有效圈数和确认数据后设为 true。
};
// 每帧结果包：保存巡线/场景/预瞄输出和可视化中间图，供回放日志使用。
struct FrameResult {
    bool seedFound = false;
    bool singleEdge = false; // 单边估计只供本地预瞄和调试，不代表双边路况已确认。
    bool crossFilled = false; // 本帧是否对十字做了边线延长补线。
    bool previewFound = false;
    int seedY = -1;
    double blueSupport = 0; // only defined for HSV mode; not confidence/probability
    std::size_t leftPoints = 0, rightPoints = 0;
    bird::CrossState cross = bird::CrossState::None;
    bird::RingState ring = bird::RingState::None;
    std::string selectedSide = "NONE";
    control::PurePursuitResult pursuit;
    bool mpcActive = false;          // true=本帧输出曲率由 Step 2 10 步约束 LTV-MPC 直接给出
    bool mpcCorridorClamped = false; // true=本帧触发了环岛内侧安全走廊硬约束
    bird::RoadPoseError roadPose;    // 道路 Frenet 位姿误差（供 TYPE=1 v2 bit0/bit1 Stanley 前馈）
    float trackCurvatureInvM = 0.f;  // 近端预瞄点处道路几何曲率（右正，TYPE=1 v2 bit5；不含横偏纠偏）
    bool trackCurvatureValid = false;
    float farCurvature = 0.f;        // 远端 0.65~0.95m 预瞄曲率峰值（1/m），供高速入弯前提前减速
    float recommendedSpeedMps = 0.f; // 基于侧向附着与远端元素（斑马线/环岛/黄障/急弯）的建议车速（m/s）
    task::GapOutput gap;
    obstacle::Observation obstacles; // 当前帧三色障碍候选、主目标和可视化图。
    bool obstaclesStale = false; // true 表示本帧跳过了路障检测，候选沿用上一帧。
    obstacle_nav::YellowBypassPlan yellowBypass; // 黄色路障三阶贝塞尔绕障规划（鸟瞰系）。
    virtual_edge::Snapshot virtualEdge; // 当前帧生效的赛道系虚拟边线状态快照。
    obstacle_task::Event obstacleEvent; // 路障策略输出给控制组的单个待处理事件。
    zebra::Observation zebra; // 斑马线起终点/计圈检测结果。
    vision_link::TrackObservation wireObservation; // 映射到 F407 TYPE=1 协议的本帧道路/元素观测。
    bird::RingState ringBefore = bird::RingState::None;
    float ppCurvatureRaw = 0.f;
    float finalCurvature = 0.f;
    bool routeMeasured = false;
    float memoryAgeMs = 0.f;
    float memoryTravelM = 0.f;
    float ringAccumYawDeg = 0.f;
    float rememberedEntryM = -1.f;
    int rememberedEntrySide = 0;
    float ringIslandBearingDeg = 0.f;
    float ringFarTurnDistM = -1.f;
    float ringBrakeDistM = 0.f;
    bool ringSpeedInfeasible = false;
    std::string ringYawSource = "NONE";
    std::string ringRejectReason;
    cv::Mat mask, blueMask, overlay, birdImage; // 循线前端和鸟瞰处理的调试图像。
};
// 新视频或丢帧后重置时序状态，避免上一次运行中的环岛/十字状态泄漏。
inline void resetVisionState() {
    crossMachine = bird::CrossStateMachine{};
    centerSelector = bird::CenterLineSelector{};
    ringMachine = bird::RingStateMachine{};
    ringMouth = {};
    ringInContinuity = {};
    ringExitMemory = {};
    ringCornerMemory = {};
    crossBridgeMemory = {};
    virtualCrossTrack.reset();
    cornerTrack.reset();
    pendingExitBend = 0;
    virtualRingInTrack.reset();
    virtualRingOutTrack.reset();
    virtualYellowTrack.reset();
    frenetYellowBypass.reset();
    ringRetryCooldown = 0;
    approachMemory = {};
    departedRingSide = 0;
    ringAntiReentryRemainM = 0.f;
    ringAntiReentryRemainSec = 0.f;
    ringIslandSide = 0;
    ringIslandStreak = 0;
    gapMachine.reset();
    obstacleStabilizer.reset();
    obstacleTaskMachine.reset();
    zebraStabilizer.reset();
    ltvMpc.reset();
    lastObstacleObservation = obstacle::Observation{};
    obstacleFrameCounter = 0;
    framesSinceMeasuredTrack = 1000;
    recentTurnSeconds = 0.f;
    recentTurnDirection = 0.f;
    lastRingTurnKappa = 0.f;
    ringMeasuredIslandRadiusPx = 0.f;
    offTrackRingLostFrames = 0;
    offTrackRingLostSec = 0.f;
    ringExitHandoffCenter.clear();
    ringExitHandoffRemainM = 0.f;
    ringExitHandoffTotalM = 0.20f;
    lastRingMotionImageUs = -1;
    hasLastRingMeasured = false;
    lastRingMeasuredAt = {};
    ringMemoryTravelM = 0.f;
}
// 单帧主处理链：图像检查与预处理 -> 选择前端并跟踪左右边线 -> 鸟瞰映射/
// 平滑/重采样 -> 识别十字和环岛并选中线 -> 预瞄及 Pure Pursuit -> 调试输出。
inline FrameResult img_handle(const cv::Mat& img, bool saveBirdImage = false,
                              const ProcessOptions& options = ProcessOptions{}){
    FrameResult result;
    const bool wantDash = remote.wants("maze") || remote.wants("dashboard") ||
                          remote.wants("hud") || remote.wants("sim");
    const bool renderMaze = options.renderDiagnostics || wantDash || remote.wants("pov");
    const bool renderBird = options.renderDiagnostics || saveBirdImage || wantDash || remote.wants("bird");
    const bool renderObstacles = options.renderDiagnostics || remote.wants("obstacles");

    leftLine.clear();
    rightLine.clear();

    if (img.empty()) {
        resetVisionState();
        return result;
    }

    if (img.cols != bird::kInputWidth ||
        img.rows != bird::kInputHeight) {
        CV_Error(cv::Error::StsBadSize,"Calibration tables require a 640x480 input image");
    }
    // 灰度与模糊只服务 Gray 前端；HSV 实车直接用真彩色原图做图传底图，
    // 既让黄/红/绿路障、蓝底白道与 Tag36h11 清晰醒目，又在开启 --tcp 时省下整帧 640x480 高斯模糊 (~5ms)！
    if (options.mode == TrackMode::Gray) {
        // 灰度化。
        cv::cvtColor(img, gray, cv::COLOR_BGR2GRAY);
        // 高斯滤波。
        cv::GaussianBlur(gray, blurred, cv::Size(5, 5), 1.4);
    } else {
        gray.release();
        blurred.release();
    }
    // 起点使用逐行 OTSU，巡线使用局部阈值。
    // 以下固定阈值调用仅保留作对照，不参与运行。
    //cv::threshold(gray, binary, 200, 255, cv::THRESH_BINARY);

    // 起点搜索只计算当前候选行的阈值，不执行全图二值化。


    // 寻找左右边线。
    int seedY = -1, leftX = -1, rightX = -1;
    bool pointedRoadEnd = false;
    std::vector<cv::Point> debugLeft, debugRight; // 仅供绘图：不进入状态机或串口观测。
    cv::Mat sharedHsv; // HSV 模式下一帧只转换一次，赛道与路障模块共用。
    // 阶段 1：按当前模式生成起点并追踪左右边界。HSV 模式使用显式二值掩膜；
    // Gray 模式保留考核算法，方便对同一帧做公平对照。
    if (options.mode == TrackMode::Hsv) {
        auto observation = track::segment(img, options.frontend);
        pointedRoadEnd = track::isPointedRoadEnd(observation);
        // 双边起点失败时自动找一侧可信的裁切边：环岛内侧暂时消失时，
        // 只要另一侧仍可见就继续巡线；两侧都无法确认时 observation 仍保持丢线。
        // 单边结果标为估计值，通信是否允许上报仍由单独的 bit4 开关控制。
        if (!observation.seedFound) {
            track::findClippedSeed(observation, options.frontend);
            result.singleEdge = observation.seedFound;
        }
        sharedHsv = observation.hsv;
        result.mask = observation.roadMask;
        result.blueMask = observation.blueMask;
        result.blueSupport = observation.blueSupport;
        if (observation.seedFound && !pointedRoadEnd) {
            seedY = observation.seedY; leftX = observation.leftX; rightX = observation.rightX;
            if (leftX >= 0) leftLine = mazeWalk(result.mask, leftX + 1, seedY, +1, true);
            if (rightX >= 0) rightLine = mazeWalk(result.mask, rightX - 1, seedY, -1, true);
            // 环岛出环对称重捕外墙：出环时近端出口底角（如右下/左下 15~30px 蓝角残桩）常把 findSeed
            // 钉在 y≈474，导致外侧 mazeWalk 走出边界提前终止、漏掉上方整条 500px 笔直出环外墙！
            // 当处于 Running(>=230°)/Out/End 且外侧边线过短或近底出界时，沿外侧边缘向上越过白路缺口重捕真正外墙。
            const bool ringExitReacqWindow =
                ringMachine.state == bird::RingState::LeftOut ||
                ringMachine.state == bird::RingState::RightOut ||
                ringMachine.state == bird::RingState::LeftEnd ||
                ringMachine.state == bird::RingState::RightEnd ||
                ((ringMachine.state == bird::RingState::LeftRunning ||
                  ringMachine.state == bird::RingState::RightRunning) &&
                 ringMachine.accumYawDeg >= 230.f);
            if (ringExitReacqWindow && ringMachine.exitPassedEvidence && !result.mask.empty()) {
                const bool leftExit =
                    ringMachine.state == bird::RingState::LeftRunning ||
                    ringMachine.state == bird::RingState::LeftOut ||
                    ringMachine.state == bird::RingState::LeftEnd;
                auto& outerRaw = leftExit ? rightLine : leftLine;
                const int W = result.mask.cols, H = result.mask.rows;
                const bool outerStubAtBorder = outerRaw.size() < 45 &&
                    (outerRaw.empty() ||
                     (outerRaw.back().y > 280 &&
                      (leftExit ? outerRaw.back().x >= W - 20 : outerRaw.back().x <= 19)));
                if (outerStubAtBorder) {
                    const int scanX = leftExit ? (W - 8) : 7;
                    const int startY = outerRaw.empty()
                        ? (H - 12)
                        : std::clamp(outerRaw.back().y - 6, 40, H - 12);
                    int whiteRun = 0;
                    int hitY = -1;
                    for (int y = startY; y >= 18; --y) {
                        if (result.mask.at<uchar>(y, scanX) != 0) {
                            ++whiteRun;
                        } else if (whiteRun >= 12) {
                            int darkAbove = 0;
                            for (int k = 0; k < 5 && y - k >= 0; ++k) {
                                darkAbove += (result.mask.at<uchar>(y - k, scanX) == 0);
                            }
                            if (darkAbove >= 3) {
                                hitY = y;
                                break;
                            }
                        }
                    }
                    if (hitY > 12 && hitY + 1 < H - 4 && result.mask.at<uchar>(hitY + 1, scanX) != 0) {
                        auto reacq = mazeWalk(result.mask, scanX, hitY + 1, leftExit ? -1 : +1, true);
                        if (reacq.size() >= 35 && reacq.size() > outerRaw.size() + 10) {
                            outerRaw = std::move(reacq);
                            if (!leftLine.empty() && !rightLine.empty()) {
                                result.singleEdge = false;
                            }
                        }
                    }
                }
            }
            // 只有一侧起点时也留存实际追出的边线供图传，避免控制中线门槛
            // 未通过时调试画面变空；这些副本不参与边线状态和曲率计算。
            if (renderBird || renderMaze) {
                if (leftLine.empty()) debugRight = rightLine;
                if (rightLine.empty()) debugLeft = leftLine;
            }
        }
    } else if (findMazeStartRow(blurred, seedY, leftX, rightX)) {
        leftLine  = mazeWalk(blurred, leftX + 1, seedY, +1);
        rightLine = mazeWalk(blurred, rightX - 1, seedY, -1);
    }
    result.seedFound = seedY >= 0;
    result.seedY = seedY;
    // 路障单独处理，不混入白色赛道掩膜：先按颜色和形状找候选，再跨帧关联；
    // 逆透视鸟瞰距离标定、赛道走廊过滤与贝塞尔绕障规划在阶段 3 赛道中线确定后执行。
    if (!options.enableObstacle) {
        result.obstacles = obstacle::Observation{};
    } else {
        const int obstacleEvery = std::max(1, options.obstacleEvery);
        // 平时按 obstacleEvery 隔帧省算力；一旦发现待确认路障候选，立即连检两帧快速确认，
        // 避免 30fps + --obstacle-every 2 时把 3 帧确认拖长到 200 ms（多靠近 17 cm）！
        const bool fastConfirm = !lastObstacleObservation.candidates.empty() &&
            (!lastObstacleObservation.hasPrimary || !lastObstacleObservation.primary.stable);
        if (fastConfirm || (obstacleFrameCounter++ % obstacleEvery == 0)) {
            lastObstacleObservation =
                obstacleStabilizer.update(obstacle::detect(img, {}, sharedHsv, renderObstacles));
            result.obstacles = lastObstacleObservation;
        } else {
            result.obstacles = lastObstacleObservation;
            result.obstacles.overlay.release();
            result.obstaclesStale = true;
        }
    }
    // 断路阶段机需要路线定位、编码器与 IMU 数据；图像模块本身不臆测断路入口。
    if (options.gapInputProvided) {
        auto gapInput = options.gapInput;
        gapInput.trackVisible = result.seedFound && !result.singleEdge;
        result.gap = gapMachine.update(gapInput);
    } else {
        result.gap = gapMachine.current();
    }

    // 仅在有调试窗口订阅、显式保存时生成原图边线叠加图，避免无订阅时复制和绘制整帧。
    cv::Mat vis;
    if (renderMaze) {
        if (options.mode == TrackMode::Gray && !blurred.empty()) {
            cv::cvtColor(blurred, vis, cv::COLOR_GRAY2BGR);
        } else {
            // HSV 模式保留真彩色现场画面（微压亮 8% 突出彩色补线、路障与数独 Tag 对比度）
            vis = img.clone();
        }
        if (seedY >= 0) {
            cv::line(vis, cv::Point(0, seedY), cv::Point(vis.cols - 1, seedY), cv::Scalar(0, 255, 255), 1);
            cv::circle(vis, cv::Point(leftX + 1, seedY), 5, cv::Scalar(0, 255, 0), 2);
            cv::circle(vis, cv::Point(rightX - 1, seedY), 5, cv::Scalar(0, 255, 255), 2);
        }
        imgviz::drawPoints(vis, leftLine, cv::Scalar(0, 0, 255), 2);
        imgviz::drawPoints(vis, rightLine, cv::Scalar(255, 0, 0), 2);
    }
    // 阶段 2：用标定表把原图边线映射到鸟瞰坐标，再平滑并按等距采样；
    // 后续几何检测在此坐标系中进行。物理尺度仍取决于现场标定。
    // 原图边线通过去畸变和逆透视组合表转换到鸟瞰坐标。
    std::vector<cv::Point2f> ipmL;
    std::vector<cv::Point2f> ipmR;

    bird::transformPoints(leftLine,  ipmL);
    bird::transformPoints(rightLine, ipmR);
    const auto filteredL = bird::suppressLateralSpikes(ipmL, config::kLateralMedianRadius,
                                                        config::kLateralMedianMaxDeviationPx);
    const auto filteredR = bird::suppressLateralSpikes(ipmR, config::kLateralMedianRadius,
                                                        config::kLateralMedianMaxDeviationPx);
    const auto smoothL = bird::smoothPoints(filteredL, config::kSmoothRadius);
    const auto smoothR = bird::smoothPoints(filteredR, config::kSmoothRadius);

    // 以鸟瞰像素为单位做等距重采样，并剔除底部畸变角处向后回钩的伪起段（Smoking Gun #1 修复）。
    const float sampleSpacing = config::kSampleSpacing;

    const auto sampleL = bird::trimBackwardStartHook(bird::resamplePoints(smoothL, sampleSpacing));

    const auto sampleR = bird::trimBackwardStartHook(bird::resamplePoints(smoothR, sampleSpacing));
    cv::Mat birdView;
    if (renderBird) {
        birdView = cv::Mat(bird::kHeight, bird::kWidth, CV_8UC3, cv::Scalar(0, 0, 0));
        bird::drawPoints(birdView, smoothL, cv::Scalar(100, 100, 100));
        bird::drawPoints(birdView, smoothR, cv::Scalar(100, 100, 100));
        bird::drawPoints(birdView, sampleL, cv::Scalar(0, 0, 255));
        bird::drawPoints(birdView, sampleR, cv::Scalar(255, 0, 0));
    }
    const float roadHalfWidth = config::kRoadHalfWidth;
    // 车辆参考点：状态机、补线和预瞄都用同一个点。
    const cv::Point2f& vehiclePoint = options.vehiclePoint;
    cv::Point2f leftCorner(0.f, 0.f);
    cv::Point2f rightCorner(0.f, 0.f);

    // 阶段 3：检测十字/环岛并推进对应状态机；特殊场景下据状态选择
    // 可用的单侧推算中线，普通赛道则沿常规中线继续。
    const bool crossSignal = bird::detectCross(
        sampleL, sampleR, leftCorner, rightCorner);

    const auto now = (options.imageTimestampUs >= 0)
        ? std::chrono::steady_clock::time_point(std::chrono::microseconds(options.imageTimestampUs))
        : std::chrono::steady_clock::now();
    // 同一图像时间戳重复送入时禁止重复推进环岛航向/位移/虚拟边线！
    const bool duplicateImageStamp = (options.imageTimestampUs >= 0 &&
                                      options.imageTimestampUs == lastRingMotionImageUs);
    if (options.imageTimestampUs >= 0) {
        lastRingMotionImageUs = options.imageTimestampUs;
    }
    result.ringBefore = ringMachine.state;
    // 物理帧间隔（秒）：实车由 main.cpp 传入真实帧间隔（60fps=0.0167s / 30fps=0.0333s）；
    // 未指定时（离线单测/静图）保持确定性 1/30 s 语义。
    const float stateDt = (options.frameDtSec > 0.004f && options.frameDtSec < 0.2f)
        ? options.frameDtSec : (1.f / 30.f);
    // BEGIN 只是入口确认。真正入环前，两侧成对角点可以接管为十字。
    if (crossSignal && (ringMachine.state == bird::RingState::LeftBegin ||
                       ringMachine.state == bird::RingState::RightBegin)) {
        ringMachine = {};
        ringInContinuity = {};
    }
    cv::Point2f ringCorner(0.f, 0.f);
    // 无帧率依赖防重入冷却：优先按实测行驶里程扣减（antiReentryDistM），无里程时按物理时间扣减。
    const float cooldownDs = (options.ringMotion.valid && !duplicateImageStamp)
        ? std::abs(options.ringMotion.dsM)
        : (options.ringSpeedKnown ? std::max(0.f, options.ringSpeedMps) * stateDt : 0.f);
    if (ringAntiReentryRemainM > 0.f) {
        if (cooldownDs > 1e-4f) {
            ringAntiReentryRemainM = std::max(0.f, ringAntiReentryRemainM - cooldownDs);
        }
        ringAntiReentryRemainSec = std::max(0.f, ringAntiReentryRemainSec - stateDt);
        if (ringAntiReentryRemainM <= 1e-4f || ringAntiReentryRemainSec <= 1e-4f) {
            ringAntiReentryRemainM = 0.f;
            ringAntiReentryRemainSec = 0.f;
        }
    }
    if (ringRetryCooldown > 0) --ringRetryCooldown;
    if (ringAntiReentryRemainM <= 0.f) departedRingSide = 0;
    const bool ringAntiReentryActive = (ringAntiReentryRemainM > 0.f) || (ringRetryCooldown > 0);
    // 外墙同向急拐（发卡弯一票否决）：真正的右环岛左侧外墙必须贯通直行，
    // 若外墙远端自身向候选环岛同侧急拐 >= 26°，说明前方是 180° 发卡弯（如图4）而非环岛！
    auto outerWallBendsInward = [](const std::vector<cv::Point2f>& outer, bool leftCand) -> bool {
        if (outer.size() < 14) return false;
        const cv::Point2f v0 = outer[5] - outer[0];
        const cv::Point2f v1 = outer.back() - outer[outer.size() - 6];
        const float l0 = static_cast<float>(cv::norm(v0)), l1 = static_cast<float>(cv::norm(v1));
        if (l0 < 10.f || l1 < 10.f) return false;
        const float cross = v0.x * v1.y - v0.y * v1.x; // 鸟瞰上行(-y)：右弯为正，左弯为负
        const float dot = v0.dot(v1);
        const float deg = std::atan2(cross, dot) * 180.f / static_cast<float>(CV_PI);
        return leftCand ? (deg < -26.f) : (deg > 26.f);
    };
    const bool yellowRingLockout = frenetYellowBypass.active() ||
        (options.enableObstacle && options.yellowBezierSteer && result.obstacles.hasPrimary &&
         result.obstacles.primary.stable && result.obstacles.primary.color == obstacle::Color::Yellow &&
         result.obstacles.primary.center.y >= 110.f);
    const bool exitCanTransfer = ringMachine.state == bird::RingState::LeftEnd ||
        ringMachine.state == bird::RingState::RightEnd ||
        ((ringMachine.state == bird::RingState::LeftOut || ringMachine.state == bird::RingState::RightOut) &&
         (ringMachine.accumYawDeg >= 275.f ||
          (!options.gyroRateValid && options.ringSpeedMps <= 0.12f && ringExitMemory.pursuit.valid)));
    const bool allowCorner = options.crossFill && !yellowRingLockout && !crossSignal &&
        result.gap.phase == task::GapPhase::Disabled &&
        (ringMachine.state == bird::RingState::None || exitCanTransfer);
    auto corner = allowCorner && !result.singleEdge
        ? ring_geo::detectApproachCorner(result.mask, result.blueMask, sampleL, sampleR, vehiclePoint, roadHalfWidth)
        : ring_geo::CornerGuide{};
    bool exitBend = false;
    int clippedCandidate = 0;
    if (exitCanTransfer && allowCorner && corner.side == 0) {
        const bool wasLeft = ringMachine.state == bird::RingState::LeftOut ||
                             ringMachine.state == bird::RingState::LeftEnd;
        const int nextSide = wasLeft ? +1 : -1;
        if (result.singleEdge) {
            auto candidate = ring_geo::clippedExitBend(result.mask, wasLeft ? sampleL : sampleR,
                                                       roadHalfWidth, nextSide);
            clippedCandidate = candidate.side;
            if (clippedCandidate == pendingExitBend) corner = std::move(candidate);
        } else {
            corner = ring_geo::pairedExitBend(result.mask, sampleL, sampleR, roadHalfWidth, nextSide);
        }
        exitBend = corner.side != 0;
    }
    pendingExitBend = clippedCandidate;
    if (!allowCorner) {
        cornerTrack.reset();
    } else if (corner.side != 0) {
        if (exitCanTransfer) {
            // 出环已接上下一段直角，不再让旧环岛引导继续沿内圆转。
            ringMachine = {};
            ringExitMemory = {};
            virtualRingOutTrack.reset();
            virtualRingInTrack.reset();
            ringInContinuity = {};
            ringCornerMemory = {};
            ringMeasuredIslandRadiusPx = 0.f;
            ringAntiReentryRemainM = ringMachine.cfg.antiReentryDistM;
            ringAntiReentryRemainSec = ringMachine.cfg.antiReentryFallbackSec;
        }
        ringMouth = {};
        crossMachine = {};
        virtualCrossTrack.reset();
        crossBridgeMemory = {};
        const auto left = bird::offsetToCenter(corner.center, roadHalfWidth, -1);
        const auto right = bird::offsetToCenter(corner.center, roadHalfWidth, +1);
        const float k = bird::estimateSignedPathCurvaturePx(corner.center, 0) / config::kMetersPerPixel;
        cornerTrack.observeMeasured(virtual_edge::Kind::Corner, corner.side, left, right,
                                    corner.center, {}, {}, k, now);
    } else if (cornerTrack.active()) {
        const bool reacquired = bird::straightApproach(sampleL, sampleR) &&
                                bird::isLongStraight(sampleL) && bird::isLongStraight(sampleR);
        if (reacquired || !result.seedFound || result.mask.empty() ||
            !cornerTrack.stepCoast(virtual_edge::Kind::Corner, cornerTrack.side(), vehiclePoint,
                options.ringSpeedMps, stateDt, 300.f, 0.38f, true, result.mask, {}, roadHalfWidth,
                nullptr, nullptr, now, options.ringSpeedKnown) ||
            cornerTrack.traveledM() > 0.38f ||
            !ring_geo::isPathCollisionFree(result.mask, cornerTrack.center(), {}, roadHalfWidth)) {
            cornerTrack.reset();
        }
    }
    const bool followingCorner = cornerTrack.active();
    const bool cornerCoast = followingCorner && corner.side == 0;
    const bool checkRingEntry = !followingCorner && !ringAntiReentryActive && !crossSignal && !yellowRingLockout &&
        ringMachine.state == bird::RingState::None &&
        crossMachine.state == bird::CrossState::None;
    cv::Point2f leftRingCorner(0.f, 0.f), rightRingCorner(0.f, 0.f);
    const bool leftMouthSeen = checkRingEntry && !outerWallBendsInward(sampleR, true) &&
        bird::detectLeftRingBegin(sampleL, sampleR, leftRingCorner);
    const bool rightMouthSeen = checkRingEntry && !outerWallBendsInward(sampleL, false) &&
        bird::detectRightRingBegin(sampleL, sampleR, rightRingCorner);
    if (leftMouthSeen && !rightMouthSeen) ringCorner = leftRingCorner;
    else if (rightMouthSeen && !leftMouthSeen) ringCorner = rightRingCorner;
    const auto previousRing = ringMachine.state;
    const bool ringAtMouth = previousRing == bird::RingState::LeftBegin ||
        previousRing == bird::RingState::RightBegin ||
        (previousRing == bird::RingState::LeftIn && sampleL.size() < 20) ||
        (previousRing == bird::RingState::RightIn && sampleR.size() < 20);
    const int mouthSide = leftMouthSeen != rightMouthSeen ? (leftMouthSeen ? -1 : 1) : 0;
    const int rememberedSide = ringMouth.active(now) ? ringMouth.side : 0;
    bool sawMouthCorner = false;
    cv::Point2f mouthCornerBird(0.f, 0.f);
    if (crossSignal || crossMachine.state != bird::CrossState::None ||
        result.gap.phase != task::GapPhase::Disabled ||
        (!checkRingEntry && !ringAtMouth)) {
        ringMouth = {};
    } else {
        // 只保留方向和搜索区域，每帧必须重新看到可用的引导；
        // 且外张方向必须与当前候选侧一致，防止普通弯道反复刷新过期时间。
        cv::Point2f lower = ringCorner;
        float angle = 0.f;
        const int activeSide = previousRing == bird::RingState::LeftBegin ||
            previousRing == bird::RingState::LeftIn ? -1 : 1;
        const bool refresh = mouthSide != 0 || (ringAtMouth &&
            bird::findRingEntryCorner(activeSide < 0 ? sampleL : sampleR, lower, angle, activeSide));
        if (refresh) {
            const int side = mouthSide != 0 ? mouthSide : activeSide;
            cv::Point point(-1, -1);
            float nearest = 35.f * 35.f;
            for (const auto& p : side < 0 ? leftLine : rightLine) {
                const cv::Point2f mapped(UndistInverseMapW[p.y][p.x], UndistInverseMapH[p.y][p.x]);
                const auto delta = mapped - lower;
                const float distance = delta.dot(delta);
                if (distance < nearest) { nearest = distance; point = p; }
            }
            if (point.x >= 0) {
                sawMouthCorner = true;
                mouthCornerBird = lower;
                if (ringMouth.side != side) ringMouth = {};
                ringMouth.side = side;
                ringMouth.lower = point;
                ringMouth.expiresAt = now + std::chrono::milliseconds(450);
            }
        } else if (checkRingEntry && ringMouth.active(now)) {
            // 尚未入环时若对侧外边线已经弯成普通急弯，或恢复双边直道，立刻清除旧候选记忆。
            const auto& candOuter = ringMouth.side < 0 ? sampleR : sampleL;
            if ((candOuter.size() >= 30 && !bird::isLongStraight(candOuter)) ||
                bird::straightApproach(sampleL, sampleR)) {
                ringMouth = {};
            }
        }
    }
    const bool isBegin = previousRing == bird::RingState::LeftBegin ||
                         previousRing == bird::RingState::RightBegin;
    // 全场景多曲线几何识别（像图4一样直接捕捉圆环内岛轮廓、切点、顶部外环弧线与远端外角点）。
    ring_geo::RingIslandInfo activeIsland;
    ring_geo::RingUpperOuterInfo activeUpperOuter;
    ring_geo::UnifiedRingGuide islandGuide;
    bool islandConfirmedBegin = false;
    int islandConfirmedSide = 0;
    if (options.mode == TrackMode::Hsv && !result.mask.empty() && !crossSignal &&
        crossMachine.state == bird::CrossState::None &&
        result.gap.phase == task::GapPhase::Disabled) {
        if (previousRing != bird::RingState::None) {
            const bool activeLeft = previousRing == bird::RingState::LeftBegin ||
                previousRing == bird::RingState::LeftIn ||
                previousRing == bird::RingState::LeftRunning ||
                previousRing == bird::RingState::LeftOut ||
                previousRing == bird::RingState::LeftEnd;
            const auto& aOuter = activeLeft ? sampleR : sampleL;
            const auto& aInner = activeLeft ? sampleL : sampleR;
            activeIsland = ring_geo::detectRingIsland(result.mask, aOuter, activeLeft, roadHalfWidth);
            if (activeIsland.valid) {
                if (activeIsland.radius >= 60.f && activeIsland.radius <= 240.f) {
                    ringMeasuredIslandRadiusPx = (ringMeasuredIslandRadiusPx > 0.f)
                        ? (0.7f * ringMeasuredIslandRadiusPx + 0.3f * activeIsland.radius)
                        : activeIsland.radius;
                }
                activeUpperOuter = ring_geo::detectRingUpperOuterArc(result.mask, aOuter, activeIsland, activeLeft);
                islandGuide = ring_geo::buildIslandAwareRingGuide(result.mask, aOuter, aInner,
                    activeIsland, activeUpperOuter, vehiclePoint, options.lookaheadPx, activeLeft, roadHalfWidth);
            }
            ringIslandStreak = 0;
            ringIslandSide = 0;
        } else if (checkRingEntry) {
            int candSide = 0;
            if (ringMouth.active(now)) candSide = ringMouth.side;
            else if (bird::isLongStraight(sampleL) && !bird::isLongStraight(sampleR)) candSide = +1;
            else if (bird::isLongStraight(sampleR) && !bird::isLongStraight(sampleL)) candSide = -1;
            if (candSide != 0) {
                const bool candLeft = candSide < 0;
                const auto& cOuter = candLeft ? sampleR : sampleL;
                const auto& cInner = candLeft ? sampleL : sampleR;
                const bool hairpinVeto = outerWallBendsInward(cOuter, candLeft);
                auto candIsland = hairpinVeto ? ring_geo::RingIslandInfo{}
                    : ring_geo::detectRingIsland(result.mask, cOuter, candLeft, roadHalfWidth);
                if (candIsland.valid && candIsland.hasWhiteAbove && candIsland.hasWhiteBelow) {
                    activeIsland = std::move(candIsland);
                    activeUpperOuter = ring_geo::detectRingUpperOuterArc(result.mask, cOuter, activeIsland, candLeft);
                    islandGuide = ring_geo::buildIslandAwareRingGuide(result.mask, cOuter, cInner,
                        activeIsland, activeUpperOuter, vehiclePoint, options.lookaheadPx, candLeft, roadHalfWidth);
                    ringIslandStreak = (candSide == ringIslandSide) ? ringIslandStreak + 1 : 1;
                    ringIslandSide = candSide;
                    // 同帧已有同侧下角、直墙和圆岛时无需再等一次圆拟合。
                    if ((ringIslandStreak >= 2 || mouthSide == candSide) && islandGuide.valid) {
                        islandConfirmedBegin = true;
                        islandConfirmedSide = candSide;
                        if (ringMouth.side != candSide) ringMouth = {};
                        ringMouth.side = candSide;
                        if (!sawMouthCorner) ringMouth.lower = activeIsland.tangentImg;
                        ringMouth.expiresAt = now + std::chrono::milliseconds(450);
                    }
                } else {
                    ringIslandStreak = 0;
                    ringIslandSide = 0;
                }
            } else {
                ringIslandStreak = 0;
                ringIslandSide = 0;
            }
        } else {
            ringIslandStreak = 0;
            ringIslandSide = 0;
        }
    } else {
        ringIslandStreak = 0;
        ringIslandSide = 0;
    }
    // 借鉴 icar-pd：每帧在 HSV 路面掩膜上提取逐行白块分裂岔路顶点（spurroad），
    // 为环岛入环拉线（_corner）与十字远端识别提供拓扑级角点锚点。
    const std::vector<ring_geo::SpurroadVertex> spurroads =
        (options.mode == TrackMode::Hsv && !result.mask.empty() &&
         result.gap.phase == task::GapPhase::Disabled)
            ? ring_geo::detectSpurroadVertices(result.mask, seedY)
            : std::vector<ring_geo::SpurroadVertex>{};

    // 环岛专用近预瞄：用户直道默认 135 px 过大容易在 R≈0.50m 环岛发生弦割内切（进不去/出不来）；
    // 环岛进/跑/出全阶段独立采用 ringLookaheadBase（支持 F407 屏幕分圈实时调节，与普通预瞄完全解耦）。
    const float ringLookaheadBase = (options.ringLookaheadPx > 0.f)
        ? options.ringLookaheadPx
        : options.lookaheadPx;
    // 铁律：圆岛下方仍有首缺口且圆岛近端下沿仍在预瞄前方较远处（如图3/图4）时，
    // 绝不允许提前从 BEGIN 切入 IN 拐撞圆岛！
    const bool islandAheadBlockingTurn = isBegin && activeIsland.valid &&
        ((activeIsland.hasWhiteBelow && vehiclePoint.y - activeIsland.bottomPt.y > ringLookaheadBase + 25.f) ||
         (options.ringMotion.valid && vehiclePoint.y - activeIsland.center.y >
            0.52f * activeIsland.radius + 0.5f * roadHalfWidth));
    cv::Point2f islandTurnTarget;
    control::PurePursuitResult islandTurnPursuit;
    if (isBegin && islandGuide.valid && islandGuide.readyToTurn && !islandAheadBlockingTurn &&
        (islandGuide.farTurnDistM < 0.f || islandGuide.farTurnDistM <= 0.45f)) {
        const int dir = previousRing == bird::RingState::LeftBegin ? -1 : +1;
        auto cand = calculateRingInPursuit(islandGuide.center, vehiclePoint, ringLookaheadBase,
                                           dir, false, islandTurnTarget, false);
        if (cand.valid && dir * cand.curvature >= 0.85f) {
            islandTurnPursuit = cand;
        }
    }
    // 内弧接续只确认入口，不能跳过 BEGIN。单帧圆弧也不能新建环岛；
    // 在 NONE 阶段用内弧确认入口时，对侧外边线仍须呈直道且前方直道畅通，防止 U 型弯/S 弯误触发。
    const int arcSide = isBegin ? (previousRing == bird::RingState::LeftBegin ? -1 : 1)
                                : (ringMouth.active(now) ? ringMouth.side : 0);
    cv::Point2f mouthArcTarget;
    control::PurePursuitResult mouthArc;
    std::vector<cv::Point2f> mouthArcCenter;
    if (!crossSignal && !sawMouthCorner && result.seedFound &&
        result.gap.phase == task::GapPhase::Disabled &&
        (isBegin || (options.mode == TrackMode::Hsv && checkRingEntry && rememberedSide != 0 &&
                     rememberedSide == ringMouth.side && ringMouth.active(now)))) {
        const bool left = arcSide < 0;
        const auto& inner = left ? sampleL : sampleR;
        const auto& outer = left ? sampleR : sampleL;
        const bool outerStillStraight = isBegin ||
            ((bird::isLongStraight(outer) || bird::isShortStraight(outer)) &&
             hasStraightOuterCorridor(result.mask, outer, left, roadHalfWidth));
        if (outerStillStraight) {
            mouthArcCenter = bird::offsetToCenter(inner, roadHalfWidth, left ? +1 : -1);
            mouthArc = calculateVisibleRingArc(mouthArcCenter, vehiclePoint, roadHalfWidth * (5.f / 6.f),
                                              arcSide, mouthArcTarget);
        }
    }
    // 为伺服响应和图像采集留出可调入环提前量（entry_lead_ms），上限 14 cm，避免高速过早切蓝区撞岛。
    const float entryLeadSec = std::clamp(options.ringEntryLeadMs, 0.f, 160.f) * 0.001f;
    const float speedLead = std::clamp(std::max(0.f, options.ringSpeedMps) * entryLeadSec, 0.f, 0.14f) /
                            config::kMetersPerPixel;
    const auto openingWithinReach = [&](const cv::Point2f& opening, float extra = 0.f) {
        const auto delta = opening - vehiclePoint;
        const float reach = roadHalfWidth + speedLead + extra;
        return -delta.y >= 14.f && -delta.y <= reach && cv::norm(delta) <= 1.25f * reach;
    };
    // 适配 120° 广角标定（画面底边已在 by≈510 贴近车头），给内弧触发额外留出 24 px 提前余量；
    // 铁律（与 guideBlockedByNearMouth 严格对称）：
    // 当圆岛清晰且下方仍有白色近口（activeIsland.hasWhiteBelow）时，seedY 跳升到岛底后追踪到的
    // mouthArc 是圆岛下腹而非远端入环口；绝不能在近口尚开时由 mouthArc 提前切入 IN！
    // 圆岛被画面裁切时，近端开口已过也可能看到下方白路。仅在切点够近且路径有净距时放行。
    const bool closeTangent = isBegin && activeIsland.valid &&
        vehiclePoint.y - activeIsland.center.y <= activeIsland.radius + 0.15f * roadHalfWidth &&
        vehiclePoint.y - activeIsland.bottomPt.y <= ringLookaheadBase + 15.f;
    bool mouthArcClearsIsland = !(activeIsland.valid && activeIsland.hasWhiteBelow) || closeTangent;
    if (mouthArc.valid && mouthArcClearsIsland && activeIsland.valid) {
        const float minClr = activeIsland.radius + 0.28f * roadHalfWidth;
        for (float t : {0.35f, 0.55f, 0.75f, 1.0f}) {
            const cv::Point2f pt = vehiclePoint * (1.f - t) + mouthArcTarget * t;
            if (cv::norm(pt - activeIsland.center) < minClr) {
                mouthArcClearsIsland = false;
                break;
            }
        }
    }
    const bool mouthArcNear = mouthArc.valid && mouthArcClearsIsland && openingWithinReach(mouthArcTarget, 24.f);
    std::vector<cv::Point2f> ringGuide;
    RingEdgeGuide mouthSeal;
    if (!mouthArcNear && (checkRingEntry || ringAtMouth) && !crossSignal &&
        result.seedFound && ringMouth.active(now) &&
        !result.mask.empty() && result.gap.phase == task::GapPhase::Disabled) {
        const bool left = ringMouth.side < 0;
        const auto& outer = left ? sampleR : sampleL;
        const bool corridorClear = ringAtMouth ||
            hasStraightOuterCorridor(result.mask, outer, left, roadHalfWidth);
        const auto rim = corridorClear ? findRingUpperRim(result.mask, ringMouth.lower, left)
                                       : std::vector<cv::Point>{};
        if (!rim.empty()) {
            const auto outerCenter = bird::offsetToCenter(outer, roadHalfWidth, left ? -1 : +1);
            ringGuide = guideToRingUpperRim(rim, outerCenter, vehiclePoint, left);
            if (sawMouthCorner) {
                mouthSeal = sealRingMouth(ringMouth.lower, rim, outer, left, roadHalfWidth);
                if (!mouthSeal.edge.empty()) {
                    ringMouth.lastSeal = mouthSeal.edge;
                    ringMouth.sealAt = now;
                }
            }
        }
    }
    cv::Point2f guideTarget;
    control::PurePursuitResult guidePursuit;
    // 当实测圆岛清晰且下方仍有白色近口（hasWhiteBelow）时，findRingUpperRim 找到的是近口上方的圆岛下沿而非远口；
    // 禁止 guideNear 把车直接拉向近口/岛腰（必须由远端开口桥接或越过岛腰后的实测内弧触发入环！）。
    const bool guideBlockedByNearMouth = activeIsland.valid && activeIsland.hasWhiteBelow;
    if (isBegin && !guideBlockedByNearMouth && !ringGuide.empty() && openingWithinReach(ringGuide.back()))
        guidePursuit = calculateRingInPursuit(ringGuide, vehiclePoint, ringLookaheadBase,
                                             ringMouth.side, false, guideTarget, false);
    const bool guideNear = guidePursuit.valid;
    if (sawMouthCorner && mouthSeal.edge.empty() && islandGuide.valid && activeIsland.hasWhiteBelow) {
        // 圆岛最外切点可能超出逐列搜索范围，直接接实测下角和鸟瞰切点。
        if (mouthCornerBird.y > activeIsland.tangentPt.y + 30.f &&
            std::abs(mouthCornerBird.x - activeIsland.tangentPt.x) < roadHalfWidth) {
            mouthSeal.edge = bird::resamplePoints({mouthCornerBird, activeIsland.tangentPt}, sampleSpacing);
            mouthSeal.center = islandGuide.center;
        }
    }
    const bool beforeClosedBranch = sawMouthCorner &&
        vehiclePoint.y - mouthCornerBird.y > 0.45f * roadHalfWidth;
    RingEdgeGuide entryBridge;
    cv::Point2f entryBridgeTarget;
    control::PurePursuitResult entryBridgePursuit;
    // 远端外角可能先于内弧预瞄点出现；必须先通过近端第一缺口（!sawMouthCorner 且 !beforeClosedBranch），
    // 防止还在第一缺口前就把中间圆岛底缘误当成远端入环外角而提前右拐撞岛。
    // 注意：已进入 BEGIN 后侧别已由 previousRing 锁定，不再依赖 450 ms 的 ringMouth.active(now)，
    // 避免低速/长直道提前锁定 BEGIN 后到远端开口前 ringMouth 过期导致漏桥跳过环岛。
    if (isBegin && !crossSignal && !sawMouthCorner && !beforeClosedBranch &&
        result.gap.phase == task::GapPhase::Disabled) {
        const bool left = previousRing == bird::RingState::LeftBegin;
        const auto& bridgeOuter = left ? sampleR : sampleL;
        if (bird::isLongStraight(bridgeOuter) || bird::isShortStraight(bridgeOuter)) {
        entryBridge = buildRingOuterBridge(result.mask, left ? sampleL : sampleR,
                                          bridgeOuter, left, roadHalfWidth, true);
        entryBridgePursuit = calculateRingInPursuit(entryBridge.center, vehiclePoint,
            ringLookaheadBase + 0.20f * roadHalfWidth, left ? -1 : +1, false, entryBridgeTarget, false);
        const float entryExtra = std::max(0.35f * roadHalfWidth,
                                          ringLookaheadBase - roadHalfWidth + 0.35f * roadHalfWidth);
        if (entryBridgePursuit.valid && !openingWithinReach(entryBridgeTarget, entryExtra))
            entryBridgePursuit = {};
        if (!entryBridgePursuit.valid && !islandAheadBlockingTurn &&
            options.mode == TrackMode::Hsv && !result.mask.empty()) {
            const auto sb = ring_geo::buildIcarSpurroadEntryBridge(
                result.mask, bridgeOuter, left ? sampleL : sampleR,
                spurroads, activeUpperOuter, activeIsland, vehiclePoint, left, roadHalfWidth,
                nullptr, false, options.ringBezierHandleRatio);
            if (sb.valid) {
                cv::Point2f sbTarget;
                const auto sbPp = calculateRingInPursuit(sb.center, vehiclePoint,
                    ringLookaheadBase + 0.20f * roadHalfWidth, left ? -1 : +1, false, sbTarget, false);
                if (sbPp.valid && openingWithinReach(sbTarget, entryExtra)) {
                    entryBridge = {sb.edge, sb.center};
                    entryBridgeTarget = sbTarget;
                    entryBridgePursuit = sbPp;
                }
            }
        }
        }
    }
    // 仅使用板端同步里程与实测航向差。命令曲率不能作为入口位置的反馈。
    const bool approachOdom = options.ringMotion.valid && options.ringMotion.hasYawDelta &&
        options.ringMotion.source != ring_motion::MotionSource::Stale && options.imageTimestampUs >= 0;
    const bool wasEntering = previousRing == bird::RingState::LeftIn ||
                             previousRing == bird::RingState::RightIn;
    const int lockedSide = isBegin || wasEntering ?
        ((previousRing == bird::RingState::LeftBegin || previousRing == bird::RingState::LeftIn) ? -1 : 1) : 0;
    if (!approachOdom || (!checkRingEntry && !lockedSide) || crossSignal || followingCorner ||
        yellowRingLockout || crossMachine.state != bird::CrossState::None ||
        result.gap.phase != task::GapPhase::Disabled || options.mode != TrackMode::Hsv ||
        (approachMemory.side && ((lockedSide && lockedSide != approachMemory.side) ||
                                 (mouthSide && mouthSide != approachMemory.side)))) {
        approachMemory = {};
    } else if (!duplicateImageStamp) {
        approachMemory.advance(now, vehiclePoint, options.ringMotion.dsM,
                               options.ringMotion.dYawRightRad, approachOdom);
        if (!wasEntering && activeIsland.valid && activeUpperOuter.valid) {
            const int side = activeIsland.leftRing ? -1 : 1;
            const auto& outer = side < 0 ? sampleR : sampleL;
            if ((!lockedSide || lockedSide == side) && bird::isLongStraight(outer) &&
                !outerWallBendsInward(outer, side < 0) && activeIsland.hasWhiteAbove)
                approachMemory.observe(now, vehiclePoint, side, activeIsland, activeUpperOuter,
                                       mouthSide == side && islandGuide.valid);
        }
    }
    const bool hasEntryFix = approachMemory.confirmed && !duplicateImageStamp;
    if (hasEntryFix) {
        result.rememberedEntryM = approachMemory.remaining(vehiclePoint);
        result.rememberedEntrySide = approachMemory.side;
    }
    const bool leftRingBegin = checkRingEntry && (options.mode == TrackMode::Gray
        ? leftMouthSeen
        : (((mouthArc.valid || !ringGuide.empty()) && ringMouth.side < 0) ||
           (islandConfirmedBegin && islandConfirmedSide < 0) ||
           (hasEntryFix && approachMemory.side < 0 && approachMemory.seen == now)));
    const bool rightRingBegin = checkRingEntry && (options.mode == TrackMode::Gray
        ? rightMouthSeen
        : (((mouthArc.valid || !ringGuide.empty()) && ringMouth.side > 0) ||
           (islandConfirmedBegin && islandConfirmedSide > 0) ||
           (hasEntryFix && approachMemory.side > 0 && approachMemory.seen == now)));
    cv::Point2f ringLeftCorner(0.f, 0.f);
    cv::Point2f ringRightCorner(0.f, 0.f);
    float ringLeftAngle = 0.f;
    float ringRightAngle = 0.f;

    const bool ringLeftCornerFound =
        bird::findCorner(sampleL, ringLeftCorner, ringLeftAngle);

    const bool ringRightCornerFound =
        bird::findCorner(sampleR, ringRightCorner, ringRightAngle);
    bird::RingState ringState = ringMachine.state;

    const bool ringActive = ringState != bird::RingState::None;
    const bool gapFree = result.gap.phase == task::GapPhase::Disabled;
    // 环岛实测运动增量（第 3 节）：
    // 1) 优先采用 STATUS v5 RingMotionBuffer 在 [prevImageUs, imageUs] 间的实测 (dsM, dYawRightRad)；
    //    此时绝不再叠加 gyroRateRadSec 积分，且同一图像时间绝不重复推进；
    // 2) 若 STATUS v5 过期（Stale），立即停用运动外推，绝不截断长间隔续命；
    // 3) 兼容仅传 gyroRateValid 或 v4 速度的单元测试/旧硬件，但环岛推算绝不捏造 0.55 m/s 默认车速。
    const int ringTurnDir = (ringState == bird::RingState::LeftBegin ||
                             ringState == bird::RingState::LeftIn ||
                             ringState == bird::RingState::LeftRunning ||
                             ringState == bird::RingState::LeftOut ||
                             ringState == bird::RingState::LeftEnd) ? -1 : +1;
    float ringStepDsM = 0.f;
    float ringStepDYawRightRad = 0.f;
    float ringStepYawDeg = 0.f;
    bool ringStepMotionValid = false;
    bool ringYawTracked = false;
    std::string ringYawSource = "NONE";
    if (options.ringMotion.source == ring_motion::MotionSource::Stale) {
        ringYawTracked = true;
        ringStepMotionValid = false;
        ringYawSource = "STALE";
    } else if (options.ringMotion.valid && options.ringMotion.hasYawDelta) {
        ringYawTracked = true;
        ringYawSource = ring_motion::motionSourceName(options.ringMotion.source);
        if (!duplicateImageStamp) {
            ringStepDsM = options.ringMotion.dsM;
            ringStepDYawRightRad = options.ringMotion.dYawRightRad;
            ringStepMotionValid = true;
            if (ringActive) {
                ringStepYawDeg = std::clamp(
                    static_cast<float>(ringTurnDir) * ringStepDYawRightRad * (180.f / static_cast<float>(CV_PI)),
                    -25.f, 25.f);
            }
        }
    } else if (options.gyroRateValid && std::isfinite(options.gyroRateRadSec)) {
        ringYawTracked = true;
        ringYawSource = options.ringMotion.valid
            ? ring_motion::motionSourceName(options.ringMotion.source)
            : "GYRO_RATE";
        if (!duplicateImageStamp && stateDt > 0.f) {
            ringStepDYawRightRad = -options.gyroRateRadSec * stateDt;
            ringStepDsM = options.ringMotion.valid
                ? options.ringMotion.dsM
                : (options.ringSpeedKnown ? std::max(0.f, options.ringSpeedMps) * stateDt : 0.f);
            ringStepMotionValid = options.ringMotion.valid || options.ringSpeedKnown;
            if (ringActive) {
                ringStepYawDeg = std::clamp(
                    static_cast<float>(ringTurnDir) * ringStepDYawRightRad * (180.f / static_cast<float>(CV_PI)),
                    -25.f, 25.f);
            }
        }
    } else if (options.ringMotion.valid) {
        // v4 兼容模式：有实测位移，无实测航向
        ringYawSource = "V4_COMPAT";
        ringYawTracked = options.ringSpeedMps > 0.12f || std::abs(options.ringMotion.dsM) > 1e-4f;
        if (!duplicateImageStamp) {
            ringStepDsM = options.ringMotion.dsM;
            const float inDirKappa = std::clamp(static_cast<float>(ringTurnDir) * lastRingTurnKappa, 0.f, 3.6f);
            ringStepDYawRightRad = static_cast<float>(ringTurnDir) * inDirKappa * ringStepDsM;
            ringStepMotionValid = true;
            if (ringActive) {
                ringStepYawDeg = std::clamp(
                    static_cast<float>(ringTurnDir) * ringStepDYawRightRad * (180.f / static_cast<float>(CV_PI)),
                    -25.f, 25.f);
            }
        }
    } else if (options.ringSpeedKnown && options.ringSpeedMps > 0.12f) {
        ringYawTracked = true;
        ringYawSource = "SPEED_KAPPA";
        if (!duplicateImageStamp && stateDt > 0.f) {
            ringStepDsM = options.ringSpeedMps * stateDt;
            const float inDirKappa = std::clamp(static_cast<float>(ringTurnDir) * lastRingTurnKappa, 0.f, 3.6f);
            ringStepDYawRightRad = static_cast<float>(ringTurnDir) * inDirKappa * ringStepDsM;
            ringStepMotionValid = true;
            if (ringActive) {
                ringStepYawDeg = std::clamp(
                    static_cast<float>(ringTurnDir) * ringStepDYawRightRad * (180.f / static_cast<float>(CV_PI)),
                    -25.f, 25.f);
            }
        }
    }
    const float frameStepTravelM = ringStepMotionValid ? std::abs(ringStepDsM) : 0.f;
    auto markRingMeasured = [&]() {
        hasLastRingMeasured = true;
        lastRingMeasuredAt = now;
        ringMemoryTravelM = 0.f;
    };
    auto ringBudgetAllows = [&](float maxMs, float maxM) -> bool {
        if (!hasLastRingMeasured) return false;
        const double ageMs = std::chrono::duration<double, std::milli>(now - lastRingMeasuredAt).count();
        return ageMs >= 0.0 && ageMs <= static_cast<double>(maxMs) &&
               (ringMemoryTravelM + frameStepTravelM) <= maxM;
    };
    if (!ringActive) {
        hasLastRingMeasured = false;
        ringMemoryTravelM = 0.f;
    } else if (!hasLastRingMeasured) {
        if (ringInContinuity.hasLast()) {
            hasLastRingMeasured = true;
            lastRingMeasuredAt = ringInContinuity.lastMeasuredAt();
            ringMemoryTravelM = 0.f;
        } else if (ringExitMemory.pursuit.valid) {
            hasLastRingMeasured = true;
            lastRingMeasuredAt = ringExitMemory.measuredAt;
            ringMemoryTravelM = 0.f;
        }
    }
    ring_geo::RingIslandInfo effectiveIsland = activeIsland;
    if (!effectiveIsland.valid && ringMeasuredIslandRadiusPx >= 60.f && ringMeasuredIslandRadiusPx <= 240.f) {
        effectiveIsland.valid = true;
        effectiveIsland.radius = ringMeasuredIslandRadiusPx;
    }
    // 独立记录岛心可观测时的车辆绕岛方位角估计（与 accumYawDeg 车头航向分开记录，不混淆）。
    if (activeIsland.valid && ringActive) {
        const cv::Point2f rel = vehiclePoint - activeIsland.center;
        if (cv::norm(rel) >= 20.f) {
            ringMachine.islandBearingDeg = std::atan2(rel.y, rel.x) * 180.f / static_cast<float>(CV_PI);
        }
    }
    const bool yawReadyForOut = !ringYawTracked || ringMachine.accumYawDeg >= ringMachine.cfg.exitWindowMinDeg;
    const bool yawReadyForStraightEnd = !ringYawTracked || ringMachine.accumYawDeg >= ringMachine.cfg.outOuterStraightMinDeg;
    const bool exitCorridorVisible = !result.mask.empty() &&
        cv::countNonZero(result.mask(cv::Rect(0, result.mask.rows / 6, result.mask.cols, result.mask.rows / 2))) >
        (result.mask.cols * (result.mask.rows / 2)) / 10;
    RingExitBridge ringExit;
    if (ringState == bird::RingState::LeftRunning || ringState == bird::RingState::LeftOut) {
        const bool inOut = ringState == bird::RingState::LeftOut;
        cv::Point2f exitCorner = ringRightCorner;
        float exitAngle = 0.f;
        const bool outwardExitCorner = bird::findPeakCorner(sampleR, 45.f, 160.f, 4, exitCorner, exitAngle, +1);
        const bool hasExitCorner = outwardExitCorner || ringRightCornerFound;
        if (!outwardExitCorner) exitCorner = ringRightCorner;
        const bool exitCornerNear = hasExitCorner && !sampleR.empty() &&
            cv::norm(exitCorner - sampleR.front()) < 320.f;
        const bool exitOpensOut = exitCornerNear &&
            (outwardExitCorner || bird::edgeOpensOutward(sampleR, exitCorner, false));
        const bool outerAlreadyStraight = inOut && yawReadyForStraightEnd && bird::isShortStraight(sampleR);
        const float runningElapsedSec = (ringMachine.stateTimeSec > 0.f)
            ? ringMachine.stateTimeSec : (static_cast<float>(ringMachine.stateFrames) * stateDt);
        // 用真实时间 minRunningBeforeForcedExitSec (0.30 s) 替代帧数 stateFrames >= 10，15/18/30/60 FPS 一致！
        const bool allowForcedExit = (inOut && !outerAlreadyStraight && (!ringYawTracked || ringMachine.accumYawDeg < 295.f)) ||
            (!inOut && yawReadyForOut && exitOpensOut && runningElapsedSec >= ringMachine.cfg.minRunningBeforeForcedExitSec);
        if (exitCornerNear || allowForcedExit) {
            ringExit = buildForcedRingExitBridge(result.mask, result.blueMask, seedY,
                sampleL, sampleR, exitCorner, exitCornerNear, vehiclePoint, true,
                roadHalfWidth, result.seedFound, allowForcedExit, effectiveIsland,
                options.ringBezierHandleRatio, ringMachine.accumYawDeg, ringYawTracked);
        }
    } else if (ringState == bird::RingState::RightRunning || ringState == bird::RingState::RightOut) {
        const bool inOut = ringState == bird::RingState::RightOut;
        cv::Point2f exitCorner = ringLeftCorner;
        float exitAngle = 0.f;
        const bool outwardExitCorner = bird::findPeakCorner(sampleL, 45.f, 160.f, 4, exitCorner, exitAngle, -1);
        const bool hasExitCorner = outwardExitCorner || ringLeftCornerFound;
        if (!outwardExitCorner) exitCorner = ringLeftCorner;
        const bool exitCornerNear = hasExitCorner && !sampleL.empty() &&
            cv::norm(exitCorner - sampleL.front()) < 320.f;
        const bool exitOpensOut = exitCornerNear &&
            (outwardExitCorner || bird::edgeOpensOutward(sampleL, exitCorner, true));
        const bool outerAlreadyStraight = inOut && yawReadyForStraightEnd && bird::isShortStraight(sampleL);
        const float runningElapsedSec = (ringMachine.stateTimeSec > 0.f)
            ? ringMachine.stateTimeSec : (static_cast<float>(ringMachine.stateFrames) * stateDt);
        const bool allowForcedExit = (inOut && !outerAlreadyStraight && (!ringYawTracked || ringMachine.accumYawDeg < 295.f)) ||
            (!inOut && yawReadyForOut && exitOpensOut && runningElapsedSec >= ringMachine.cfg.minRunningBeforeForcedExitSec);
        if (exitCornerNear || allowForcedExit) {
            ringExit = buildForcedRingExitBridge(result.mask, result.blueMask, seedY,
                sampleR, sampleL, exitCorner, exitCornerNear, vehiclePoint, false,
                roadHalfWidth, result.seedFound, allowForcedExit, effectiveIsland,
                options.ringBezierHandleRatio, ringMachine.accumYawDeg, ringYawTracked);
        }
    }
    const float exitLookahead = ringLookaheadBase;
    cv::Point2f exitPreview;
    control::PurePursuitResult exitPursuit;
    if (gapFree && !ringExit.center.empty()) {
        const bool inOut = (ringState == bird::RingState::LeftOut || ringState == bird::RingState::RightOut);
        const int exitDir = (ringState == bird::RingState::LeftRunning ||
                             ringState == bird::RingState::LeftOut) ? -1 : +1;
        exitPursuit = calculateCurvedPathPursuit(ringExit.center, vehiclePoint,
                                                 exitLookahead, exitDir, exitPreview, 40.f);
        if (exitPursuit.valid && exitDir * exitPursuit.curvature < 0.08f &&
            exitDir * exitPursuit.curvature >= -0.65f) {
            exitPursuit = calculateCurvedPathPursuit(ringExit.center, vehiclePoint,
                exitLookahead + 0.7f * roadHalfWidth, exitDir, exitPreview, 0.f);
        }
        std::string exitReject;
        if (!validateRingExitCandidate(ringExit.center, vehiclePoint, exitPreview, exitPursuit,
                                       exitDir, inOut || ringExit.fromMeasuredCorridor,
                                       options.ringAllowAlignedZeroExit, exitReject)) {
            result.ringRejectReason = exitReject;
            exitPursuit = {};
        }
    }
    // IN 的阶段计数只接受本帧测得的转向；掉线保持的曲率不能推动状态机。
    // 角点短暂出画后，将实测外墙与移动后的远口重新连接。禁止仅凭里程打方向。
    ring_geo::SpurroadEntryBridge recalledEntry;
    control::PurePursuitResult recalledPursuit;
    cv::Point2f recalledPreview;
    const auto& recallOuter = lockedSide < 0 ? sampleR : sampleL;
    const auto& recallInner = lockedSide < 0 ? sampleL : sampleR;
    if (lockedSide && hasEntryFix && approachMemory.side == lockedSide && approachMemory.seen < now &&
        approachMemory.reachable(vehiclePoint, speedLead * config::kMetersPerPixel) &&
        ringStepMotionValid && result.seedFound && !result.mask.empty() &&
        !sawMouthCorner && !islandAheadBlockingTurn && !beforeClosedBranch &&
        !bird::straightApproach(sampleL, sampleR) && bird::isShortStraight(recallOuter) &&
        !(recallInner.size() >= 22 && vehiclePoint.y - recallInner.front().y < 85.f &&
          bird::isShortStraight(recallInner)) &&
        (!activeIsland.valid || cv::norm(activeIsland.center - approachMemory.island.center) < 42.f)) {
        recalledEntry = ring_geo::buildIcarSpurroadEntryBridge(
            result.mask, recallOuter, recallInner, {}, approachMemory.rim, approachMemory.island,
            vehiclePoint, lockedSide < 0, roadHalfWidth, nullptr, false, options.ringBezierHandleRatio);
        if (recalledEntry.valid) {
            recalledPursuit = calculateCurvedPathPursuit(recalledEntry.center, vehiclePoint,
                ringLookaheadBase, lockedSide, recalledPreview, 40.f);
            if (!recalledPursuit.valid || lockedSide * recalledPursuit.curvature < 0.65f ||
                !ring_geo::isPathCollisionFree(result.mask, recalledEntry.center, activeIsland, roadHalfWidth))
                recalledPursuit = {};
        }
    }
    const bool memoryTurnRequest = isBegin && recalledPursuit.valid && !mouthArcNear &&
        !guideNear && !entryBridgePursuit.valid && !islandTurnPursuit.valid &&
        ringBudgetAllows(250.f, 0.35f);
    const bool deferRingStep = gapFree &&
        (ringState == bird::RingState::LeftIn || ringState == bird::RingState::RightIn);
    if (!deferRingStep) {
        if (ringActive || (!crossSignal && crossMachine.state == bird::CrossState::None)) {
            const bool upperVisible = mouthArc.valid || !ringGuide.empty() || entryBridgePursuit.valid ||
                                      islandGuide.valid || memoryTurnRequest;
            // 若环岛侧紧贴车头仍存在完整笔直的未开缺口内墙（>=22 点直边），说明尚未抵达环岛开口，禁止提前切入 IN 拐进蓝区！
            const auto& beginInner = (previousRing == bird::RingState::LeftBegin) ? sampleL : sampleR;
            const auto& beginOuter = (previousRing == bird::RingState::LeftBegin) ? sampleR : sampleL;
            const bool innerWallStillClosed = isBegin && beginInner.size() >= 22 &&
                (vehiclePoint.y - beginInner.front().y) < 85.f &&
                bird::isShortStraight(beginInner);
            // 修复 A 组暴露的 BUG：移除 |gyro| > 1.2 误一票否决（正常接近纠偏角速度不应阻断 BEGIN->IN）。
            // 出口接弯时外墙远端也会转弯。只在近段仍直、已测到岛和远口桥，
            // 且桥线未穿岛时，允许越过远端弯曲这一项否决。近口和内墙判据仍生效。
            const bool clearFarBridge = isBegin && activeIsland.valid && entryBridgePursuit.valid &&
                bird::isShortStraight(beginOuter) && !sawMouthCorner &&
                ring_geo::isPathCollisionFree(result.mask, entryBridge.center, activeIsland, roadHalfWidth);
            const bool outerHairpinBend = isBegin &&
                ((!clearFarBridge && outerWallBendsInward(beginOuter, previousRing == bird::RingState::LeftBegin)) ||
                 std::abs(lastRingTurnKappa) > 2.2f);
            const bool upperNear = !beforeClosedBranch && !islandAheadBlockingTurn &&
                !innerWallStillClosed && !outerHairpinBend &&
                (mouthArcNear || guideNear || entryBridgePursuit.valid || islandTurnPursuit.valid ||
                 memoryTurnRequest);
            if (isBegin && !upperNear) {
                result.ringRejectReason = beforeClosedBranch ? "near_mouth" :
                    islandAheadBlockingTurn ? "island_ahead" :
                    innerWallStillClosed ? "inner_closed" :
                    outerHairpinBend ? "outer_turn" :
                    !upperVisible ? "no_guide" : "guide_not_reachable";
            }
            // 仅在 OUT 且已绕满 outOuterStraightMinDeg (290°) 后，不再把层3局部桥算作 measuredExit，防止层3死锁 OUT->END 切换！
            const bool outInStraightWindow = (ringState == bird::RingState::LeftOut ||
                                              ringState == bird::RingState::RightOut) &&
                ringYawTracked && ringMachine.accumYawDeg >= ringMachine.cfg.outOuterStraightMinDeg;
            const bool measuredExitSignal = exitPursuit.valid &&
                (ringExit.fromMeasuredCorridor || !outInStraightWindow);
            ringState = ringMachine.update(ringActive ? false : leftRingBegin,
                ringActive ? false : rightRingBegin, ringLeftCornerFound,
                ringRightCornerFound, sampleL, sampleR, upperVisible, upperNear,
                false, measuredExitSignal,
                false, isBegin && (ringMouth.active(now) || hasEntryFix) && !innerWallStillClosed, false, stateDt,
                ringStepYawDeg, ringYawTracked, bird::RingEvidence::Missing, false, exitCorridorVisible);
        } else {
            ringMachine.entryFrames = ringMachine.entrySide = 0;
        }
    }
    if (ringActive && ringState == bird::RingState::None) {
        approachMemory = {};
        const bool finishedExit = previousRing == bird::RingState::LeftOut ||
            previousRing == bird::RingState::RightOut ||
            previousRing == bird::RingState::LeftEnd ||
            previousRing == bird::RingState::RightEnd;
        if (finishedExit && !ringExitMemory.bridge.center.empty()) {
            ringExitHandoffCenter = ringExitMemory.bridge.center;
            ringExitHandoffTotalM = std::clamp(options.ringExitHandoffM, 0.08f, 0.45f);
            ringExitHandoffRemainM = ringExitHandoffTotalM;
        }
        ringMouth = {};
        ringInContinuity = {};
        ringExitMemory = {};
        ringCornerMemory = {};
        ringMeasuredIslandRadiusPx = 0.f;
        ringAntiReentryRemainM = finishedExit ? ringMachine.cfg.antiReentryDistM : 0.25f;
        departedRingSide = !finishedExit ? 0 :
            (previousRing == bird::RingState::LeftOut || previousRing == bird::RingState::LeftEnd ? -1 : 1);
        ringAntiReentryRemainSec = finishedExit ? ringMachine.cfg.antiReentryFallbackSec : 0.30f;
    }
    // 车辆参考点：供状态机和预瞄计算使用。
    cv::Point2f previewPoint;

    // 借鉴 icar-pd：在非环岛且未成对检测到双拐点时，补充检测斜入十字（单侧外张直角 + 宽幅横向白带）。
    bool obliqueCrossSignal = false;
    cv::Point2f obliqueCorner(0.f, 0.f);
    bool obliqueIsLeft = false;
    if (!followingCorner && options.crossFill && options.mode == TrackMode::Hsv && !ringActive &&
        ringState == bird::RingState::None && !leftRingBegin && !rightRingBegin &&
        !ringMouth.active(now) && !crossSignal && !result.mask.empty() && gapFree) {
        obliqueCrossSignal = ring_geo::detectObliqueCross(
            result.mask, sampleL, sampleR, obliqueCorner, obliqueIsLeft, roadHalfWidth);
    }
    const bool anyCrossSignal = crossSignal || obliqueCrossSignal;
    const cv::Point2f crossInputLeft = crossSignal ? leftCorner
        : (obliqueCrossSignal && obliqueIsLeft ? obliqueCorner : cv::Point2f(0.f, -1000.f));
    const cv::Point2f crossInputRight = crossSignal ? rightCorner
        : (obliqueCrossSignal && !obliqueIsLeft ? obliqueCorner : cv::Point2f(0.f, -1000.f));

    // 更新十字状态；已激活的环岛与记住的黄障绕行期间均屏蔽新的十字检测，防止误触发 Cross 把绕障紫线打回中线！
    if (frenetYellowBypass.active() && crossMachine.state != bird::CrossState::None) {
        crossMachine = bird::CrossStateMachine{};
    }
    const bird::CrossState state = crossMachine.update(
        !ringActive && !frenetYellowBypass.active() && anyCrossSignal, crossInputLeft,
        crossInputRight, vehiclePoint, sampleL.size(), sampleR.size(), stateDt);

    // 十字全阶段补线（借鉴 icar-pd）：支持直入十字、斜入十字与 CROSS_IN（下拐点出画后继续跨路口桥接远端出口）。
    std::vector<cv::Point2f> fillL, fillR;
    bird::CrossFillSides filled;
    bool crossFarBridged = false;
    ring_geo::CrossBridgeResult crossIcar;
    const bool needInCrossBridge = state != bird::CrossState::None &&
        (sampleL.size() < 35 || sampleR.size() < 35 ||
         !bird::isLongStraight(sampleL) || !bird::isLongStraight(sampleR));
    if (options.crossFill && !ringActive && ringState == bird::RingState::None && gapFree &&
        (anyCrossSignal || needInCrossBridge)) {
        const bool hasCrossMem = crossBridgeMemory.valid &&
            now - crossBridgeMemory.updatedAt <= std::chrono::milliseconds(180);
        if (crossSignal) {
            crossFarBridged = bridgeMeasuredCross(result.mask, result.blueMask, seedY,
                sampleL, sampleR, leftCorner, rightCorner, fillL, fillR);
            if (crossFarBridged) filled = {true, true};
        }
        if (!crossFarBridged && options.mode == TrackMode::Hsv &&
            !result.mask.empty() && !result.blueMask.empty()) {
            auto followCrossEdge = [&](int x, int y, int side) {
                std::vector<cv::Point2f> mapped;
                bird::transformPoints(mazeWalk(result.mask, x, y, side, true), mapped);
                return bird::resamplePoints(bird::smoothPoints(mapped), config::kSampleSpacing);
            };
            const bool hasLL = crossSignal || (obliqueCrossSignal && obliqueIsLeft);
            const bool hasLR = crossSignal || (obliqueCrossSignal && !obliqueIsLeft);
            crossIcar = ring_geo::bridgeCrossroadIcar(
                result.mask, result.blueMask, seedY, sampleL, sampleR,
                hasLL, hasLL ? (crossSignal ? leftCorner : obliqueCorner) : cv::Point2f(0.f, 0.f),
                hasLR, hasLR ? (crossSignal ? rightCorner : obliqueCorner) : cv::Point2f(0.f, 0.f),
                vehiclePoint, roadHalfWidth, followCrossEdge,
                hasCrossMem ? &crossBridgeMemory.upperL : nullptr,
                hasCrossMem ? &crossBridgeMemory.upperR : nullptr);
            if (crossIcar.valid) {
                fillL = crossIcar.fillL;
                fillR = crossIcar.fillR;
                filled = {true, true};
                crossFarBridged = true;
            }
        }
        if (!crossFarBridged && state != bird::CrossState::None &&
                   !result.mask.empty() && cv::countNonZero(result.mask) > static_cast<int>(result.mask.total() / 10)) {
            // 赛道系虚拟边线 SE(2) 推进 + 2-DoF 距离加权直边重锚：
            // 取代原硬编码 shiftY=5*missedFrames，按真实车速 v*dt 推进虚拟十字轨，
            // 仅写入独立的 fillL/fillR，绝不污染实测 sampleL/sampleR。
            const std::vector<cv::Point2f>* realL = bird::isShortStraight(sampleL) ? &sampleL : nullptr;
            const std::vector<cv::Point2f>* realR = bird::isShortStraight(sampleR) ? &sampleR : nullptr;
            if (virtualCrossTrack.stepCoast(virtual_edge::Kind::Cross, 0,
                                            vehiclePoint, options.ringSpeedMps, options.frameDtSec,
                                            350.f, 0.45f, true, result.mask, {}, roadHalfWidth,
                                            realL, realR, now, options.ringSpeedKnown) &&
                !virtualCrossTrack.left().empty() && !virtualCrossTrack.right().empty()) {
                fillL = virtualCrossTrack.left();
                fillR = virtualCrossTrack.right();
                crossIcar.valid = true;
                crossIcar.upperL = virtualCrossTrack.anchorA();
                crossIcar.upperR = virtualCrossTrack.anchorB();
                filled = {true, true};
                crossFarBridged = true;
                result.virtualEdge = virtualCrossTrack.snapshot();
            }
        }
        if (!crossFarBridged && anyCrossSignal) {
            const float targetY = vehiclePoint.y - (options.lookaheadPx + 60.f);
            const bool hasLL = crossSignal || (obliqueCrossSignal && obliqueIsLeft);
            const bool hasLR = crossSignal || (obliqueCrossSignal && !obliqueIsLeft);
            filled = bird::fillCrossCorners(sampleL, sampleR,
                hasLL, crossSignal ? leftCorner : obliqueCorner,
                hasLR, crossSignal ? rightCorner : obliqueCorner,
                targetY, fillL, fillR);
        }
    } else if (ringActive || ringState != bird::RingState::None || !gapFree || !options.crossFill) {
        crossBridgeMemory = {};
        virtualCrossTrack.reset();
    } else if (virtualCrossTrack.active()) {
        crossBridgeMemory = {};
        const int frames = std::clamp(cvRound(0.10f / stateDt), 2, 6);
        virtualCrossTrack.releaseWithBlend(frames);
    }
    const bool crossFilled = filled.left || filled.right;
    // 普通控制中线用 6 点切向跨度，避免黑胶带/接缝在掩膜边上留下的 1~3 px
    // 小缺口被 ±96 px 内推放大成沿车道跳变；十字补线/环岛几何仍用各自的密集采样。
    const auto centerL = bird::offsetToCenter(filled.left ? fillL : sampleL, roadHalfWidth, +1,
                                              config::kCenterTangentSpan);
    const auto centerR = bird::offsetToCenter(filled.right ? fillR : sampleR, roadHalfWidth, -1,
                                              config::kCenterTangentSpan);

    std::vector<cv::Point2f> crossMidCenter;
    // 正常双边赛道：直接取左右边线的逐行几何中点作为控制中线。
    // 单侧 offsetToCenter 会把该侧边线的宽度/胶带偏差原样带进中线；大圆弧上
    // 这种固定外偏靠姿态环纠不回来，表现为车一直贴外侧跑。这里只在普通双边、
    // 无环岛/十字/断路/单边/黄障时启用，其余场景仍走原来的专用几何。
    std::vector<cv::Point2f> normalMidCenter;
    if (!crossFilled && !result.singleEdge && !ringActive &&
        ringState == bird::RingState::None && gapFree &&
        !crossSignal && !obliqueCrossSignal && !followingCorner &&
        !ringAntiReentryActive && !leftMouthSeen && !rightMouthSeen &&
        !ringMouth.active(now) && !frenetYellowBypass.active() &&
        sampleL.size() >= 4 && sampleR.size() >= 4) {
        const float yNear = std::min(sampleL.front().y, sampleR.front().y);
        const float yFar = std::max(sampleL.back().y, sampleR.back().y);
        const float widthNominal = 2.f * roadHalfWidth;
        for (float y = yNear; y >= yFar; y -= config::kSampleSpacing) {
            float xL = 0.f, xR = 0.f;
            if (!virtual_edge::sampleXAtY(sampleL, y, xL) ||
                !virtual_edge::sampleXAtY(sampleR, y, xR)) {
                continue;
            }
            const float width = xR - xL;
            if (width < 0.75f * widthNominal || width > 1.25f * widthNominal) continue;
            normalMidCenter.emplace_back(0.5f * (xL + xR), y);
        }
        if (normalMidCenter.size() >= 6) {
            normalMidCenter = bird::smoothPoints(normalMidCenter, config::kSmoothRadius);
            normalMidCenter = bird::resamplePoints(normalMidCenter, config::kSampleSpacing);
        } else {
            normalMidCenter.clear();
        }
    }
    // 用几何中点线判断普通弯道方向：右转为正。弯道内边线比外侧边线更可靠，
    // 小曲率大圆弧也按此选择，避免外侧边线/胶带偏差把车带向外侧。
    float normalMidCurveK = 0.f;
    if (normalMidCenter.size() >= 13) {
        normalMidCurveK = bird::estimateSignedPathCurvaturePx(
            normalMidCenter, 0, 6, 20) / config::kMetersPerPixel;
    } else if (centerL.size() >= 13) {
        normalMidCurveK = bird::estimateSignedPathCurvaturePx(
            centerL, 0, 6, 20) / config::kMetersPerPixel;
    } else if (centerR.size() >= 13) {
        normalMidCurveK = bird::estimateSignedPathCurvaturePx(
            centerR, 0, 6, 20) / config::kMetersPerPixel;
    }
    if (crossFarBridged && filled.left && filled.right && fillL.size() >= 4 && fillR.size() >= 4) {
        // 双侧远端十字桥接同时存在时，直接取 fillL(y) 与 fillR(y) 的逐行几何中点，
        // 彻底根除单侧法向 offsetToCenter 在远端圆角衔接处的尖峰偏摆！
        const float yMax = std::min(fillL.front().y, fillR.front().y);
        const float yMin = std::max(fillL.back().y, fillR.back().y);
        for (float y = yMax; y >= yMin; y -= config::kSampleSpacing) {
            float xL = 0.f, xR = 0.f;
            if (virtual_edge::sampleXAtY(fillL, y, xL) && virtual_edge::sampleXAtY(fillR, y, xR) &&
                xR > xL + 40.f && xR - xL < 3.0f * roadHalfWidth) {
                crossMidCenter.emplace_back(0.5f * (xL + xR), y);
            }
        }
        if (crossMidCenter.size() >= 4) {
            crossMidCenter = bird::smoothPoints(crossMidCenter, 2);
            // 保存实际跟随的双边中线。滑行帧不回写，避免自刷新延长有效期。
            if (!result.virtualEdge.active()) {
                const auto uL = crossIcar.valid ? crossIcar.upperL : fillL.back();
                const auto uR = crossIcar.valid ? crossIcar.upperR : fillR.back();
                crossBridgeMemory = {true, uL, uR, now};
                const float k = bird::estimateSignedPathCurvaturePx(crossMidCenter, 0, 6, 20) /
                                config::kMetersPerPixel;
                virtualCrossTrack.observeMeasured(virtual_edge::Kind::Cross, 0,
                    fillL, fillR, crossMidCenter, uL, uR, k, now, 1);
            }
        } else {
            crossMidCenter.clear();
        }
    }
    const auto singleFillCenter = bird::selectSingleCrossFill(filled.left, filled.right, centerL, centerR);
    bird::CenterLineSelection selected;
    const bool leftOut = ringState == bird::RingState::LeftOut;
    const bool rightOut = ringState == bird::RingState::RightOut;
    const bool leftEnd = ringState == bird::RingState::LeftEnd;
    const bool rightEnd = ringState == bird::RingState::RightEnd;
    const bool endingRing = leftEnd || rightEnd;
    const bool approachingRing = ringState == bird::RingState::LeftBegin || ringState == bird::RingState::RightBegin;
    const bool leftApproach = approachingRing ? ringState == bird::RingState::LeftBegin : ringMouth.side < 0;
    const auto& approachOuter = leftApproach ? sampleR : sampleL;
    // BEGIN 阶段只要外侧边线足够可见（不限于 40 点），就保持直道引导并强制补出阶段1直线封口（图1水平红线）。
    const bool approachOuterUsable = approachingRing && approachOuter.size() >= 8;
    const bool straightApproach = (approachingRing || (checkRingEntry && ringMouth.active(now))) &&
                                  (bird::isLongStraight(approachOuter) || approachOuterUsable);
    RingEdgeGuide forcedApproachSeal;
    if (approachingRing && mouthSeal.edge.empty() && approachOuterUsable) {
        forcedApproachSeal = buildForcedRingMouthSeal(approachOuter, leftApproach, roadHalfWidth,
                                                      sawMouthCorner, mouthCornerBird);
        if (!forcedApproachSeal.edge.empty()) {
            ringMouth.lastSeal = forcedApproachSeal.edge;
            ringMouth.sealAt = now;
        }
    }
    const bool exitBridged = (leftOut || rightOut) && exitPursuit.valid;
    const bool exitStraight = (leftOut || rightOut) && yawReadyForStraightEnd &&
                              bird::isShortStraight(leftOut ? sampleR : sampleL);
    const auto& exitArc = leftOut ? centerL : centerR;
    cv::Point2f arcTarget;
    const bool finishOnArc = (leftOut || rightOut) && gapFree && !exitBridged &&
        ringYawTracked && ringStepMotionValid && ringMachine.exitPassedEvidence && result.seedFound &&
        ringMachine.accumYawDeg >= ringMachine.cfg.finishArcStartDeg &&
        ringMachine.accumYawDeg < ringMachine.cfg.finishArcEndDeg &&
        !bird::straightApproach(sampleL, sampleR) &&
        exitArc.size() >= 12 && bird::findPreviewPoint(exitArc, vehiclePoint, arcTarget, options.lookaheadPx) &&
        (leftOut ? -1.f : 1.f) * (arcTarget.x - vehiclePoint.x) > 0.f;
    bool exitVirtualTracked = false;
    cv::Point2f exitVirtualPreview(0.f, 0.f);
    control::PurePursuitResult exitVirtualPursuit;
    if (exitBridged) {
        virtualRingOutTrack.observeMeasured(virtual_edge::Kind::RingOut, leftOut ? -1 : +1,
            ringExit.left, ringExit.right, ringExit.center, {}, {}, exitPursuit.curvature, now, 1);
        if (activeIsland.valid) {
            virtualRingOutTrack.setIslandEstimate(activeIsland.center, activeIsland.radius);
        }
        markRingMeasured();
        ringExitMemory = {ringState, std::move(ringExit), exitPursuit, now, 0};
    } else if ((leftOut || rightOut) && gapFree && !bird::straightApproach(sampleL, sampleR)) {
        // 第 3 节：出环角点消失后，按精确米制刚体运动学 (dsM, dYawRightRad) 同步移动双边与岛心；
        // 有出口走廊白路支持时预算 400 ms / 0.45 m，完全无视觉证据时严格收紧至 160 ms / 0.20 m！
        const bool hasExitCorridor = !result.mask.empty() &&
            cv::countNonZero(result.mask) > static_cast<int>(result.mask.total() / 12);
        const float outMaxMs = hasExitCorridor ? 400.f : 160.f;
        const float outMaxM = hasExitCorridor ? 0.45f : 0.20f;
        const int outSide = leftOut ? -1 : +1;
        const std::vector<cv::Point2f>* realOutL = (!leftOut && bird::isShortStraight(sampleL)) ? &sampleL : nullptr;
        const std::vector<cv::Point2f>* realOutR = (leftOut && bird::isShortStraight(sampleR)) ? &sampleR : nullptr;
        if (ringBudgetAllows(outMaxMs, outMaxM) &&
            virtualRingOutTrack.stepMeasuredRing(virtual_edge::Kind::RingOut, outSide,
                                                 vehiclePoint, ringStepDsM, ringStepDYawRightRad,
                                                 ringStepMotionValid, outMaxMs, outMaxM,
                                                 hasExitCorridor ? result.mask : cv::Mat(),
                                                 hasExitCorridor ? result.blueMask : cv::Mat(),
                                                 activeIsland, roadHalfWidth,
                                                 realOutL, realOutR, now)) {
            if (findEuclideanPreviewPoint(virtualRingOutTrack.center(), vehiclePoint,
                                          exitVirtualPreview, ringLookaheadBase)) {
                const auto cand = control::calculatePurePursuit(vehiclePoint, exitVirtualPreview,
                    config::kMetersPerPixel, config::kWheelBaseMeters);
                std::string virtRej;
                if (validateRingExitCandidate(virtualRingOutTrack.center(), vehiclePoint, exitVirtualPreview,
                                              cand, outSide, true, options.ringAllowAlignedZeroExit, virtRej)) {
                    exitVirtualPursuit = cand;
                    exitVirtualTracked = true;
                    result.virtualEdge = virtualRingOutTrack.snapshot();
                } else {
                    result.ringRejectReason = "virt_" + virtRej;
                }
            }
        }
        ++ringExitMemory.missedFrames;
        if (!ringExitMemory.canHold(ringState, now) || !ringBudgetAllows(outMaxMs, outMaxM)) ringExitMemory = {};
    } else {
        ++ringExitMemory.missedFrames;
        if (!gapFree || !ringExitMemory.canHold(ringState, now)) ringExitMemory = {};
        if (!(leftOut || rightOut) && virtualRingOutTrack.active()) virtualRingOutTrack.releaseWithBlend(5);
    }
    if (finishOnArc) {
        exitVirtualTracked = false;
        result.virtualEdge = {};
        markRingMeasured();
    }
    const bool exitHeld = (leftOut || rightOut) && !finishOnArc && !exitBridged && !exitVirtualTracked &&
                          ringExitMemory.pursuit.valid && !bird::straightApproach(sampleL, sampleR);
    // 最后只接受可见的同向内弧。出口转正后不再用内弧兜底，更不能只按白色面积给固定曲率。
    control::PurePursuitResult exitFallbackPursuit;
    cv::Point2f exitFallbackPreview(0.f, 0.f);
    bool exitFallbackActive = false;
    if ((leftOut || rightOut) && gapFree && !finishOnArc && !exitBridged && !exitVirtualTracked &&
        !exitHeld && !exitStraight && (!ringYawTracked || ringMachine.accumYawDeg < ringMachine.cfg.finishArcEndDeg)) {
        const int exitDir = leftOut ? -1 : +1;
        const auto& exitInner = leftOut ? centerL : centerR;
        if (exitInner.size() >= 6) {
            cv::Point2f fbTarget;
            const auto fbCand = calculateRingInPursuit(exitInner, vehiclePoint, ringLookaheadBase,
                                                       exitDir, false, fbTarget, false);
            if (fbCand.valid && static_cast<float>(exitDir) * fbCand.curvature >= 0.35f) {
                exitFallbackPursuit = fbCand;
                exitFallbackPreview = fbTarget;
                exitFallbackActive = true;
            }
        }
    }
    // 阶段 4（图2 左侧绿色横线）：出环回主直道后强制封住环岛另一侧缺口，防止二次入环。
    RingEdgeGuide forcedExitSeal;
    if ((endingRing || (exitStraight && !exitBridged && !exitHeld))) {
        const bool isLeftSeal = endingRing ? leftEnd : leftOut;
        const auto& exitOuter = isLeftSeal ? sampleR : sampleL;
        if (exitOuter.size() >= 8) {
            forcedExitSeal = buildForcedRingMouthSeal(exitOuter, isLeftSeal, roadHalfWidth, false, {});
        }
    }
    const bool leftRunning = ringState == bird::RingState::LeftRunning;
    const bool runningRing = leftRunning || ringState == bird::RingState::RightRunning;
    // 单边可见长度不足时，先沿末端圆弧延长出"模拟边线"，再内推中线；
    // 这样快弯里只剩一小段边线时，预瞄点和曲率仍能算出来。
    std::vector<cv::Point2f> extEdgeBuffer, extCenterBuffer;
    if (followingCorner) {
        selected = {&cornerTrack.center(), exitBend ? "RING_EXIT_BEND" :
                                          (cornerCoast ? "CORNER_TRACK" : "CORNER_BRIDGE")};
        result.virtualEdge = cornerTrack.snapshot();
    } else if (leftOut || rightOut) {
        if (exitBridged) {
            selected = {&ringExitMemory.bridge.center, leftOut ? "LEFT_RING_EXIT_BRIDGE" : "RIGHT_RING_EXIT_BRIDGE"};
        } else if (finishOnArc) {
            selected = {&exitArc, leftOut ? "LEFT_RING_EXIT_ARC" : "RIGHT_RING_EXIT_ARC"};
        } else if (exitVirtualTracked) {
            selected = {&virtualRingOutTrack.center(), leftOut ? "LEFT_RING_EXIT_VEDGE" : "RIGHT_RING_EXIT_VEDGE"};
        } else if (exitHeld) {
            selected = {nullptr, leftOut ? "LEFT_RING_EXIT_HOLD" : "RIGHT_RING_EXIT_HOLD"};
        } else if (exitStraight) {
            selected = {!forcedExitSeal.center.empty() ? &forcedExitSeal.center : (leftOut ? &centerR : &centerL),
                        leftOut ? "LEFT_RING_EXIT_STRAIGHT" : "RIGHT_RING_EXIT_STRAIGHT"};
        } else if (exitFallbackActive) {
            selected = {leftOut ? &centerL : &centerR,
                        leftOut ? "LEFT_RING_EXIT_GUIDE" : "RIGHT_RING_EXIT_GUIDE"};
        } else {
            // 出环车身未回正时，若外侧出环直墙仍可见（哪怕被近端裁切偏短），用外侧弧延长线拉正回主路，避免直接掉进 EXIT_LOST 停死。
            const auto& outEdge0 = leftOut ? sampleR : sampleL;
            if (outEdge0.size() >= 6) {
                const std::vector<cv::Point2f>* useEdge = &outEdge0;
                if (outEdge0.size() < 12 && options.singleEdgeArcExtend) {
                    const float targetY = outEdge0.front().y - (ringLookaheadBase + 10.f);
                    extEdgeBuffer = bird::extendEdgeAlongArc(outEdge0, targetY);
                    if (extEdgeBuffer.size() >= outEdge0.size()) useEdge = &extEdgeBuffer;
                }
                extCenterBuffer = bird::offsetToCenter(*useEdge, roadHalfWidth, leftOut ? -1 : +1);
                if (extCenterBuffer.size() >= 6) {
                    selected = {&extCenterBuffer, leftOut ? "LEFT_RING_EXIT_OUTER" : "RIGHT_RING_EXIT_OUTER"};
                }
            }
            if (!selected.line) {
                selected = {nullptr, leftOut ? "LEFT_RING_EXIT_LOST" : "RIGHT_RING_EXIT_LOST"};
            }
        }
    } else if (endingRing) {
        if (!forcedExitSeal.center.empty()) {
            selected = {&forcedExitSeal.center, leftEnd ? "LEFT_RING_EXIT_SEAL" : "RIGHT_RING_EXIT_SEAL"};
        } else {
            selected = bird::selectRingCenter(ringState, centerL, centerR);
            if (!selected.line) {
                const auto& outEdge0 = leftEnd ? sampleR : sampleL;
                if (outEdge0.size() >= 6) {
                    const std::vector<cv::Point2f>* useEdge = &outEdge0;
                    if (outEdge0.size() < 12 && options.singleEdgeArcExtend) {
                        const float targetY = outEdge0.front().y - (ringLookaheadBase + 10.f);
                        extEdgeBuffer = bird::extendEdgeAlongArc(outEdge0, targetY);
                        if (extEdgeBuffer.size() >= outEdge0.size()) useEdge = &extEdgeBuffer;
                    }
                    extCenterBuffer = bird::offsetToCenter(*useEdge, roadHalfWidth, leftEnd ? -1 : +1);
                    if (extCenterBuffer.size() >= 6) {
                        selected = {&extCenterBuffer, leftEnd ? "LEFT_RING_EXIT_OUTER" : "RIGHT_RING_EXIT_OUTER"};
                    }
                }
            }
        }
    } else if (approachingRing && !mouthSeal.center.empty()) {
        selected = {&mouthSeal.center, leftApproach ? "LEFT_RING_SEAL" : "RIGHT_RING_SEAL"};
    } else if (approachingRing && islandGuide.valid) {
        selected = {&islandGuide.center, leftApproach ? "LEFT_RING_WAIT" : "RIGHT_RING_WAIT"};
    } else if (approachingRing && !forcedApproachSeal.center.empty()) {
        selected = {&forcedApproachSeal.center, leftApproach ? "LEFT_RING_WAIT" : "RIGHT_RING_WAIT"};
    } else if (approachingRing || straightApproach) {
        selected = {straightApproach ? (leftApproach ? &centerR : &centerL) : nullptr,
                    leftApproach ? "LEFT_RING_WAIT" : "RIGHT_RING_WAIT"};
    } else if (runningRing) {
        const auto& inner = leftRunning ? centerL : centerR;
        if (inner.size() >= 12)
            selected = {&inner, leftRunning ? "LEFT_RING" : "RIGHT_RING"};
    } else if (crossFarBridged) {
        if (crossMidCenter.size() >= 4) {
            selected = {&crossMidCenter, "CROSS_FAR_BRIDGE"};
        } else {
            selected = centerSelector.update(state, centerL, centerR,
                vehiclePoint, fillL.size(), fillR.size());
        }
    } else if (result.singleEdge && !crossFilled) {
        // 单边路况（包括环岛内侧线暂时消失）仍用可见边线推中线，不能被
        // Cross/Ring/Gap/Obstacle 场景标志清空；只保留几何长度与点数下限。
        const bool visibleLeft = leftX >= 0;
        const auto& edge0 = visibleLeft ? sampleL : sampleR;
        const bool longEnough = edge0.size() >= 12 && edge0.front().y - edge0.back().y >= 40.f;
        const std::vector<cv::Point2f>* edgeUse = &edge0;
        if (!longEnough && options.singleEdgeArcExtend && edge0.size() >= 6) {
            // 按"边线自身近端"往前延长一个预瞄距离，再留 10 px 保证预瞄点有落点。
            // 不能用 vehiclePoint.y 作基准：车辆参考点可能落在画布之外，
            // 那样两者之间那段空档会吃掉有效弧长，使预瞄点退化到线末端。
            const float targetY = edge0.front().y - (options.lookaheadPx + 10.f);
            extEdgeBuffer = bird::extendEdgeAlongArc(edge0, targetY);
            edgeUse = &extEdgeBuffer;
        }
        extCenterBuffer = bird::offsetToCenter(*edgeUse, roadHalfWidth, visibleLeft ? +1 : -1,
                                               config::kCenterTangentSpan);
        if (edgeUse->size() >= 12 && edgeUse->front().y - edgeUse->back().y >= 40.f &&
            extCenterBuffer.size() >= 2)
            selected = {&extCenterBuffer, visibleLeft ? "SINGLE_LEFT_EST" : "SINGLE_RIGHT_EST"};
    } else if (singleFillCenter.line) {
        // 只有一侧补线成功时优先用它，不让普通选线的左侧优先盖掉右侧补线。
        selected = singleFillCenter;
    } else if (state != bird::CrossState::None) {
        selected = centerSelector.update(state, centerL, centerR,
            vehiclePoint, sampleL.size(), sampleR.size());
    } else if (ringState != bird::RingState::None) {
        selected = bird::selectRingCenter(ringState, centerL, centerR);
    } else if (departedRingSide && gapFree && !crossSignal &&
               (departedRingSide < 0 ? centerR : centerL).size() >= 6) {
        // 出口分叉处内边仍绕着岛走，防重入期间优先沿实测外墙回主路。
        selected = departedRingSide < 0
            ? bird::CenterLineSelection{&centerR, "LEFT_RING_REJOIN"}
            : bird::CenterLineSelection{&centerL, "RIGHT_RING_REJOIN"};
    } else if (std::abs(normalMidCurveK) >= config::kCurveInnerMinInvM) {
        // 普通弯道优先内边线：左弯用左边线推算的中线，右弯用右边线。
        // 内边线通常比外侧边线更贴近真实中线，也避免外侧胶带/阴影的固定外偏。
        const bool rightTurn = normalMidCurveK > 0.f;
        const auto& innerCenter = rightTurn ? centerR : centerL;
        if (innerCenter.size() >= 6) {
            selected = {&innerCenter, rightTurn ? "INNER_RIGHT" : "INNER_LEFT"};
        } else if (normalMidCenter.size() >= 6) {
            selected = {&normalMidCenter, "NORMAL_MID"};
        } else {
            selected = centerSelector.update(state, centerL, centerR,
                vehiclePoint, sampleL.size(), sampleR.size());
        }
    } else if (normalMidCenter.size() >= 6) {
        // 直道/极缓弯双边都可信：用真实几何中点，不再固定偏向左侧边线推出的中线。
        selected = {&normalMidCenter, "NORMAL_MID"};
    } else {
        selected = centerSelector.update(state, centerL, centerR,
            vehiclePoint, sampleL.size(), sampleR.size());
    }
    if (crossFarBridged && selected.line) selected.side = "CROSS_FAR_BRIDGE";
    std::vector<cv::Point2f> crossHandoff;
    if (virtualCrossTrack.phase() == virtual_edge::Phase::Released) {
        if (crossFilled || !selected.line || !result.seedFound || result.singleEdge ||
            ringState != bird::RingState::None || !gapFree || yellowRingLockout) {
            virtualCrossTrack.reset();
        } else if (virtualCrossTrack.consumeReleaseBlend(*selected.line, crossHandoff, vehiclePoint,
                       std::clamp(options.ringSpeedMps, 0.f, 3.5f) * stateDt) &&
                   ring_geo::isPathCollisionFree(result.mask, crossHandoff, {}, roadHalfWidth)) {
            selected = {&crossHandoff, "CROSS_HANDOFF"};
        } else {
            virtualCrossTrack.reset();
        }
    }
    const std::vector<cv::Point2f>* selectedCenter = selected.line;

    // 仅用于图传：控制路径没有选出中线时（未开单边回退，或单边线没过门槛），
    // 仍然把可信的单边、内推中线和预瞄点画出来，方便现场判断。
    // 这条调试线不参与曲率、状态机或串口观测。
    std::vector<cv::Point2f> debugSample, debugCenter;
    cv::Point2f debugPreview(0.f, 0.f);
    bool hasDebugPreview = false;
    const bool enteringRing = ringState == bird::RingState::LeftIn || ringState == bird::RingState::RightIn;
    RingEdgeGuide ringTurn;
    bool usingIslandSafeGuide = false;
    ring_geo::SpurroadEntryBridge spurroadBridge;
    if (gapFree && (enteringRing || runningRing) && options.mode == TrackMode::Hsv && !result.mask.empty()) {
        const bool isLeft = enteringRing ? (ringState == bird::RingState::LeftIn) : leftRunning;
        const int sideSign = isLeft ? -1 : +1;
        const auto& sInner = isLeft ? sampleL : sampleR;
        const bool hasCornerMem = ringCornerMemory.valid && ringCornerMemory.side == sideSign &&
            now - ringCornerMemory.updatedAt <= std::chrono::milliseconds(200);
        // 环内巡航（RUNNING）仅在刚入环 1.0 秒内用入环分叉桥接保稳；之后画面远端的尖角多为出环口，
        // 继续向它拉线会把车提前拽向出口（实车录屏 #110/#140 青色圆圈落在出环尖角）。
        const bool allowSpurroad = enteringRing || ringMachine.stateTimeSec <= 1.0f;
        spurroadBridge = allowSpurroad ? ring_geo::buildIcarSpurroadEntryBridge(
            result.mask, isLeft ? sampleR : sampleL, sInner,
            spurroads, activeUpperOuter, activeIsland, vehiclePoint, isLeft, roadHalfWidth,
            hasCornerMem ? &ringCornerMemory.corner : nullptr, false, options.ringBezierHandleRatio)
            : ring_geo::SpurroadEntryBridge{};
        if (spurroadBridge.valid) {
            ringCornerMemory = {true, sideSign, spurroadBridge.corner, now, 0};
        } else if (hasCornerMem) {
            ++ringCornerMemory.missedFrames;
            if (ringCornerMemory.missedFrames >= 3) ringCornerMemory = {};
        } else {
            ringCornerMemory = {};
        }
    } else {
        ringCornerMemory = {};
        if (virtualRingInTrack.active()) virtualRingInTrack.releaseWithBlend(5);
    }
    if (gapFree && enteringRing) {
        const bool left = ringState == bird::RingState::LeftIn;
        const int dir = left ? -1 : +1;
        bool useSpurroad = false;
        if (spurroadBridge.valid) {
            cv::Point2f spTarget;
            const auto spPp = calculateCurvedPathPursuit(spurroadBridge.center, vehiclePoint,
                                                         ringLookaheadBase, dir, spTarget, 40.f);
            if (spPp.valid && dir * spPp.curvature >= 0.65f) {
                ringTurn = {spurroadBridge.edge, spurroadBridge.center};
                useSpurroad = true;
            }
        }
        if (!useSpurroad && islandGuide.valid) {
            ringTurn = {islandGuide.outerEdge, islandGuide.center};
            usingIslandSafeGuide = true;
        } else if (!useSpurroad && entryBridgePursuit.valid) {
            ringTurn = std::move(entryBridge);
        } else if (!useSpurroad && !virtualRingInTrack.active()) {
            ringTurn = buildForcedRingEntryBridge(result.mask, left ? sampleL : sampleR,
                                                  left ? sampleR : sampleL, vehiclePoint,
                                                  left, roadHalfWidth, result.seedFound, activeIsland);
        }
    } else if (gapFree && runningRing) {
        ringTurn = buildRingOuterBridge(result.mask, leftRunning ? sampleL : sampleR,
                                        leftRunning ? sampleR : sampleL, leftRunning, roadHalfWidth, true);
    }
    bool usingRingTurn = false;
    if (!followingCorner && !enteringRing && !runningRing && !leftOut && !rightOut && !endingRing &&
        (selectedCenter == nullptr || result.singleEdge) && (renderBird || renderMaze) &&
        (!debugLeft.empty() || !debugRight.empty())) {
        const bool debugVisibleLeft = !debugLeft.empty();
        std::vector<cv::Point2f> ipmDebug;
        bird::transformPoints(debugVisibleLeft ? debugLeft : debugRight, ipmDebug);
        const auto debugFiltered = bird::suppressLateralSpikes(
            ipmDebug, config::kLateralMedianRadius, config::kLateralMedianMaxDeviationPx);
        debugSample = bird::resamplePoints(
            bird::smoothPoints(debugFiltered, config::kSmoothRadius), sampleSpacing);
        if (debugSample.size() >= 2) {
            debugCenter = bird::offsetToCenter(debugSample, roadHalfWidth,
                                               debugVisibleLeft ? +1 : -1,
                                               config::kCenterTangentSpan);
            if (debugCenter.size() >= 2)
                hasDebugPreview = bird::findPreviewPoint(
                    debugCenter, vehiclePoint, debugPreview, options.lookaheadPx);
        }
    }


//    std::cout << "state=" << static_cast<int>(state)<< " selectedSide=" << selected.side
//           << " leftCount=" << sampleL.size()<< " rightCount=" << sampleR.size()<< std::endl;

    // 阶段 4：沿选中的中线寻找预瞄点，换算预瞄角与 Pure Pursuit 转向量。
    // 速度自适应动态预瞄：低速 (<=1.10 m/s) 与旧定长预瞄严格一致；
    // 高速 (1.4~2.6 m/s) 自动将预瞄由 108px(0.29m) 平滑拉长至 135~223px(0.36~0.60m)，
    // 抵消 55~90 ms 图像+串口+舵机相位滞后并消除高速直道画龙；环内/绕障保持紧凑上限防切岛/擦障。
    const bool inTightRing = enteringRing || runningRing || leftOut || rightOut;
    const float speedExtraLookahead = (options.ringSpeedMps > 1.10f)
        ? std::clamp((options.ringSpeedMps - 1.10f) * 85.f, 0.f, 115.f)
        : 0.f;
    /* 速度规划曲率(bit5)使用与 F407 speed_preview_near_m 一致的
     * “普通预瞄+速度自适应”距离：不能在 followingCorner/环岛等状态缩短，
     * 否则 F407 会把近距离曲率误当成远距离，出现制动早晚跳变和速度抽动。 */
    const float speedLookPx = options.lookaheadPx + speedExtraLookahead;
    const float lookahead = (inTightRing || followingCorner)
        ? (ringLookaheadBase + std::min(speedExtraLookahead * 0.15f, 15.f))
        : speedLookPx;
    /* 普通双边赛道赛车线：按局部几何曲率把选中中线向弯内平移（最大 10.0 cm），
     * 让车在不超出车道的前提下缩短弯道路径、降低入弯/出弯曲率变化。只作用于
     * 普通实测双边巡线；环岛、十字、补线、单边、黄障绕行和漂移恢复保持原中线。 */
    std::vector<cv::Point2f> racingCenterBuffer;
    if (options.enableRacingLine && selectedCenter != nullptr && selectedCenter->size() >= 7 &&
        state == bird::CrossState::None && !anyCrossSignal && !crossFilled &&
        ringState == bird::RingState::None && !leftRingBegin && !rightRingBegin &&
        !inTightRing && !followingCorner && !result.singleEdge &&
        !frenetYellowBypass.active() &&
        result.gap.phase == task::GapPhase::Disabled) {
        racingCenterBuffer = bird::buildInsideRacingCenter(*selectedCenter, config::kMetersPerPixel);
        if (racingCenterBuffer.size() == selectedCenter->size()) {
            selectedCenter = &racingCenterBuffer;
        }
    }
    bool hasPreview = false;

    if (selectedCenter != nullptr) {hasPreview = bird::findPreviewPoint
        (*selectedCenter,vehiclePoint,previewPoint,lookahead);
    }
    control::PurePursuitResult pp;
    if (followingCorner) {
        // 已走过的弧段落到后轴后方，按前向预瞄圆取交点，避免从旧起点累计弧长。
        pp = calculateCurvedPathPursuit(cornerTrack.center(), vehiclePoint, lookahead,
                                        cornerTrack.side(), previewPoint, 35.f);
        // 车身偏在内侧时，近点可能仍落在外侧。仅在已验证的弧线上找更远的同向点。
        if (pp.valid && pp.curvature * cornerTrack.side() < 0.65f) {
            cv::Point2f farther;
            const auto candidate = calculateCurvedPathPursuit(cornerTrack.center(), vehiclePoint,
                std::max(lookahead, 1.9f * roadHalfWidth), cornerTrack.side(), farther, 0.f);
            if (candidate.valid && candidate.curvature * cornerTrack.side() >= 0.65f) {
                pp = candidate;
                previewPoint = farther;
            }
        }
        if (cornerCoast && pp.valid && lastRingTurnKappa * cornerTrack.side() > 0.f) {
            // 只有记忆线时按实际帧周期平滑，实测补线首帧不延迟。
            const float alpha = 1.f - std::exp(-stateDt / 0.05f);
            pp.curvature = lastRingTurnKappa + alpha * (pp.curvature - lastRingTurnKappa);
            pp.steeringDegrees = std::atan(config::kWheelBaseMeters * pp.curvature) *
                                 180.f / static_cast<float>(CV_PI);
        }
        hasPreview = pp.valid;
    } else if (exitBridged) {
        previewPoint = exitPreview;
        hasPreview = true;
        pp = exitPursuit;
    } else if (finishOnArc) {
        previewPoint = arcTarget;
        hasPreview = true;
        pp = control::calculatePurePursuit(vehiclePoint, previewPoint,
            config::kMetersPerPixel, config::kWheelBaseMeters);
    } else if (exitVirtualTracked) {
        previewPoint = exitVirtualPreview;
        hasPreview = true;
        pp = exitVirtualPursuit;
    } else if (exitHeld) {
        pp = ringExitMemory.pursuit;
    } else if (exitFallbackActive) {
        pp = exitFallbackPursuit;
        previewPoint = exitFallbackPreview;
        hasPreview = true;
    } else if (hasPreview && !enteringRing) {
        pp = control::calculatePurePursuit(vehiclePoint, previewPoint,
            config::kMetersPerPixel, config::kWheelBaseMeters);
    }
    /* 急弯收紧预瞄：上游简化库固定 80 px≈0.19 m，本车一圈默认 200 px≈0.47 m。
     * 圆弧上 PP 曲率 2e/d² 与预瞄长度无关，但长预瞄在入弯/出弯过渡段会把预瞄
     * 点拖过弯心，表现为入弯偏晚、切弯、到弯心才猛打。这里只在普通赛道、当前
     * PP 已看到明显曲率时，用 0.55×预瞄（下限 80 px、上限 140 px）复算一次；
     * 只有复算曲率更急才替换。followingCorner/环岛/单边/绕障已有各自近预瞄，
     * 不参与，避免干扰环岛内岛走廊与单边估计。 */
    if (!inTightRing && !followingCorner && !result.singleEdge &&
        ringState == bird::RingState::None &&
        selectedCenter != nullptr && pp.valid &&
        std::abs(pp.curvature) >= 2.2f) {
        const float tightPx = std::clamp(lookahead * 0.55f, 80.f, 140.f);
        cv::Point2f tightTarget;
        if (tightPx + 1.f < lookahead &&
            bird::findPreviewPoint(*selectedCenter, vehiclePoint, tightTarget, tightPx)) {
            const auto tightPp = control::calculatePurePursuit(vehiclePoint, tightTarget,
                config::kMetersPerPixel, config::kWheelBaseMeters);
            if (tightPp.valid && std::abs(tightPp.curvature) > std::abs(pp.curvature)) {
                pp = tightPp;
                previewPoint = tightTarget;
                hasPreview = true;
            }
        }
    }
    bool ringEstimated = cornerCoast || (exitBend && result.singleEdge) || exitHeld ||
                         exitVirtualTracked;
    const float frameTravel = ringStepMotionValid ? std::abs(ringStepDsM)
        : (options.ringSpeedKnown ? std::max(0.f, options.ringSpeedMps) * stateDt : 0.f);
    // 只有上次真正被选中的路径可用于推算。第 3 节预算：
    //   - 缺一边但有可行白路：250 ms / 0.35 m，并用可见一致实测边做 2-DoF 横向重锚（不重置计时）；
    //   - 完全无视觉证据：160 ms / 0.20 m，耗尽即停止推算并清曲率有效位！
    const auto trackRingArc = [&](int side) {
        if (!result.seedFound || !virtualRingInTrack.active() || !ringStepMotionValid) return false;
        const bool hasViableWhiteRoad = result.seedFound && !result.mask.empty() &&
            cv::countNonZero(result.mask) > static_cast<int>(result.mask.total() / 20);
        const float maxMs = hasViableWhiteRoad ? 250.f : 160.f;
        const float maxM = hasViableWhiteRoad ? 0.35f : 0.20f;
        if (!ringBudgetAllows(maxMs, maxM)) {
            virtualRingInTrack.releaseWithBlend(4);
            return false;
        }
        const std::vector<cv::Point2f>* realInL = (sampleL.size() >= 10) ? &sampleL : nullptr;
        const std::vector<cv::Point2f>* realInR = (sampleR.size() >= 10) ? &sampleR : nullptr;
        if (!virtualRingInTrack.stepMeasuredRing(virtual_edge::Kind::RingIn, side, vehiclePoint,
                ringStepDsM, ringStepDYawRightRad, ringStepMotionValid, maxMs, maxM,
                hasViableWhiteRoad ? result.mask : cv::Mat(),
                hasViableWhiteRoad ? result.blueMask : cv::Mat(),
                activeIsland, roadHalfWidth,
                realInL, realInR, now)) return false;
        const auto& path = virtualRingInTrack.center();
        if (virtualRingInTrack.traveledM() > maxM || path.size() < 6) {
            virtualRingInTrack.reset();
            return false;
        }
        cv::Point2f target;
        auto predicted = calculateCurvedPathPursuit(path, vehiclePoint, lookahead, side, target, 35.f);
        if (!predicted.valid || side * predicted.curvature < 0.25f ||
            vehiclePoint.y - target.y < 0.4f * lookahead) return false;
        if (side * lastRingTurnKappa > 0.f) {
            const float alpha = 1.f - std::exp(-stateDt / 0.05f);
            predicted.curvature = lastRingTurnKappa + alpha * (predicted.curvature - lastRingTurnKappa);
            predicted.steeringDegrees = std::atan(config::kWheelBaseMeters * predicted.curvature) *
                                        180.f / static_cast<float>(CV_PI);
        }
        pp = predicted;
        previewPoint = target;
        selected = {&path, side < 0 ? "LEFT_RING_TRACK" : "RIGHT_RING_TRACK"};
        result.virtualEdge = virtualRingInTrack.snapshot();
        ringEstimated = true;
        hasPreview = true;
        // 如下一帧完全失去画面，静态保持也要扣掉已预测的距离和帧数。
        control::PurePursuitResult missing;
        ringInContinuity.update(side, missing, now, true, nullptr, frameTravel);
        return true;
    };
    bool measuredEntryArc = false;
    ring_geo::RingRoute islandRunningRoute;
    std::vector<cv::Point2f> ringHandoffBlended;
    if (enteringRing && gapFree) {
        const bool left = ringState == bird::RingState::LeftIn;
        const int direction = left ? -1 : +1;
        constexpr float innerArcExtraLookahead = 10.f;
        if (!ringTurn.center.empty()) {
            if (entryBridgePursuit.valid && !usingIslandSafeGuide && !spurroadBridge.valid) {
                pp = entryBridgePursuit;
                previewPoint = entryBridgeTarget;
            } else if (!usingIslandSafeGuide) {
                pp = calculateCurvedPathPursuit(ringTurn.center, vehiclePoint, lookahead,
                                                direction, previewPoint, 45.f);
                if (pp.valid && direction * pp.curvature < 0.65f) pp = {};
            } else {
                pp = calculateRingInPursuit(ringTurn.center, vehiclePoint, lookahead, direction,
                                            false, previewPoint, false);
                // 仅允许同向弯入环内；严禁在 IN 阶段把圆岛直道/外避线（反向曲率）当成入环引导！
                if (!pp.valid && usingIslandSafeGuide && !(isBegin && mouthArcNear) &&
                    bird::findPreviewPoint(ringTurn.center, vehiclePoint, previewPoint, lookahead)) {
                    const auto safePp = control::calculatePurePursuit(vehiclePoint, previewPoint,
                        config::kMetersPerPixel, config::kWheelBaseMeters);
                    if (safePp.valid && direction * safePp.curvature >= 0.35f) pp = safePp;
                }
            }
            usingRingTurn = pp.valid;
            if (usingRingTurn)
                selected = {&ringTurn.center, left ? "LEFT_RING_OUTER_BRIDGE" : "RIGHT_RING_OUTER_BRIDGE"};
        }
        if (!pp.valid && isBegin && mouthArcNear) {
            selected = {&mouthArcCenter, left ? "LEFT_RING_ARC" : "RIGHT_RING_ARC"};
            measuredEntryArc = true;
            pp = mouthArc;
            previewPoint = mouthArcTarget;
        }
        if (!pp.valid && guideNear) {
            selected = {&ringGuide, left ? "LEFT_RING_UPPER" : "RIGHT_RING_UPPER"};
            pp = guidePursuit;
            previewPoint = guideTarget;
        }
        if (!pp.valid) {
            selected = {left ? &centerL : &centerR, left ? "LEFT_RING_ARC" : "RIGHT_RING_ARC"};
            pp = calculateRingInPursuit(*selected.line, vehiclePoint, lookahead, direction,
                                        false, previewPoint, true, innerArcExtraLookahead);
            if (!pp.valid)
                pp = calculateVisibleRingArc(*selected.line, vehiclePoint, lookahead, direction, previewPoint);
        }
        if (!pp.valid && !ringGuide.empty()) {
            selected = {&ringGuide, left ? "LEFT_RING_UPPER" : "RIGHT_RING_UPPER"};
            pp = calculateRingInPursuit(*selected.line, vehiclePoint, lookahead, direction, false, previewPoint, false);
        }
        if (!pp.valid) {
            selected = {left ? &centerR : &centerL, left ? "LEFT_RING_OUTER_ARC" : "RIGHT_RING_OUTER_ARC"};
            pp = calculateRingInPursuit(*selected.line, vehiclePoint, lookahead, direction, true, previewPoint);
        }
        const bool weakGuide = usingIslandSafeGuide && pp.curvature * direction < 0.35f &&
                               lastRingTurnKappa * direction >= 0.65f;
        if (weakGuide && ringInContinuity.lastBridge().empty()) {
            // 上帧跟内弧时优先检查内弧是否仍在，避免用预测帧代替真实转弯证据。
            const auto& inner = left ? centerL : centerR;
            cv::Point2f target;
            const auto measured = calculateVisibleRingArc(inner, vehiclePoint, lookahead, direction, target);
            if (measured.valid) {
                pp = measured;
                previewPoint = target;
                usingRingTurn = false;
                selected = {&inner, left ? "LEFT_RING_ARC" : "RIGHT_RING_ARC"};
            }
        }
        const bool needBackup = !pp.valid || (weakGuide && usingRingTurn) ||
            (pp.curvature * direction < 0.35f && pp.curvature * direction >= -0.1f);
        const bool followRecall = (memoryTurnRequest || needBackup) && recalledPursuit.valid &&
            ringBudgetAllows(250.f, 0.35f);
        if (followRecall || ((!pp.valid || (weakGuide && usingRingTurn)) && trackRingArc(direction))) {
            usingRingTurn = false;
            if (followRecall) {
                pp = recalledPursuit;
                previewPoint = recalledPreview;
                hasPreview = true;
                ringEstimated = true;
                selected = {&recalledEntry.center, left ? "LEFT_RING_ENTRY_MEMORY" : "RIGHT_RING_ENTRY_MEMORY"};
            }
            if (deferRingStep) {
                ringState = ringMachine.update(false, false, ringLeftCornerFound,
                    ringRightCornerFound, sampleL, sampleR, !ringGuide.empty(), false, false, false, false,
                    false, false, stateDt, ringStepYawDeg, ringYawTracked,
                    bird::RingEvidence::Missing, true, exitCorridorVisible);
            }
        } else {
        if (weakGuide && usingRingTurn) {
            pp = {};
            usingRingTurn = false;
        }
        const auto action = ringInContinuity.update(direction, pp, now, !usingIslandSafeGuide,
                                                   usingRingTurn ? &ringTurn.edge : nullptr, frameTravel);
        hasPreview = action == RingInAction::Measured;
        if (deferRingStep) {
            cv::Point2f verifiedTarget;
            const bool innerArc = hasPreview && calculateVisibleRingArc(left ? centerL : centerR,
                vehiclePoint, lookahead, direction, verifiedTarget).valid;
            measuredEntryArc = innerArc && selected.line == (left ? &centerL : &centerR);
            // 三类证据分级：Strong=有效同向实测弯道；Missing=缺测/仅估计；Contradictory=明确反证。
            // 注意：绝不因 spurroadBridge 仍可见而清零 turnFrames（入环过程中顶部外弧自然持续可见，
            // 否则 turnFrames 永远归零卡死在 IN！早跳保护已由 accumYawDeg >= inMinYawDeg 严格把关）。
            bird::RingEvidence inEv = bird::RingEvidence::Missing;
            if (hasPreview) {
                const bool strongInward = innerArc || (pp.valid && direction * pp.curvature >= 0.60f);
                const bool oppositeTurn = pp.valid && direction * pp.curvature < -0.30f;
                if (oppositeTurn) inEv = bird::RingEvidence::Contradictory;
                else if (strongInward) inEv = bird::RingEvidence::Strong;
                else inEv = bird::RingEvidence::Missing;
            }
            const bool inUpperGuideVisible = !ringGuide.empty() || usingRingTurn ||
                spurroadBridge.valid || islandGuide.valid || (hasPreview && direction * pp.curvature >= 0.50f);
            ringState = ringMachine.update(false, false, ringLeftCornerFound,
                ringRightCornerFound, sampleL, sampleR, inUpperGuideVisible, false, innerArc, false, hasPreview,
                false, false, stateDt, ringStepYawDeg, ringYawTracked,
                inEv, true, exitCorridorVisible);
        }
        if (action == RingInAction::Estimated) {
            ringEstimated = true;
            selected = {nullptr, left ? "LEFT_RING_HOLD" : "RIGHT_RING_HOLD"};
        } else if (action == RingInAction::Wait) {
            selected = {nullptr, left ? "LEFT_RING_LOST" : "RIGHT_RING_LOST"};
        } else if (action == RingInAction::Abandon) {
            // 高速转向点已下发时，历史轨迹过期只撤销曲率，不跳回普通单边巡线。
            if (ringMachine.fastEntryCommitted || (ringYawTracked && ringMachine.accumYawDeg >= 10.f)) {
                pp = {};
                hasPreview = false;
                selected = {nullptr, left ? "LEFT_RING_IN_WAIT" : "RIGHT_RING_IN_WAIT"};
                result.ringRejectReason = ringMachine.fastEntryCommitted ? "entry_recover_wait" : "in_midturn_no_abort";
            } else {
                ringMachine = {};
                ringMouth = {};
                ringInContinuity = {};
                ringAntiReentryRemainM = 0.25f;
                ringAntiReentryRemainSec = 0.30f;
                ringState = bird::RingState::None;
                const auto ordinary = centerSelector.update(state, centerL, centerR,
                    vehiclePoint, sampleL.size(), sampleR.size());
                selected = {ordinary.line, "RING_ABORT"};
                hasPreview = selected.line &&
                    bird::findPreviewPoint(*selected.line, vehiclePoint, previewPoint, lookahead);
                if (hasPreview) {
                    pp = control::calculatePurePursuit(vehiclePoint, previewPoint,
                        config::kMetersPerPixel, config::kWheelBaseMeters);
                }
            }
        }
        }
        if (!ringEstimated && pp.valid) {
            markRingMeasured();
        } else if (ringEstimated) {
            // 统一记忆预算门禁：从最后一次实测累计，更换来源绝不重新计时！
            const bool hasWhite = result.seedFound && !result.mask.empty() &&
                cv::countNonZero(result.mask) > static_cast<int>(result.mask.total() / 20);
            const float maxMs = hasWhite ? 250.f : 160.f;
            const float maxM = hasWhite ? 0.35f : 0.20f;
            if (!ringBudgetAllows(maxMs, maxM)) {
                pp = {};
                hasPreview = false;
                ringEstimated = false;
                selected = {nullptr, left ? "LEFT_RING_BUDGET_EXPIRED" : "RIGHT_RING_BUDGET_EXPIRED"};
                result.ringRejectReason = "ring_memory_budget_expired";
            } else {
                ringMemoryTravelM += frameStepTravelM;
            }
        }
        selectedCenter = selected.line;
    } else if (runningRing && gapFree) {
        const int direction = leftRunning ? -1 : +1;
        // 1) 借鉴 icar-pd：若进入环岛时上分叉角点（spurroad / 顶部外环角）仍清晰可见，
        // 优先用平滑外凸贝塞尔拉线把车头稳稳带入环道，直接解决图B“进入时转不过去”的问题。
        if (spurroadBridge.valid) {
            cv::Point2f spTarget;
            const auto spCand = calculateCurvedPathPursuit(spurroadBridge.center, vehiclePoint,
                                                           lookahead, direction, spTarget, 45.f);
            if (spCand.valid && direction * spCand.curvature >= 0.65f) {
                ringTurn = {spurroadBridge.edge, spurroadBridge.center};
                usingRingTurn = true;
                pp = spCand;
                previewPoint = spTarget;
                selected = {&ringTurn.center, leftRunning ? "LEFT_RING_OUTER_BRIDGE" : "RIGHT_RING_OUTER_BRIDGE"};
            }
        }
        if (!usingRingTurn && !ringTurn.center.empty()) {
            cv::Point2f target;
            const auto candidate = calculateRingInPursuit(ringTurn.center, vehiclePoint, lookahead, direction,
                                                          false, target, true, 25.f);
            if (candidate.valid) {
                usingRingTurn = true;
                pp = candidate;
                previewPoint = target;
                selected = {&ringTurn.center, leftRunning ? "LEFT_RING_OUTER_BRIDGE" : "RIGHT_RING_OUTER_BRIDGE"};
            }
        }
        // 2) 防御 C 形内岛下腹反拐（大环岛 R=0.75 m 刚入环时近端 95 px 仍落于岛腰下方）：
        //    主动沿实测内环中线越过下腹向远端探寻真正向环内转弯的上半肩弧（放宽至 >=0.38 1/m 以兼容大环岛），
        //    确保只要实测内环弧或圆岛清晰可见就绝不掉进 RING_LOST！
        if (!usingRingTurn && (!pp.valid || direction * pp.curvature < 0.35f) && selected.line != nullptr) {
            bool fixedWrongWay = false;
            for (float extraLa : {50.f, 95.f, 145.f, 200.f, 260.f, 325.f, 395.f}) {
                cv::Point2f aheadTarget;
                const auto aheadCand = calculateCurvedPathPursuit(*selected.line, vehiclePoint, lookahead + extraLa,
                                                                  direction, aheadTarget, 0.f);
                if (aheadCand.valid && (vehiclePoint.y - aheadTarget.y) >= 24.f &&
                    direction * aheadCand.curvature >= 0.40f && direction * aheadCand.curvature <= 3.4f) {
                    pp = aheadCand;
                    previewPoint = aheadTarget;
                    hasPreview = true;
                    fixedWrongWay = true;
                    break;
                }
            }
            if (!fixedWrongWay && islandGuide.valid) {
                cv::Point2f igTarget;
                const auto igCand = calculateRingInPursuit(islandGuide.center, vehiclePoint, lookahead,
                                                           direction, false, igTarget, false);
                if (igCand.valid && direction * igCand.curvature >= 0.55f) {
                    ringTurn = {islandGuide.outerEdge, islandGuide.center};
                    usingRingTurn = true;
                    pp = igCand;
                    previewPoint = igTarget;
                    selected = {&ringTurn.center, leftRunning ? "LEFT_RING_OUTER_BRIDGE" : "RIGHT_RING_OUTER_BRIDGE"};
                }
            }
        }
        // 2b) 修复 Smoking Gun #4（环内单边裁切或下腹反拐导致掉进 RING_LOST 停车/撞岛！）：
        //     只要圆岛轮廓清晰可见（activeIsland.valid），立即构建与岛心同心的成对双边环道，
        //     沿同心弧越过岛腰下腹向环肩前瞻，绝不在圆岛与白路清晰可见时输出 RING_LOST！
        if (!usingRingTurn && (!pp.valid || direction * pp.curvature < 0.05f) && activeIsland.valid) {
            islandRunningRoute = ring_geo::buildIslandRunningDualEdge(
                result.mask, activeIsland, activeUpperOuter,
                leftRunning ? sampleL : sampleR, leftRunning ? sampleR : sampleL,
                vehiclePoint, leftRunning, roadHalfWidth);
            if (islandRunningRoute.valid()) {
                for (float extraLa : {0.f, 45.f, 95.f, 150.f, 210.f, 275.f, 345.f}) {
                    cv::Point2f irTarget;
                    const auto irCand = calculateCurvedPathPursuit(islandRunningRoute.center, vehiclePoint,
                                                                   lookahead + extraLa, direction, irTarget, 0.f);
                    if (irCand.valid && (vehiclePoint.y - irTarget.y) >= 24.f &&
                        direction * irCand.curvature >= 0.35f && direction * irCand.curvature <= 3.4f) {
                        pp = irCand;
                        previewPoint = irTarget;
                        hasPreview = true;
                        selected = {&islandRunningRoute.center, islandRunningRoute.source.c_str()};
                        break;
                    }
                }
            }
        }
        // 2c) 若顶部外环弧清晰可见（activeUpperOuter.valid）且前序路径仍落于下腹失效，沿实测顶部外弧内推半宽求同向中线！
        if (!usingRingTurn && (!pp.valid || direction * pp.curvature < 0.05f) &&
            activeUpperOuter.valid && activeUpperOuter.birdArc.size() >= 8) {
            extCenterBuffer = bird::offsetToCenter(activeUpperOuter.birdArc, roadHalfWidth, direction);
            if (extCenterBuffer.size() >= 6) {
                for (float extraLa : {0.f, 60.f, 120.f, 180.f, 240.f}) {
                    cv::Point2f uoTarget;
                    const auto uoCand = calculateCurvedPathPursuit(extCenterBuffer, vehiclePoint,
                                                                   lookahead + extraLa, direction, uoTarget, 0.f);
                    if (uoCand.valid && (vehiclePoint.y - uoTarget.y) >= 24.f &&
                        direction * uoCand.curvature >= 0.35f && direction * uoCand.curvature <= 3.4f) {
                        pp = uoCand;
                        previewPoint = uoTarget;
                        hasPreview = true;
                        selected = {&extCenterBuffer, leftRunning ? "LEFT_RING_UPPER_ARC" : "RIGHT_RING_UPPER_ARC"};
                        break;
                    }
                }
            }
        }
        // 禁止在 RUNNING 期间因为某帧外侧边线更长或内弧被 C 形下腹干扰而输出反向强转向！
        if (pp.valid && direction * pp.curvature < -0.15f) {
            pp = {};
            hasPreview = false;
        }
        if (!pp.valid) {
            const auto& outer = leftRunning ? centerR : centerL;
            pp = calculateVisibleRingArc(outer, vehiclePoint, lookahead, direction, previewPoint);
            if (pp.valid)
                selected = {&outer, leftRunning ? "LEFT_RING_OUTER_ARC" : "RIGHT_RING_OUTER_ARC"};
        }
        // 120° 广角在环内常出现单边裁切（内环出画、只剩弯曲外墙）：
        // 若严格三点圆因边缘拉伸抖动未通过，且外墙确为向环内弯曲的弧线（绝不接受直边），
        // 配合 --single-edge-arc-extend 沿末端圆弧延长后继续循环，防止中途掉进 RING_LOST。
        if (!pp.valid) {
            const auto& outerRaw = leftRunning ? sampleR : sampleL;
            const bool outerNotStraight = outerRaw.size() >= 6 &&
                !bird::isLongStraight(outerRaw) && !bird::isShortStraight(outerRaw);
            if (outerNotStraight) {
                const std::vector<cv::Point2f>* useOuterCenter = leftRunning ? &centerR : &centerL;
                if (options.singleEdgeArcExtend && outerRaw.size() < 18) {
                    extEdgeBuffer = bird::extendEdgeAlongArc(outerRaw, outerRaw.front().y - (lookahead + 15.f));
                    extCenterBuffer = bird::offsetToCenter(extEdgeBuffer, roadHalfWidth, leftRunning ? -1 : +1);
                    if (extCenterBuffer.size() >= 6) useOuterCenter = &extCenterBuffer;
                }
                cv::Point2f outerTarget;
                const auto candidate = calculateRingInPursuit(*useOuterCenter, vehiclePoint, lookahead,
                                                              direction, false, outerTarget, false);
                if (candidate.valid && direction * candidate.curvature >= 0.40f) {
                    pp = candidate;
                    previewPoint = outerTarget;
                    selected = {useOuterCenter, leftRunning ? "LEFT_RING_OUTER_ARC" : "RIGHT_RING_OUTER_ARC"};
                }
            }
        }
        if (pp.valid || !trackRingArc(direction)) {
            const auto action = ringInContinuity.update(direction, pp, now, false,
                                                       usingRingTurn ? &ringTurn.edge : nullptr, frameTravel);
            hasPreview = action == RingInAction::Measured;
            if (action == RingInAction::Estimated) {
                ringEstimated = true;
                selected = {nullptr, leftRunning ? "LEFT_RING_HOLD" : "RIGHT_RING_HOLD"};
            } else if (!hasPreview) {
                selected = {nullptr, leftRunning ? "LEFT_RING_LOST" : "RIGHT_RING_LOST"};
            }
        }
        if (!ringEstimated && pp.valid) {
            markRingMeasured();
        } else if (ringEstimated) {
            const bool hasWhite = result.seedFound && !result.mask.empty() &&
                cv::countNonZero(result.mask) > static_cast<int>(result.mask.total() / 20);
            const float maxMs = hasWhite ? 250.f : 160.f;
            const float maxM = hasWhite ? 0.35f : 0.20f;
            if (!ringBudgetAllows(maxMs, maxM)) {
                pp = {};
                hasPreview = false;
                ringEstimated = false;
                selected = {nullptr, leftRunning ? "LEFT_RING_BUDGET_EXPIRED" : "RIGHT_RING_BUDGET_EXPIRED"};
                result.ringRejectReason = "ring_memory_budget_expired";
            } else {
                ringMemoryTravelM += frameStepTravelM;
            }
        }
        selectedCenter = selected.line;
    } else {
        ringInContinuity = {};
        if ((leftOut || rightOut) && ringEstimated) {
            ringMemoryTravelM += frameStepTravelM;
        } else if ((approachingRing || endingRing) && pp.valid && !ringEstimated) {
            markRingMeasured();
        }
        // 第 4 节 END -> NONE 沿程平滑减小虚拟边线权重（距离驱动，严格随 exit_handoff_m 衰减，帧率无关）。
        if (ringState == bird::RingState::None && ringExitHandoffRemainM > 0.f &&
            !ringExitHandoffCenter.empty() && selectedCenter != nullptr && selectedCenter->size() >= 6 &&
            result.seedFound && !result.singleEdge && !crossFilled && !followingCorner) {
            const float stepH = (frameStepTravelM > 1e-4f) ? frameStepTravelM : (0.5f * stateDt);
            if (ringStepMotionValid) {
                ringExitHandoffCenter = virtual_edge::propagatePolylineKinematicMetric(
                    ringExitHandoffCenter, vehiclePoint, ringStepDsM, ringStepDYawRightRad);
            }
            ringExitHandoffRemainM = std::max(0.f, ringExitHandoffRemainM - stepH);
            const float w = std::clamp(ringExitHandoffRemainM / std::max(0.05f, ringExitHandoffTotalM), 0.f, 0.8f);
            if (w > 0.03f && ringExitHandoffCenter.size() >= 4) {
                ringHandoffBlended = virtual_edge::blendCenterLines(ringExitHandoffCenter, *selectedCenter, w);
                if (ringHandoffBlended.size() >= 6 &&
                    ring_geo::isPathCollisionFree(result.mask, ringHandoffBlended, {}, roadHalfWidth)) {
                    selected = {&ringHandoffBlended, "RING_EXIT_HANDOFF"};
                    selectedCenter = selected.line;
                    if (bird::findPreviewPoint(*selectedCenter, vehiclePoint, previewPoint, lookahead)) {
                        const auto hp = control::calculatePurePursuit(vehiclePoint, previewPoint,
                            config::kMetersPerPixel, config::kWheelBaseMeters);
                        if (hp.valid) { pp = hp; hasPreview = true; }
                    }
                } else {
                    ringExitHandoffRemainM = 0.f;
                    ringExitHandoffCenter.clear();
                }
            } else {
                ringExitHandoffRemainM = 0.f;
                ringExitHandoffCenter.clear();
            }
        } else if (ringState != bird::RingState::None) {
            ringExitHandoffRemainM = 0.f;
            ringExitHandoffCenter.clear();
        }
    }
    // 执行器物理饱和（实车录屏 #0~#60：LEFT_RING_OUTER_ARC 长时间钉死在 k=+5.000 / -39.1°）：
    // 车辆前轮实际转角上限约 31°（k≈3.6 1/m），环岛中线真实曲率仅 ~2.0 1/m；
    // 环岛各阶段统一把下发曲率限幅到 3.6 1/m（保持符号与预瞄点不变），避免舵机满舵画龙。
    if (pp.valid && (ringState != bird::RingState::None) && std::abs(pp.curvature) > 3.6f) {
        pp.curvature = std::copysign(3.6f, pp.curvature);
        pp.steeringDegrees = std::atan(config::kWheelBaseMeters * pp.curvature) * 180.f /
                             static_cast<float>(CV_PI);
    } else if (pp.valid && std::abs(pp.curvature) > 19.5f) {
        // 放开原先 6.5 /m 的人为封顶，仅在串口协议硬上限 (±20.0 /m) 内侧 19.5 /m 兜底防拒发丢控(tx=0)；
        // 实际急弯曲率上限交由 F407 屏幕“转向限幅 -> 曲率限幅”(默认 15.0 /m，可调 1..25 /m) 实时掌控。
        pp.curvature = std::copysign(19.5f, pp.curvature);
        pp.steeringDegrees = std::atan(config::kWheelBaseMeters * pp.curvature) * 180.f /
                             static_cast<float>(CV_PI);
    }
    // 追踪近期是否刚在真实赛道上正常巡线：用于区分“冷启动桌面对空/曝光坏”与“高速过弯甩尾漂出”。
    if (result.seedFound && (sampleL.size() >= 10 || sampleR.size() >= 10)) {
        framesSinceMeasuredTrack = 0;
    } else if (framesSinceMeasuredTrack < 10000) {
        ++framesSinceMeasuredTrack;
    }
    // 防跑飞/出环车身偏斜后环岛状态机卡死变瞎（第 4 节改为无帧率依赖时间阈值 offTrackLostSec = 0.20s）：
    // OUT/END 阶段即使底部有残桩导致 seedFound=true，只要连续 0.20s 无法产出有效预瞄且画面可见白路，同样主动释放状态机，
    // 让正常双边/DRIFT_RECOVER 立刻把车拉回主路，杜绝出环口卡死不动。
    if (ringState != bird::RingState::None && (!result.seedFound || leftOut || rightOut || endingRing) && !pp.valid &&
        !result.mask.empty() && cv::countNonZero(result.mask) >= 600) {
        ++offTrackRingLostFrames;
        offTrackRingLostSec += stateDt;
        if (offTrackRingLostSec >= ringMachine.cfg.offTrackLostSec) {
            ringMachine = {};
            ringMouth = {};
            ringInContinuity = {};
            ringExitMemory = {};
            ringCornerMemory = {};
            ringMeasuredIslandRadiusPx = 0.f;
            ringState = bird::RingState::None;
            offTrackRingLostFrames = 0;
            offTrackRingLostSec = 0.f;
        }
    } else {
        offTrackRingLostFrames = 0;
        offTrackRingLostSec = 0.f;
    }
    // 丢失近边或出环车身未回正时，从还看得见的白路连通域取回正目标，不在纯蓝盲区构造虚假方向。
    bool driftRecoveryActive = false;
    const bool exitDriftAllowed = leftOut || rightOut || endingRing;
    if (!pp.valid && !(enteringRing && ringMachine.fastEntryCommitted) &&
        !pointedRoadEnd && options.mode == TrackMode::Hsv && gapFree && !result.mask.empty() &&
        !result.blueMask.empty() && !frenetYellowBypass.active() &&
        (ringState == bird::RingState::None || exitDriftAllowed || (!result.seedFound && recentTurnSeconds > 0.f))) {
        const double area = static_cast<double>(result.mask.total());
        const cv::Rect nearRoad(result.mask.cols * 15 / 100, result.mask.rows / 2,
                                result.mask.cols * 70 / 100, result.mask.rows * 45 / 100);
        const bool centeredGap = recentTurnSeconds <= 0.f && !exitDriftAllowed &&
            cv::countNonZero(result.blueMask(nearRoad)) >= 0.68 * nearRoad.area() &&
            cv::countNonZero(result.mask(nearRoad)) <= 0.05 * nearRoad.area();
        // 环岛宽阔出环分叉口常见白路占比 75%~88%、仅顶角露蓝 1.5%~4%；放宽到 [1.5%蓝, 90%白] 避免宽口误拒回正。
        if (cv::countNonZero(result.blueMask) >= 0.015 * area && cv::countNonZero(result.mask) <= 0.90 * area) {
            const auto centers = track::recoverRoadCenters(result.mask, recentTurnDirection);
            // 从最近的可信白路向前看一小段，避免远方相邻赛道把车头拉反。
            const auto span = std::min<std::size_t>(centers.size(), 18);
            if (span > 0) {
                const bool forwardRoadVisible = centers.back().y < result.mask.rows * 65 / 100;
                if (exitDriftAllowed && !forwardRoadVisible) {
                    // 出环面向大面积蓝底墙（仅底边残余白条）时绝不凭空生成伪出环指令。
                } else {
                    const auto& target = centers[span / 2];
                    const cv::Point2f aim(UndistInverseMapW[target.y][target.x], UndistInverseMapH[target.y][target.x]);
                    const float dx = aim.x - vehiclePoint.x;
                    const float forward = vehiclePoint.y - aim.y;
                    const bool usable = std::isfinite(dx) && std::abs(dx) <= 950.f &&
                                        forward >= 15.f && forward <= 950.f;
                    const float offset = usable ? dx : target.x - 0.5f * result.mask.cols;
                    const float minOffset = centeredGap ? (usable ? 90.f : 70.f) : 18.f;
                    if (std::abs(offset) >= minOffset ||
                        (forwardRoadVisible && (exitDriftAllowed || (!centeredGap && !result.seedFound)))) {
                        previewPoint = usable ? aim : cv::Point2f(vehiclePoint.x + offset * 0.44f, vehiclePoint.y - 160.f);
                        pp = control::calculatePurePursuit(vehiclePoint, previewPoint,
                                                           config::kMetersPerPixel, config::kWheelBaseMeters);
                        if (pp.valid) {
                            pp.curvature = std::clamp(pp.curvature, -4.8f, 4.8f);
                            pp.steeringDegrees = std::atan(config::kWheelBaseMeters * pp.curvature) * 180.f /
                                                 static_cast<float>(CV_PI);
                            hasPreview = driftRecoveryActive = true;
                            ringEstimated = !usable || (ringState != bird::RingState::None && !exitDriftAllowed);
                            selected = {nullptr, offset < 0.f ? "DRIFT_RECOVER_L" : "DRIFT_RECOVER_R"};
                            selectedCenter = nullptr;
                            if (state != bird::CrossState::None) crossMachine = {};
                        }
                    }
                }
            }
        }
    }
    // 阶段 4b：路障逆透视地平面距离标定 + 三阶贝塞尔黄障绕行规划 + TYPE=1 距离/有效位填充。
    // 赛题规则：红/黄/绿路障均为半径 5 cm 圆形薄件平贴路面，通过 UndistInverseMapW/H 直接换算物理前向距离 (mm)。
    if (options.enableObstacle && !result.obstacles.candidates.empty()) {
        const cv::Point seedImg = result.seedFound
            ? cv::Point((leftX >= 0 && rightX >= 0) ? (leftX + rightX) / 2
                        : (leftX >= 0 ? std::min(result.mask.cols - 1, leftX + 20)
                                      : std::max(0, rightX - 20)),
                        seedY)
            : cv::Point(-1, -1);
        obstacle_nav::calibrateObstacles(result.obstacles, vehiclePoint, selectedCenter, roadHalfWidth,
                                         {}, &result.blueMask, seedImg);
        if (renderObstacles && !result.obstacles.overlay.empty()) {
            for (const auto& d : result.obstacles.candidates) {
                if (!d.distanceValid) continue;
                const cv::Scalar col = d.color == obstacle::Color::Red ? cv::Scalar(0, 0, 255) :
                    d.color == obstacle::Color::Yellow ? cv::Scalar(0, 220, 220) : cv::Scalar(0, 220, 0);
                cv::putText(result.obstacles.overlay,
                            cv::format("%.0fmm%s", d.forwardDistanceMm, d.stable ? "*" : ""),
                            d.bbox.tl() + cv::Point(0, d.bbox.height + 15),
                            cv::FONT_HERSHEY_SIMPLEX, 0.48, col, 1, cv::LINE_AA);
            }
        }
    }
    if (options.enableObstacle && result.obstacles.hasPrimary &&
        result.obstacles.primary.stable && result.obstacles.primary.onTrack &&
        (options.mode != TrackMode::Hsv || result.seedFound || selectedCenter != nullptr)) {
        const auto& target = result.obstacles.primary;
        const auto color = target.color == obstacle::Color::Green ? vision_link::Element::GreenObstacle :
            target.color == obstacle::Color::Yellow ? vision_link::Element::YellowObstacle :
            target.color == obstacle::Color::Red ? vision_link::Element::RedObstacle : vision_link::Element::None;
        result.wireObservation.element = color;
        result.wireObservation.confidence = vision_link::confidencePermille(target.confidence);
        result.wireObservation.tagId = 255;
        if (target.distanceValid) {
            float wireDistMm = target.forwardDistanceMm;
            // 黄障仍在弯道侧方（相对车头中轴横向偏离 > 170 mm，尚未转正进黄障直道）时，
            // 上报远距预减速距离 (>= 850 mm) 让 F407 提前压稳速度转正，待车头对准黄障直道后再上报真实近距触发定角度右绕！
            if (target.color == obstacle::Color::Yellow &&
                std::abs(target.lateralOffsetMm) > 170.f) {
                wireDistMm = std::max(wireDistMm, 850.f);
            }
            result.wireObservation.distanceMm = static_cast<std::uint16_t>(
                std::clamp(std::lround(wireDistMm), 0l, 65535l));
            result.wireObservation.validMask |= vision_link::DistanceValid;
        } else {
            result.wireObservation.distanceMm = 0;
            result.wireObservation.validMask &= static_cast<std::uint16_t>(~vision_link::DistanceValid);
        }
        // 黄色路障：构造三阶贝塞尔绕障车道；默认只叠加显示并保持直道航向供 F407 按距离绕障，
        // 若显式启用 --yellow-bezier-steer 则提交到赛道 Frenet (s, l(s)) 虚拟绕障车道，
        // 实时贴合当帧可见真实赛道法向，无陀螺也零航向漂移、黄障滚出底部视野也不消失！
        if (target.color == obstacle::Color::Yellow &&
            ringState == bird::RingState::None && state == bird::CrossState::None && gapFree) {
            obstacle_nav::YellowBypassConfig yCfg;
            if (options.ringSpeedMps > 1.0f) {
                // 补偿高速（1.3~2.0 m/s）下图像+串口+舵机综合相位滞后，提前外切维持大安全裕量。
                yCfg.clearFrontM = std::min(0.19f, yCfg.clearFrontM + (options.ringSpeedMps - 1.0f) * 0.11f);
                yCfg.triggerMaxMm = std::min(1100.f, yCfg.triggerMaxMm + (options.ringSpeedMps - 1.0f) * 150.f);
            }
            if (options.yellowBezierSteer) {
                // 仅在真正执行了路障检测的帧（!result.obstaclesStale）刷新实测距离锚点，
                // 避免 --obstacle-every 2 的跳帧帧误把旧距离当成新测距。
                if (!result.obstaclesStale) {
                    frenetYellowBypass.commitOrSync(target, selectedCenter, now, yCfg,
                                                    &result.mask, &result.blueMask, roadHalfWidth);
                }
            } else {
                result.yellowBypass = obstacle_nav::planYellowBypass(
                    target, vehiclePoint, selectedCenter, yCfg,
                    &result.mask, &result.blueMask, roadHalfWidth);
            }
        }
    }
    if (options.enableObstacle && options.yellowBezierSteer &&
        frenetYellowBypass.active() && !result.obstaclesStale &&
        ringState == bird::RingState::None && gapFree &&
        result.obstacles.hasPrimary && !result.obstacles.primary.stable &&
        result.obstacles.primary.color == obstacle::Color::Yellow &&
        result.obstacles.primary.distanceValid && result.obstacles.primary.onTrack) {
        obstacle_nav::YellowBypassConfig yCfg;
        if (options.ringSpeedMps > 1.0f) {
            yCfg.clearFrontM = std::min(0.19f, yCfg.clearFrontM + (options.ringSpeedMps - 1.0f) * 0.11f);
            yCfg.triggerMaxMm = std::min(1100.f, yCfg.triggerMaxMm + (options.ringSpeedMps - 1.0f) * 150.f);
        }
        frenetYellowBypass.commitOrSync(result.obstacles.primary, selectedCenter, now, yCfg,
                                        &result.mask, &result.blueMask, roadHalfWidth);
    }
    // 仅当显式开启 --yellow-bezier-steer 时，由赛道系 Frenet (s, l(s)) 虚拟绕障车道驱动 Pure Pursuit。
    // 重要：一旦记住黄色障碍坐标，全程锁定绕障紫线直到物理清尾越过障碍（sCarM_ >= sEndM_），
    // 不因短暂看不到黄障、切双边线、十字误闪或短时滑行超时而把紫线打回原始中线！
    bool yellowBypassActive = false;
    if (options.yellowBezierSteer &&
        ringState == bird::RingState::None && gapFree &&
        frenetYellowBypass.active()) {
        const bool yellowVisibleNow = result.obstacles.hasPrimary &&
            result.obstacles.primary.onTrack &&
            result.obstacles.primary.color == obstacle::Color::Yellow &&
            (result.obstacles.primary.stable || result.obstacles.primary.distanceValid);
        const float yellowLookahead = std::min(lookahead, 145.f);
        auto applyYellowCurve = [&](const std::vector<cv::Point2f>& curve, int sideVal, bool isCoast) -> bool {
            cv::Point2f bezTarget;
            bool gotTarget = findEuclideanPreviewPoint(curve, vehiclePoint, bezTarget, yellowLookahead);
            if (!gotTarget) {
                gotTarget = bird::findPreviewPoint(curve, vehiclePoint, bezTarget, yellowLookahead);
            }
            if (!gotTarget) return false;
            auto bezPp = control::calculatePurePursuit(
                vehiclePoint, bezTarget, config::kMetersPerPixel, config::kWheelBaseMeters);
            if (!bezPp.valid) return false;
            if (std::abs(bezPp.curvature) > 4.0f) {
                bezPp.curvature = std::copysign(4.0f, bezPp.curvature);
                bezPp.steeringDegrees = std::atan(config::kWheelBaseMeters * bezPp.curvature) * 180.f /
                                        static_cast<float>(CV_PI);
            }
            pp = bezPp;
            previewPoint = bezTarget;
            hasPreview = true;
            yellowBypassActive = true;
            frenetYellowBypass.setLastCurvature(bezPp.curvature);
            const bool leftBypass = sideVal < 0;
            selected = {&curve,
                        (yellowVisibleNow && !isCoast)
                            ? (leftBypass ? "YELLOW_BEZIER_LEFT" : "YELLOW_BEZIER_RIGHT")
                            : (leftBypass ? "YELLOW_BEZIER_VEDGE_L" : "YELLOW_BEZIER_VEDGE_R")};
            selectedCenter = selected.line;
            return true;
        };
        // 按“同侧优先→当前中线→对侧备选”依次尝试把记住的黄障坐标投影到当帧可见真实赛道；
        // 全部候选被邻道拦截或丢边时，无缝切到虚拟边线 SE(2) 与记忆坐标兜底，绝不让补线突然消失！
        const std::array<const std::vector<cv::Point2f>*, 3> roadCands = (frenetYellowBypass.side() < 0)
            ? std::array<const std::vector<cv::Point2f>*, 3>{&centerL, selectedCenter, &centerR}
            : std::array<const std::vector<cv::Point2f>*, 3>{&centerR, selectedCenter, &centerL};
        bool projected = false;
        for (const auto* cand : roadCands) {
            if (cand == nullptr || cand->size() < 6) continue;
            if (frenetYellowBypass.stepAndProject(cand, vehiclePoint, options.ringSpeedMps, options.frameDtSec,
                                                  roadHalfWidth, now, result.yellowBypass,
                                                  options.ringSpeedKnown, yellowVisibleNow)) {
                projected = true;
                break;
            }
        }
        if (projected && result.yellowBypass.valid &&
            applyYellowCurve(result.yellowBypass.bypassCenter, result.yellowBypass.bypassSide, false)) {
            virtualYellowTrack.observeMeasured(virtual_edge::Kind::YellowBypass,
                result.yellowBypass.bypassSide,
                result.yellowBypass.leftVirtualEdge, result.yellowBypass.rightVirtualEdge,
                result.yellowBypass.bypassCenter, result.yellowBypass.obstacleBird, {},
                pp.curvature, now, 1);
            if (!yellowVisibleNow) {
                result.virtualEdge = {virtual_edge::Kind::YellowBypass, virtual_edge::Phase::Tracking,
                                      result.yellowBypass.bypassSide, frenetYellowBypass.sCarM(), 0.f, 0};
            }
        } else if (frenetYellowBypass.active() && virtualYellowTrack.active() &&
                   virtualYellowTrack.stepCoast(virtual_edge::Kind::YellowBypass, 0,
                                                vehiclePoint, options.ringSpeedMps, options.frameDtSec,
                                                2500.f, 3.0f, true, {}, {}, roadHalfWidth,
                                                nullptr, nullptr, now, options.ringSpeedKnown)) {
            const float effV = options.ringSpeedKnown
                ? std::max(0.f, std::isfinite(options.ringSpeedMps) ? options.ringSpeedMps : 0.f)
                : ((std::isfinite(options.ringSpeedMps) && options.ringSpeedMps > 0.05f) ? options.ringSpeedMps : 0.40f);
            const float effDt = (options.frameDtSec > 0.f) ? options.frameDtSec : 0.017f;
            frenetYellowBypass.advanceBlind(effV * effDt, now,
                &virtualYellowTrack.center(), &virtualYellowTrack.left(), &virtualYellowTrack.right(),
                &vehiclePoint);
            if (frenetYellowBypass.active()) {
                result.yellowBypass.valid = true;
                result.yellowBypass.bypassSide = virtualYellowTrack.side();
                result.yellowBypass.obstacleBird = frenetYellowBypass.rememberedObsBird();
                result.yellowBypass.obstacleForwardMm = frenetYellowBypass.obsRemainM() * 1000.f;
                result.yellowBypass.leftVirtualEdge = virtualYellowTrack.left();
                result.yellowBypass.rightVirtualEdge = virtualYellowTrack.right();
                result.yellowBypass.bypassCenter = virtualYellowTrack.center();
                if (applyYellowCurve(virtualYellowTrack.center(), virtualYellowTrack.side(), true)) {
                    virtualYellowTrack.setCurvature(pp.curvature);
                    result.virtualEdge = virtualYellowTrack.snapshot();
                }
            }
        } else if (frenetYellowBypass.active() &&
                   frenetYellowBypass.stepMemoryFallback(vehiclePoint, options.ringSpeedMps, options.frameDtSec,
                                                         roadHalfWidth, now, result.yellowBypass,
                                                         options.ringSpeedKnown)) {
            if (applyYellowCurve(result.yellowBypass.bypassCenter, result.yellowBypass.bypassSide, true)) {
                result.virtualEdge = {virtual_edge::Kind::YellowBypass, virtual_edge::Phase::Tracking,
                                      result.yellowBypass.bypassSide, frenetYellowBypass.sCarM(), 0.f, 0};
            }
        }
        frenetYellowBypass.endFrame();
    } else if (!options.yellowBezierSteer) {
        if (virtualYellowTrack.active()) virtualYellowTrack.reset();
        if (frenetYellowBypass.active()) frenetYellowBypass.reset();
    }
    if (options.enableZebra && options.mode == TrackMode::Hsv &&
        ringState == bird::RingState::None && state == bird::CrossState::None && gapFree) {
        result.zebra = zebraStabilizer.update(
            zebra::detectFrame(img, sharedHsv, result.blueMask, vehiclePoint), stateDt);
        if (result.zebra.confirmed && result.wireObservation.element == vision_link::Element::None) {
            result.wireObservation.element = vision_link::Element::FinishCandidate;
            result.wireObservation.confidence = vision_link::confidencePermille(result.zebra.confidence);
            /* tag_id 与圈数无关：斑马线事件不使用 tag_id，保持 255。 */
            result.wireObservation.tagId = 255;
            /* 控制端用“远边距离 + 车尾 + 余量”判定车体完全越过。
             * 远边不可测时回退到“近边 + 标定斑马线带宽”。 */
            if (result.zebra.farDistanceValid || result.zebra.distanceValid) {
                const float farMm = result.zebra.farDistanceValid
                    ? result.zebra.farDistanceMm
                    : result.zebra.forwardDistanceMm + zebra::Config{}.bandDepthMm;
                result.wireObservation.distanceMm = static_cast<std::uint16_t>(
                    std::clamp(std::lround(farMm), 0l, 65535l));
                result.wireObservation.validMask |= vision_link::DistanceValid;
            }
        }
    }
    if (options.obstacleTaskInputProvided && options.lap >= 1) {
        obstacle_task::Input taskInput;
        taskInput.lap = options.lap;
        taskInput.ackEventId = options.obstacleAckEventId;
        taskInput.ack = options.obstacleAck;
        for (const auto& candidate : result.obstacles.candidates) {
            if (candidate.stable && candidate.onTrack) taskInput.targets.push_back(candidate);
        }
        result.obstacleEvent = obstacleTaskMachine.update(taskInput);
    } else {
        result.obstacleEvent = obstacleTaskMachine.current();
    }

    const float previewAngle = hasPreview ? bird::calculatePreviewAngle(vehiclePoint, previewPoint) : 0.f;
    const auto drawColoredCurve = [&](const std::vector<cv::Point2f>& edge, const cv::Scalar& color, int radius = 2) {
        if (edge.empty()) return;
        if (renderBird) bird::drawPoints(birdView, edge, color);
        if (renderMaze) {
            std::vector<cv::Point> imagePoints;
            bird::transformBirdPointsToImage(edge, imagePoints);
            imgviz::drawPoints(vis, imagePoints, color, radius);
        }
    };
    const auto drawBirdMarker = [&](const cv::Point2f& pt, const cv::Scalar& color, int r = 6) {
        if (!std::isfinite(pt.x) || !std::isfinite(pt.y)) return;
        if (renderBird && pt.x >= 0 && pt.x < birdView.cols && pt.y >= 0 && pt.y < birdView.rows)
            cv::circle(birdView, cv::Point(cvRound(pt.x), cvRound(pt.y)), r, color, 2);
        if (renderMaze) {
            const cv::Point imgPt = bird::transformBirdPointToImage(pt);
            if (imgPt.x >= 0 && imgPt.x < vis.cols && imgPt.y >= 0 && imgPt.y < vis.rows)
                cv::circle(vis, imgPt, r + 1, color, 2, cv::LINE_AA);
        }
    };
    const auto drawRepairedEdge = [&](const std::vector<cv::Point2f>& edge) {
        drawColoredCurve(edge, cv::Scalar(0, 165, 255), 2);
    };
    // 十字补线同步绘制到 bird 与 maze 双画面，并标记远端实测出口双上拐点（洋红圆圈）。
    if (followingCorner && selectedCenter == &cornerTrack.center() && (renderBird || renderMaze)) {
        drawRepairedEdge(cornerTrack.left());
        drawRepairedEdge(cornerTrack.right());
    }
    if (filled.left && (renderBird || renderMaze)) drawRepairedEdge(fillL);
    if (filled.right && (renderBird || renderMaze)) drawRepairedEdge(fillR);
    if (crossIcar.valid && (renderBird || renderMaze)) {
        drawBirdMarker(crossIcar.upperL, cv::Scalar(255, 0, 255), 6);
        drawBirdMarker(crossIcar.upperR, cv::Scalar(255, 0, 255), 6);
    }
    if (spurroadBridge.valid && usingRingTurn && (renderBird || renderMaze)) {
        drawBirdMarker(spurroadBridge.corner, cv::Scalar(255, 255, 0), 7);
    }
    if (hasEntryFix && approachMemory.confirmed && (renderBird || renderMaze)) {
        drawBirdMarker(approachMemory.turn, cv::Scalar(0, 140, 255), 6);
        if (approachMemory.seen < now)
            drawBirdMarker(approachMemory.rim.farCorner, cv::Scalar(255, 255, 0), 6);
    }
    // 像图4一样把识别到的圆岛轮廓（翠绿）、切点、顶部外环弧线（青绿）及远端外角全部可视化。
    if (activeIsland.valid && (renderBird || renderMaze)) {
        drawColoredCurve(activeIsland.birdArc, cv::Scalar(0, 255, 80), 2);
        drawBirdMarker(activeIsland.tangentPt, cv::Scalar(0, 255, 80), 6);
    }
    if (activeUpperOuter.valid && (renderBird || renderMaze)) {
        drawColoredCurve(activeUpperOuter.birdArc, cv::Scalar(120, 255, 120), 2);
        drawBirdMarker(activeUpperOuter.farCorner, cv::Scalar(0, 255, 255), 6);
    }
    if ((exitBridged || exitHeld) && (renderBird || renderMaze)) {
        drawRepairedEdge(bird::resamplePoints(ringExitMemory.bridge.left, config::kSampleSpacing));
        drawRepairedEdge(bird::resamplePoints(ringExitMemory.bridge.right, config::kSampleSpacing));
    }
    // 赛道系虚拟边线（SE(2) 推进中）以春绿色突出显示，方便现场/图传直观区分“实测边线”与“虚拟持续轨道”。
    if (result.virtualEdge.phase == virtual_edge::Phase::Tracking && (renderBird || renderMaze)) {
        const cv::Scalar vEdgeColor(80, 255, 140);
        if (result.virtualEdge.kind == virtual_edge::Kind::Cross) {
            drawColoredCurve(virtualCrossTrack.left(), vEdgeColor, 2);
            drawColoredCurve(virtualCrossTrack.right(), vEdgeColor, 2);
        } else if (result.virtualEdge.kind == virtual_edge::Kind::RingIn) {
            drawColoredCurve(virtualRingInTrack.left(), vEdgeColor, 2);
            drawColoredCurve(virtualRingInTrack.right(), vEdgeColor, 2);
            drawColoredCurve(virtualRingInTrack.center(), cv::Scalar(180, 255, 80), 2);
        } else if (result.virtualEdge.kind == virtual_edge::Kind::RingOut) {
            drawColoredCurve(virtualRingOutTrack.left(), vEdgeColor, 2);
            drawColoredCurve(virtualRingOutTrack.right(), vEdgeColor, 2);
            drawColoredCurve(virtualRingOutTrack.center(), cv::Scalar(180, 255, 80), 2);
        } else if (result.virtualEdge.kind == virtual_edge::Kind::YellowBypass) {
            drawColoredCurve(virtualYellowTrack.center(), vEdgeColor, 2);
        }
    }
    // 严格单源双边可视化（第 4 节）：实测双边橙色 (0,180,255)，虚拟双边春绿 (80,255,140)，唯一中线品红/白，预瞄点黄圆。
    if (islandRunningRoute.valid() && selectedCenter == &islandRunningRoute.center && (renderBird || renderMaze)) {
        drawRepairedEdge(islandRunningRoute.left);
        drawRepairedEdge(islandRunningRoute.right);
    }
    if (selectedCenter == &forcedExitSeal.center && !forcedExitSeal.edge.empty() && (renderBird || renderMaze)) {
        drawRepairedEdge(forcedExitSeal.edge);
    }
    if (selectedCenter == &recalledEntry.center && (renderBird || renderMaze)) {
        drawRepairedEdge(recalledEntry.edge);
        drawRepairedEdge(recalledEntry.innerEdge);
    } else if (usingRingTurn) {
        drawRepairedEdge(ringTurn.edge);
        if (spurroadBridge.valid && !spurroadBridge.innerEdge.empty() && selectedCenter == &ringTurn.center && (renderBird || renderMaze)) {
            drawRepairedEdge(spurroadBridge.innerEdge);
        }
    }
    else if (ringEstimated && !exitHeld && !exitVirtualTracked &&
             result.virtualEdge.kind != virtual_edge::Kind::RingIn)
        drawRepairedEdge(ringInContinuity.lastBridge());
    if (approachingRing && (renderBird || renderMaze)) {
        if (selectedCenter == &mouthSeal.center && !mouthSeal.edge.empty()) {
            drawRepairedEdge(mouthSeal.edge);
        } else if (selectedCenter == &forcedApproachSeal.center && !forcedApproachSeal.edge.empty()) {
            drawRepairedEdge(forcedApproachSeal.edge);
        } else if (selectedCenter == &islandGuide.center && islandGuide.valid) {
            if (!islandGuide.sealEdge.empty()) drawRepairedEdge(islandGuide.sealEdge);
            drawRepairedEdge(islandGuide.outerEdge);
        }
    }
    // 路障鸟瞰位置（半径 5 cm ≈ 21 px）与黄色路障虚拟绕障车道可视化：
    // 仅当 yellowBypassActive==true（即紫线 selectedCenter 真正跟随绕障轨道）时才绘制春绿色虚拟车道边界，
    // 且不再额外叠加一条脱节的黄色虚线（紫线本身就是激活的绕障中线！）；未开 --yellow-bezier-steer 时只标黄框测距，不画假轨迹。
    if (options.enableObstacle && (renderBird || renderMaze)) {
        constexpr int kDiscRadiusPx = 21; // 5 cm / 2.34375 mm/px
        for (const auto& d : result.obstacles.candidates) {
            if (!d.distanceValid) continue;
            const cv::Scalar col = d.color == obstacle::Color::Red ? cv::Scalar(40, 40, 255) :
                d.color == obstacle::Color::Yellow ? cv::Scalar(0, 230, 255) : cv::Scalar(40, 230, 40);
            if (renderBird && d.birdCenter.x >= 0 && d.birdCenter.x < birdView.cols &&
                d.birdCenter.y >= 0 && d.birdCenter.y < birdView.rows) {
                const cv::Point cPt(cvRound(d.birdCenter.x), cvRound(d.birdCenter.y));
                cv::circle(birdView, cPt, kDiscRadiusPx, col, d.stable ? 2 : 1, cv::LINE_AA);
                cv::putText(birdView, cv::format("%s %.0fmm", obstacle::colorName(d.color), d.forwardDistanceMm),
                            cPt + cv::Point(kDiscRadiusPx + 4, 4),
                            cv::FONT_HERSHEY_SIMPLEX, 0.45, col, 1, cv::LINE_AA);
            }
            if (renderMaze) {
                cv::rectangle(vis, d.bbox, col, d.stable ? 2 : 1, cv::LINE_AA);
                cv::putText(vis, cv::format("%s %.0fmm", obstacle::colorName(d.color), d.forwardDistanceMm),
                            d.bbox.tl() + cv::Point(0, -6),
                            cv::FONT_HERSHEY_SIMPLEX, 0.5, col, 2, cv::LINE_AA);
            }
        }
        if (yellowBypassActive && result.yellowBypass.valid) {
            if (!result.yellowBypass.leftVirtualEdge.empty())
                drawColoredCurve(result.yellowBypass.leftVirtualEdge, cv::Scalar(80, 255, 140), 2);
            if (!result.yellowBypass.rightVirtualEdge.empty())
                drawColoredCurve(result.yellowBypass.rightVirtualEdge, cv::Scalar(80, 255, 140), 2);
            // 始终把记住的黄色障碍坐标画在鸟瞰与原图上（即使镜头已看不到黄障），便于实车验证坐标记忆。
            if (frenetYellowBypass.hasRememberedObs()) {
                const cv::Point2f memBird = frenetYellowBypass.rememberedObsBird();
                const float remainMm = frenetYellowBypass.obsRemainM() * 1000.f;
                const std::string memTxt = remainMm > 0.f
                    ? cv::format("MEM YEL %.0fmm", remainMm)
                    : "MEM YEL PASS";
                const cv::Scalar memCol(0, 195, 255);
                if (renderBird && memBird.x >= 0.f && memBird.x < birdView.cols &&
                    memBird.y >= 0.f && memBird.y < birdView.rows) {
                    const cv::Point cPt(cvRound(memBird.x), cvRound(memBird.y));
                    cv::circle(birdView, cPt, kDiscRadiusPx, memCol, 2, cv::LINE_AA);
                    cv::circle(birdView, cPt, 6, cv::Scalar(0, 255, 255), cv::FILLED);
                    cv::putText(birdView, memTxt, cPt + cv::Point(kDiscRadiusPx + 4, -8),
                                cv::FONT_HERSHEY_SIMPLEX, 0.45, memCol, 1, cv::LINE_AA);
                }
                if (renderMaze) {
                    const cv::Point imgPt = bird::transformBirdPointToImage(memBird);
                    if (imgPt.x >= 0 && imgPt.x < vis.cols && imgPt.y >= 0 && imgPt.y < vis.rows) {
                        cv::circle(vis, imgPt, 14, memCol, 2, cv::LINE_AA);
                        cv::circle(vis, imgPt, 4, cv::Scalar(0, 255, 255), cv::FILLED);
                        cv::putText(vis, memTxt, imgPt + cv::Point(16, -6),
                                    cv::FONT_HERSHEY_SIMPLEX, 0.48, memCol, 2, cv::LINE_AA);
                    }
                }
            }
        }
    }
    // 阶段 5：把左右推算中线、选用中线、预瞄点和状态画在鸟瞰图上，
    // 并把当前帧结果封装返回给离线日志或上层调用者。
    if (renderBird) {
    // 单边调试线用青色边线 + 品红中线，和正式选中的白色中线区分开；黄障绕行激活时隐藏以免干扰视线。
    if (!yellowBypassActive) {
        bird::drawPoints(birdView, debugSample, cv::Scalar(0, 255, 255));
        bird::drawPoints(birdView, debugCenter, cv::Scalar(255, 0, 255));
        if (result.singleEdge && selectedCenter != nullptr)
            bird::drawPoints(birdView, *selectedCenter, cv::Scalar(255, 0, 255));
        if (hasDebugPreview)
            cv::circle(birdView, cv::Point(cvRound(debugPreview.x), cvRound(debugPreview.y)),
                       6, cv::Scalar(0, 255, 255), cv::FILLED);
    }
    debug_draw::drawCenterLines(birdView,centerL,centerR);
    if (selectedCenter != nullptr) {
        bird::drawPoints(birdView, *selectedCenter,cv::Scalar(255, 255, 255));
    }
    debug_draw::drawPreview(birdView,hasPreview,vehiclePoint,previewPoint,previewAngle);

    debug_draw::drawCross(birdView,crossSignal,
    leftCorner,rightCorner);

    debug_draw::drawState(birdView,state);
    debug_draw::drawRingState(birdView, ringState);
    }
    // 曲率上报：普通赛道默认发布；环岛/十字等元素阶段默认**不**发布（保守策略），
    // 现场要测元素曲率时用 --publish-elements 手动打开。断路盲走期间一律不发布。
    // 单边帧沿用 estimated(bit4) 语义，仍需 --single-edge-send 才真正上线。
    const bool ordinaryTrack = state == bird::CrossState::None && !anyCrossSignal && !crossFilled &&
        ringState == bird::RingState::None && !leftRingBegin && !rightRingBegin &&
        result.gap.phase == task::GapPhase::Disabled;
    const bool elementRoute = state != bird::CrossState::None || anyCrossSignal || crossFilled ||
        ringState != bird::RingState::None || leftRingBegin || rightRingBegin;
    const bool publishRoute = result.gap.phase == task::GapPhase::Disabled &&
        (ordinaryTrack || driftRecoveryActive || (options.curvature.publishElements && elementRoute));
    // 单边帧默认按估计值(bit4)发送；--single-edge-trusted 时改按实测语义发送。
    // 重要：当 yellowBypassActive==true 时，即便车体深入赛道外蓝区导致双白边短暂出画（seedFound=false），
    // 仍以鸟瞰系摄像头外虚拟轨道的实测曲率继续发车，并屏蔽断路 Gap 误报！
    // 冷启动（近期从未正常循线）下触发的 DRIFT_RECOVER 强制带 bit4 估计位，绝不骗过 F407 发车 READY 安全检查；
    // 跑起来后 1.5s 内甩尾漂出则保持全速实测回正救车。
    const bool estimated = ringEstimated ||
        (result.singleEdge && !options.singleEdgeTrusted && !yellowBypassActive) ||
        (driftRecoveryActive && framesSinceMeasuredTrack > 300);
    axle_frenet::Pose axlePose;
    /* 近端预瞄点处的道路几何曲率（bit5）：
     *   沿选中中线从车辆最近点向前走 speedLookPx（与 F407 速度预览距离一致），取该处中线的 Menger
     *   曲率（右正）。它与 bit2 转向曲率不同：不含车辆横向偏差的 2·e_y/L²
     *   纠偏项，车贴边直道不会误报弯道；又保留了近端预瞄的前瞻量，能在
     *   车轴进弯前触发 F407 的预瞄/入弯前减速，不会等车轴压进弯里才刹车。 */
    float previewRoadK = 0.f;
    bool previewRoadKOk = false;
    if (selectedCenter != nullptr && selectedCenter->size() >= 13) {
        std::size_t nearIdx = 0;
        float bestSq = std::numeric_limits<float>::max();
        for (std::size_t i = 0; i < selectedCenter->size(); ++i) {
            const cv::Point2f d = (*selectedCenter)[i] - vehiclePoint;
            const float d2 = d.dot(d);
            if (d2 < bestSq) { bestSq = d2; nearIdx = i; }
        }
        float acc = 0.f;
        std::size_t idx = nearIdx;
        while (idx + 1 < selectedCenter->size() && acc < speedLookPx) {
            acc += static_cast<float>(cv::norm((*selectedCenter)[idx + 1] - (*selectedCenter)[idx]));
            ++idx;
        }
        constexpr std::size_t kPreviewStride = 6;
        const std::size_t maxStart = selectedCenter->size() - 1 - 2 * kPreviewStride;
        std::size_t startIdx = (idx > kPreviewStride) ? idx - kPreviewStride : 0;
        if (startIdx > maxStart) startIdx = maxStart;
        bool ok = false;
        const float kPx = bird::estimateSignedPathCurvaturePx(
            *selectedCenter, startIdx, kPreviewStride, 10, &ok);
        if (ok && std::isfinite(kPx) && config::kMetersPerPixel > 0.f) {
            previewRoadK = kPx / config::kMetersPerPixel;
            previewRoadKOk = true;
        }
    }
    if (selectedCenter != nullptr && selectedCenter->size() >= 4) {
        axlePose = bird::calculateAxleProjectedPose(*selectedCenter, vehiclePoint, config::kMetersPerPixel);
        if (axlePose.valid) {
            result.roadPose.valid = true;
            result.roadPose.lateralMeters = axlePose.lateralMeters;
            result.roadPose.headingRad = axlePose.headingRad;
            result.trackCurvatureInvM = previewRoadKOk ? previewRoadK : axlePose.curvatureInvM;
            result.trackCurvatureValid = true;
        } else if (previewRoadKOk) {
            result.roadPose = bird::calculateRoadPoseError(*selectedCenter, vehiclePoint, config::kMetersPerPixel);
            result.trackCurvatureInvM = previewRoadK;
            result.trackCurvatureValid = true;
        } else {
            result.roadPose = bird::calculateRoadPoseError(*selectedCenter, vehiclePoint, config::kMetersPerPixel);
            bool trackKappaOk = false;
            const float signedTrackKappaPx = bird::estimateSignedPathCurvaturePx(*selectedCenter, 0, 6, 20, &trackKappaOk);
            if (trackKappaOk && config::kMetersPerPixel > 0.f) {
                const float invM = signedTrackKappaPx / config::kMetersPerPixel;
                // Smoking Gun #1 防御：拦截异常大曲率回钩（如 -15.54 /m）及与合法 PP 剧烈背离的野值。
                const bool saneKappa = std::isfinite(invM) && std::abs(invM) <= 6.5f &&
                    (!pp.valid || std::abs(invM - pp.curvature) <= 4.5f);
                if (saneKappa) {
                    result.trackCurvatureInvM = invM;
                    result.trackCurvatureValid = true;
                }
            }
        }
    }
    result.ppCurvatureRaw = pp.valid ? pp.curvature : 0.f;
    // Step 2：启用 10 步盲区记忆约束 LTV-MPC（含执行器滞后前瞻与内岛走廊硬约束）。
    // 当 MPC 产出有效最优曲率时，覆盖 pp.curvature 并经 TYPE=1 直接发给 F407 200Hz 陀螺+航向锁执行；
    // 若丢失中线或关闭 --no-mpc，则自动清空 MPC 历史并无缝回退 Step 1 后轴反推 LQR。
    if (options.enableMpc && selectedCenter != nullptr && selectedCenter->size() >= 6 &&
        axlePose.valid && !yellowBypassActive && !driftRecoveryActive && !ringEstimated) {
        const float mpcSpeedMps = options.ringSpeedKnown
            ? std::clamp(options.ringSpeedMps, 0.35f, 3.0f)
            : 1.0f;
        /* 环岛专用的 3.6 /m 曲率上限与 6 cm 内岛走廊只用于真正的环岛状态。
         * followingCorner 是普通急弯（直角/发卡）的虚拟边线跟踪，把它也当环岛
         * 会把 MPC 输出压到 ≤3.6 /m：真实曲率 4~6 /m 的弯道只能转出 60~90%，
         * 车头逐渐外抛、丢线后才进入 DRIFT_RECOVER。普通弯改用 19.5 /m 上限
         * 和 ±0.14 m 正常走廊，急弯曲率由 PP/虚拟边线前馈给出。 */
        const bool inRingMpc = ringState != bird::RingState::None;
        const float turnSign = followingCorner ? static_cast<float>(cornerTrack.side()) :
            (ringState == bird::RingState::LeftIn ? -1.f : 1.f);
        const bool measuredEntry = (followingCorner || (inRingMpc && enteringRing &&
            (usingRingTurn || measuredEntryArc))) && pp.valid &&
            turnSign * pp.curvature >= 0.65f && !result.singleEdge &&
            (!result.virtualEdge.active() || followingCorner) && ringCornerMemory.missedFrames == 0;
        mpc::Config mpcCfg = options.mpcConfig;
        {
            /* 缓弯（0.50≤|κ|<1.20）采用上游库较柔和的 MPC 权重：横向/航向权重更低、
             * 角速度增量更平滑，车头更稳地平行中线、车身保持在车道中心；
             * 直道与急弯/环岛仍用当前更硬的权重。 */
            const float curveK = std::abs(normalMidCurveK);
            if (!inRingMpc && curveK >= config::kCurveBandGentleMinInvM &&
                curveK < config::kCurveBandSharpMinInvM) {
                mpcCfg.qLateral = 140.0f;
                mpcCfg.qHeading = 15.0f;
                mpcCfg.rYawRate = 0.70f;
                mpcCfg.rDeltaU = 0.50f;
            }
        }
        const auto mpcRes = ltvMpc.solveFromCenterline(
            *selectedCenter, vehiclePoint.x, vehiclePoint.y, config::kMetersPerPixel,
            axlePose, mpcSpeedMps, inRingMpc, mpcCfg, stateDt,
            measuredEntry ? -pp.curvature : 0.f);
        if (mpcRes.valid) {
            const float kCap = inRingMpc ? options.mpcConfig.ringMaxCurvature : 19.5f;
            const float candK = std::clamp(mpcRes.curvatureRightPos, -kCap, kCap);
            // 防底部畸变/盲区记忆/内岛走廊误压：
            // 1) IN/RUNNING 中允许 MPC 轻度外推防内切（mpcInward 到 -1.5），只拒绝把强入环转弯压扁或反打飞轨（< -1.8）；
            // 2) OUT/END 阶段若 MPC 与实测出环 PP 剧烈背离（>1.8 1/m，例如从 EXIT_VEDGE 切回 END 时的旧记忆残差），立即回退并重置 MPC！
            const float ppInward = static_cast<float>(ringTurnDir) * pp.curvature;
            const float mpcInward = static_cast<float>(ringTurnDir) * candK;
            const bool mpcContradictsRing = pp.valid &&
                (((enteringRing || runningRing) &&
                  ((ppInward >= 0.65f && mpcInward < (enteringRing ? std::max(0.25f, 0.35f * ppInward) : 0.05f)) ||
                   (ppInward >= 0.25f && mpcInward < -1.8f))) ||
                 ((leftOut || rightOut || endingRing || approachingRing || straightApproach ||
                   departedRingSide != 0) && std::abs(candK - pp.curvature) > 1.8f));
            if (mpcContradictsRing) {
                ltvMpc.reset();
            } else {
                pp.curvature = candK;
                pp.steeringDegrees = std::atan(config::kWheelBaseMeters * pp.curvature) * 180.f /
                                     static_cast<float>(CV_PI);
                pp.targetDistance = std::max(pp.targetDistance, 0.25f);
                pp.valid = true;
                hasPreview = true;
                result.mpcActive = true;
                result.mpcCorridorClamped = mpcRes.corridorActive;
            }
        }
    } else if (!options.enableMpc || selectedCenter == nullptr || !result.seedFound || ringEstimated) {
        ltvMpc.reset();
    }
    if (renderBird) {
        const bool ppCalibrated = config::kMetersPerPixel > 0.f && config::kWheelBaseMeters > 0.f;
        debug_draw::drawPurePursuit(birdView, pp, hasPreview, ppCalibrated);
    }
    lastRingTurnKappa = pp.valid ? pp.curvature : 0.f;
    if (followingCorner && pp.valid && !yellowBypassActive && !driftRecoveryActive)
        cornerTrack.setCurvature(pp.curvature);
    const bool leftArc = ringState == bird::RingState::LeftIn || ringState == bird::RingState::LeftRunning;
    const bool rightArc = ringState == bird::RingState::RightIn || ringState == bird::RingState::RightRunning;
    if ((!leftArc && !rightArc) || !gapFree || yellowBypassActive || driftRecoveryActive) {
        virtualRingInTrack.reset();
    } else if (!ringEstimated && pp.valid && result.seedFound && selectedCenter) {
        ringInContinuity.rememberAppliedCommand(pp);
        const int side = leftArc ? -1 : +1;
        if (side * pp.curvature >= 0.35f && selectedCenter->size() >= 12 &&
            selectedCenter != &extCenterBuffer &&
            ring_geo::isPathCollisionFree(result.mask, *selectedCenter, activeIsland, roadHalfWidth)) {
            const auto l = bird::offsetToCenter(*selectedCenter, roadHalfWidth, -1);
            const auto r = bird::offsetToCenter(*selectedCenter, roadHalfWidth, +1);
            virtualRingInTrack.observeMeasured(virtual_edge::Kind::RingIn, side, l, r, *selectedCenter,
                                               {}, {}, pp.curvature, now);
            if (activeIsland.valid) {
                virtualRingInTrack.setIslandEstimate(activeIsland.center, activeIsland.radius);
            }
        } else {
            virtualRingInTrack.reset();
        }
    } else if (!result.seedFound && ringEstimated && pp.valid && ringStepMotionValid &&
               virtualRingInTrack.active()) {
        // 全丢时控制只使用短时盲区预算(160ms/0.20m)。用实测增量同步移动缓存，不伪造默认速度。
        if (!virtualRingInTrack.stepMeasuredRing(virtual_edge::Kind::RingIn, leftArc ? -1 : 1,
                vehiclePoint, ringStepDsM, ringStepDYawRightRad, ringStepMotionValid,
                160.f, 0.20f, cv::Mat(), cv::Mat(), activeIsland, roadHalfWidth,
                nullptr, nullptr, now)) {
            virtualRingInTrack.reset();
        }
    } else if (result.virtualEdge.kind == virtual_edge::Kind::RingIn) {
        virtualRingInTrack.setCurvature(pp.curvature);
    } else {
        virtualRingInTrack.reset();
    }
    /* 黑胶带/接缝会让近端边线跳变，PP 曲率出现远大于真实弯道的尖峰（如直角弯 12.8 /m）。
     * 但轴投影 k_track 是“驱动轴处”的局部曲率，PP 是“预瞄点处”的曲率，入弯瞬间两者本来
     * 就不同：车轴还在直道（k_track≈0）而预瞄点已进入弯道（PP 可以到 3~6 /m）。
     * 旧逻辑只要 PP 比 k_track 大 3 /m 就直接改用 k_track，会把合法的入弯指令清零/压扁，
     * 表现为入弯迟钝、转弯角度不足、环岛入口转向响应窗口内转不够而锁故障骤停；
     * 单边受信帧 (--single-edge-trusted) 同样会被压扁而更容易丢线。
     * 现在只在“车轴本身已确认在弯里、方向一致、且 PP 离谱地大”时做限幅而非替换：
     * 保留转向方向与一定入弯前馈，只削掉不可能实现的尖峰。直道上的胶带毛刺交给
     * 中线中值滤波与 6 点切向跨度处理。 */
    control::PurePursuitResult wirePp = pp;
    if (publishRoute && !estimated && result.trackCurvatureValid &&
        std::isfinite(result.trackCurvatureInvM) &&
        std::fabs(result.trackCurvatureInvM) >= 1.0f &&
        pp.curvature * result.trackCurvatureInvM > 0.f &&
        std::fabs(pp.curvature) > std::fabs(result.trackCurvatureInvM) + 6.0f) {
        const float cap = 2.0f * std::fabs(result.trackCurvatureInvM);
        wirePp.curvature = std::copysign(cap, pp.curvature);
        wirePp.steeringDegrees = std::atan(config::kWheelBaseMeters * wirePp.curvature) * 180.f /
                                 static_cast<float>(CV_PI);
    }
    const bool publishedCurvature = vision_link::mapCurvature(
        wirePp, result.seedFound || ringEstimated || crossFarBridged || yellowBypassActive || driftRecoveryActive,
        hasPreview || ringEstimated || yellowBypassActive || driftRecoveryActive, publishRoute,
        options.curvature, result.wireObservation, estimated);
    // Step 2 启用 MPC 时，所有已发布曲率的帧统一关闭 bit0|bit1，防止单帧 MPC 回退时 F407 在 Step 2 与 Step 1 LQR/v_grip 之间来回切态抽搐；
    // bit5（近端预瞄点道路几何曲率）单独继续发布供 F407 速度规划使用；断路对正（publishedCurvature=false）或 --no-mpc 仍照常发 bit0|bit1|bit5。
    vision_link::CurvatureOptions poseMapOpts = options.curvature;
    if (result.mpcActive ||
        (options.enableMpc && (publishedCurvature || enteringRing || runningRing || leftOut || rightOut))) {
        poseMapOpts.publishPose = false;
    }
    vision_link::mapRoadPose(
        result.roadPose.valid, result.roadPose.lateralMeters, result.roadPose.headingRad,
        result.trackCurvatureInvM, result.trackCurvatureValid,
        publishedCurvature, estimated, poseMapOpts, result.wireObservation);
    // 第 5 节制动距离计算：BEGIN 阶段用实测速度 v、可达入环速度 u、保守减速度 a>0、P95 延迟 T 与余量 m
    // 计算 d_brake = max(0, (v^2 - u^2)/(2a)) + v*T + m；当到远端转入点沿路距离 <= d_brake 时立即发 Element::Ring 限速，
    // 将提前减速与开始转弯彻底分离；若首次识别已晚于最迟制动点则诚实标记 ringSpeedInfeasible。
    const float vCur = options.ringSpeedKnown ? std::max(0.f, options.ringSpeedMps) : 0.f;
    const float uTarget = std::max(0.20f, options.ringEntryTargetSpeedMps);
    const float aBrake = std::max(0.5f, options.ringConservativeDecelMps2);
    const float dBrake = (vCur > uTarget ? ((vCur * vCur - uTarget * uTarget) / (2.f * aBrake)) : 0.f) +
                         vCur * std::max(0.f, options.ringLatencyP95Sec) +
                         std::max(0.f, options.ringBrakeMarginM);
    float farTurnDistM = -1.f;
    if (approachingRing) {
        if (islandGuide.valid && islandGuide.farTurnDistM >= 0.f) {
            farTurnDistM = islandGuide.farTurnDistM;
        } else if (hasEntryFix && approachMemory.side == (leftApproach ? -1 : 1)) {
            farTurnDistM = std::max(0.f, result.rememberedEntryM);
        } else if (entryBridgePursuit.valid) {
            farTurnDistM = std::max(0.f, (vehiclePoint.y - entryBridgeTarget.y) * config::kMetersPerPixel);
        } else if (sawMouthCorner) {
            farTurnDistM = std::max(0.f, (vehiclePoint.y - mouthCornerBird.y + 1.4f * roadHalfWidth) * config::kMetersPerPixel);
        }
        if (previousRing == bird::RingState::None && farTurnDistM >= 0.f && vCur > uTarget + 0.15f &&
            farTurnDistM + 0.10f < dBrake) {
            result.ringSpeedInfeasible = true;
        }
    }
    result.ringFarTurnDistM = farTurnDistM;
    result.ringBrakeDistM = dBrake;
    const bool brakeNowInBegin = approachingRing && farTurnDistM >= 0.f && farTurnDistM <= dBrake;
    const bool ringApproachReady = approachingRing && pp.valid &&
        (!mouthSeal.center.empty() || islandGuide.valid || !forcedApproachSeal.center.empty() || brakeNowInBegin);
    if (ringState != bird::RingState::None && (ringApproachReady || enteringRing || runningRing || leftOut || rightOut) &&
        result.wireObservation.element == vision_link::Element::None) {
        result.wireObservation.element = vision_link::Element::Ring;
        // 距离为零表示到达入环转向点，不能由 BEGIN、预测曲率或环内弧线启动监测。
        if (brakeNowInBegin && publishedCurvature && !estimated && options.ringSpeedKnown &&
            vCur >= 1.25f && ((islandGuide.valid && islandGuide.farTurnDistM >= 0.f) || hasEntryFix)) {
            result.wireObservation.validMask |= vision_link::DistanceValid;
            result.wireObservation.distanceMm = static_cast<std::uint16_t>(
                std::clamp(std::round(farTurnDistM * 1000.f), 1.f, 65535.f));
            ringMachine.fastEntryCommitted = true;
        } else if (enteringRing && publishedCurvature && !estimated && pp.valid &&
            (leftArc ? -pp.curvature : pp.curvature) >= 0.65f) {
            result.wireObservation.validMask |= vision_link::DistanceValid;
            result.wireObservation.distanceMm = 0;
            if (options.ringSpeedKnown && vCur >= 1.25f) ringMachine.fastEntryCommitted = true;
        }
        if (result.wireObservation.confidence == 0) {
            result.wireObservation.confidence = 1000;
        }
    }
    // 丢线期间保留最近转弯方向，累计有效循迹时间或重新看到双直边后解除。
    const bool straightBanks = result.seedFound && bird::isLongStraight(sampleL) && bird::isLongStraight(sampleR);
    // MPC 正常只传曲率。直道额外传独立的航向位，供断路前保存世界系方向；
    // 不设置横向位，避免触发底盘的第二套位置反馈。
    if (result.mpcActive && options.curvature.publishPose && ordinaryTrack && straightBanks && publishedCurvature && !estimated &&
        !driftRecoveryActive && !yellowBypassActive && !followingCorner &&
        bird::straightApproach(sampleL, sampleR)) {
        const auto tangent = (sampleL[30] - sampleL[4]) + (sampleR[30] - sampleR[4]);
        const float heading = std::atan2(tangent.x, -tangent.y);
        if (std::isfinite(heading) && std::abs(heading) <= 0.22f) {
            result.wireObservation.headingMrad = static_cast<std::int16_t>(std::lround(heading * 1000.f));
            result.wireObservation.validMask |= vision_link::HeadingValid;
        }
    }
    if (result.seedFound && !straightBanks && !driftRecoveryActive && !ringEstimated &&
        ((pp.valid && std::abs(pp.curvature) > 1.0f) ||
         (result.trackCurvatureValid && std::abs(result.trackCurvatureInvM) > 1.0f))) {
        recentTurnSeconds = 0.30f;
        recentTurnDirection = std::copysign(1.f, pp.valid && std::abs(pp.curvature) > 1.0f
                                                ? pp.curvature : result.trackCurvatureInvM);
    } else if (straightBanks) {
        recentTurnSeconds = recentTurnDirection = 0.f;
    } else if (recentTurnSeconds > 0.f && result.seedFound && !driftRecoveryActive) {
        recentTurnSeconds = std::max(0.f, recentTurnSeconds - stateDt);
        if (recentTurnSeconds == 0.f) recentTurnDirection = 0.f;
    }
    if (ordinaryTrack && !yellowBypassActive && options.curvature.enabled && !straightBanks &&
        result.wireObservation.element == vision_link::Element::None &&
        measureGapEnd(result.mask, result.blueMask, vehiclePoint, result.wireObservation)) {
        pp = {};
        result.mpcActive = false;
        hasPreview = false;
        selected = {nullptr, "GAP_APPROACH"};
        selectedCenter = nullptr;
    } else if (ordinaryTrack && !yellowBypassActive && !driftRecoveryActive && !result.seedFound && !result.blueMask.empty()) {
        // 严格直道断路判定：
        // 1) 车前近区整体蓝底 >= 72% 且白道 <= 4%；
        // 2) 左右半区必须对称均被蓝底覆盖（各 >= 65% 蓝、<= 6% 白），排除转弯冲出单侧残留白道；
        // 3) 全图总白道面积 <= 14%，排除偏航甩出赛道但侧方仍有大片白路；
        // 4) 刚从急弯丢线时，即使全蓝也不能立即判成直线断路。
        const int x0 = result.blueMask.cols * 15 / 100;
        const int xMid = result.blueMask.cols / 2;
        const int x1 = result.blueMask.cols * 85 / 100;
        const int y0 = result.blueMask.rows / 2;
        const int hNear = result.blueMask.rows * 45 / 100;
        const cv::Rect nearRoad(x0, y0, x1 - x0, hNear);
        const cv::Rect nearLeft(x0, y0, xMid - x0, hNear);
        const cv::Rect nearRight(xMid, y0, x1 - xMid, hNear);
        const double area = nearRoad.area();
        const double halfAreaL = nearLeft.area();
        const double halfAreaR = nearRight.area();
        const double totalArea = static_cast<double>(result.blueMask.total());
        const double nearBlue = cv::countNonZero(result.blueMask(nearRoad)) / area;
        const double nearWhite = cv::countNonZero(result.mask(nearRoad)) / area;
        const double leftBlue = cv::countNonZero(result.blueMask(nearLeft)) / halfAreaL;
        const double rightBlue = cv::countNonZero(result.blueMask(nearRight)) / halfAreaR;
        const double leftWhite = cv::countNonZero(result.mask(nearLeft)) / halfAreaL;
        const double rightWhite = cv::countNonZero(result.mask(nearRight)) / halfAreaR;
        const double fullWhite = cv::countNonZero(result.mask) / totalArea;
        const bool blueGap = nearBlue >= 0.72 && nearWhite <= 0.04 &&
            leftBlue >= 0.65 && rightBlue >= 0.65 &&
            leftWhite <= 0.06 && rightWhite <= 0.06 &&
            fullWhite <= 0.14;
        if ((pointedRoadEnd || blueGap) && recentTurnSeconds <= 0.f &&
            result.wireObservation.element == vision_link::Element::None) {
            selected = {nullptr, pointedRoadEnd ? "GAP_END_EDGE" : "GAP_BLIND"};
            result.wireObservation = {};
            result.wireObservation.element = vision_link::Element::Gap;
            result.wireObservation.confidence = 900;
        } else if (pointedRoadEnd) {
            selected = {nullptr, "TURN_END_UNCERTAIN"};
        }
    }

    // maze画面叠加选中中线及本帧曲率、十字状态与环岛状态。
    if (renderMaze) {
        // 单边调试：仅在未由黄障绕行接管时叠加，防止在绕障画面里画出一条穿盘的杂散紫色点线。
        if (!yellowBypassActive) {
            imgviz::drawPoints(vis, debugLeft, cv::Scalar(0, 255, 255), 2);
            imgviz::drawPoints(vis, debugRight, cv::Scalar(0, 255, 255), 2);
            if (!debugCenter.empty()) {
                std::vector<cv::Point> debugCenterImage;
                bird::transformBirdPointsToImage(debugCenter, debugCenterImage);
                imgviz::drawPoints(vis, debugCenterImage, cv::Scalar(255, 0, 255), 2);
            }
            if (hasDebugPreview) {
                const auto debugImage = bird::transformBirdPointToImage(debugPreview);
                cv::circle(vis, debugImage, 6, cv::Scalar(0, 255, 255), 2);
            }
        }
        std::vector<cv::Point> selectedCenterImage;
        if (selectedCenter != nullptr) bird::transformBirdPointsToImage(*selectedCenter, selectedCenterImage);
        // 复用 Pure Pursuit 的目标点，反查失败时绘图函数会跳过标记。
        const auto previewImage = hasPreview && pp.valid ? bird::transformBirdPointToImage(previewPoint)
                                                         : cv::Point(-1, -1);
        if (result.zebra.rawDetected && result.zebra.roi.width > 0) {
            const cv::Scalar zCol = result.zebra.confirmed ? cv::Scalar(0, 255, 255) : cv::Scalar(200, 220, 120);
            cv::rectangle(vis, result.zebra.roi, zCol, result.zebra.confirmed ? 2 : 1, cv::LINE_AA);
            cv::putText(vis,
                        cv::format("ZEBRA%s LAP#%d %.0fmm (%d bars)",
                                   result.zebra.confirmed ? " [OK]" : "",
                                   result.zebra.lapCount,
                                   result.zebra.forwardDistanceMm,
                                   result.zebra.maxBarsInRow),
                        cv::Point(std::max(8, result.zebra.roi.x), std::max(24, result.zebra.roi.y - 8)),
                        cv::FONT_HERSHEY_SIMPLEX, 0.55, zCol, 2, cv::LINE_AA);
        }
        debug_draw::drawMazeStatus(vis, state, ringState, pp, hasPreview, selectedCenterImage, previewImage,
                                   &result.wireObservation, selected.side,
                                   result.virtualEdge.phase == virtual_edge::Phase::Tracking
                                       ? cv::format("%s s=%.2fm res=%.1fpx",
                                                    virtual_edge::kindName(result.virtualEdge.kind),
                                                    result.virtualEdge.traveledM,
                                                    result.virtualEdge.lateralResidualPx)
                                       : std::string(),
                                   hasPreview && pp.valid ? (previewPoint - vehiclePoint) : cv::Point2f(0.f, 0.f));
    }
    // 只向当前有订阅的调试窗口发送图像；没有请求时不编码 JPEG。
    // 注：主复合仿真仪表盘由 main.cpp 在叠加 F407 遥测与 6×6 数独后推送到 "maze" / "dashboard" / "hud" / "sim"；
    // 纯 640×480 原视角叠加图仍在 "pov" 窗口可用。
    if (renderMaze && remote.wants("pov")) remote.imshow("pov", vis);
    if (renderBird && remote.wants("bird")) remote.imshow("bird", birdView);
    if (remote.wants("mask") && !result.mask.empty()) remote.imshow("mask", result.mask);
    if (remote.wants("blue") && !result.blueMask.empty()) remote.imshow("blue", result.blueMask);
    if (saveBirdImage && renderBird) cv::imwrite("out_bird.png", birdView);
    // 远端预瞄与物理侧向附着速度建议（供实车 F407 提前制动入弯/过斑马线/绕障）。
    // 采样距离按当前车速自适应覆盖刹车距离 d=(v²-v_c²)/(2a)：
    //   0.6 m/s 目标弯速、4.0 m/s² 保守制动、0.10 m 余量，夹在 0.45~1.35 m；
    //   低速时约 0.45 m（与旧固定前瞻接近），2.8~3.0 m/s 时约 1.0~1.2 m。
    // 两个采样点：近端(0.75d)为主，远端(1.15d)只在同向且更急时采用，避免地平线噪声。
    /* 车轴处真实道路曲率（右正）。pp.curvature 是转向指令，车偏中线时含
     * 2·e_y/L² 纠偏分量；远端曲率必须和真实道路曲率比较，否则直道贴边时
     * 纠偏曲率会被当成“弯道”上报给 F407 触发降速。 */
    const float roadNearK = (result.trackCurvatureValid && std::isfinite(result.trackCurvatureInvM))
        ? result.trackCurvatureInvM
        : ((pp.valid && std::isfinite(pp.curvature)) ? pp.curvature : 0.f);
    float peakK = std::abs(roadNearK);
    float farSignedK = 0.f;
    if (selectedCenter != nullptr && selectedCenter->size() >= 6) {
        const float vNow = options.ringSpeedKnown
            ? std::clamp(options.ringSpeedMps, 0.f, 3.2f) : 0.f;
        const float vPlan = options.speedCmdKnown
            ? std::clamp(options.speedCmdMps, 0.f, 3.2f) : 0.f;
        // 用“实测/规划车速的较大者”估算刹车距离：加速接近弯道时，规划车速
        // 已经很高，远端预瞄必须提前覆盖从规划车速刹到弯速的距离。
        const float vRef = std::max(vNow, vPlan);
        constexpr float vCorner = 0.60f, brakeAssumed = 4.0f, marginM = 0.10f;
        float needM = (vRef > vCorner)
            ? (vRef * vRef - vCorner * vCorner) / (2.f * brakeAssumed) + marginM
            : 0.45f;
        needM = std::clamp(needM, 0.45f, 1.35f);
        /* 远端采样必须真的在普通预瞄之前，否则“远端曲率”比当前预瞄还近，
         * 不可能让 F407 更早刹车（1.77 m/s 时普通预瞄已是 0.60 m，而旧
         * needM=0.45 m 的两点只有 0.34/0.51 m）。以普通预瞄距离为下限，
         * 再向前留 8 cm 余量。 */
        const float normalLookM = std::max(0.20f, speedLookPx * config::kMetersPerPixel);
        const float farStartM = std::max(needM * 0.75f, normalLookM + 0.08f);
        const float sampleM[2] = {farStartM, std::max(needM * 1.15f, farStartM + 0.12f)};
        float kSample[2] = {0.f, 0.f};
        bool okSample[2] = {false, false};
        for (int i = 0; i < 2; ++i) {
            cv::Point2f farPt;
            const float px = std::clamp(sampleM[i] / config::kMetersPerPixel, 160.f, 620.f);
            if (bird::findPreviewPoint(*selectedCenter, vehiclePoint, farPt, px)) {
                /* 取远端采样点附近的中线几何曲率（右正），不用车辆点→远端点的
                 * Pure Pursuit 曲率：后者混入车辆横向偏差的纠偏项，贴边直道
                 * 也会出现 0.5~1.0 /m 的假曲率。 */
                std::size_t farIdx = 0;
                float bestSq = std::numeric_limits<float>::max();
                for (std::size_t j = 0; j < selectedCenter->size(); ++j) {
                    const cv::Point2f d = (*selectedCenter)[j] - farPt;
                    const float d2 = d.dot(d);
                    if (d2 < bestSq) { bestSq = d2; farIdx = j; }
                }
                constexpr std::size_t kFarStride = 6;
                bool okK = false;
                float farK = 0.f;
                if (selectedCenter->size() >= 2 * kFarStride + 1) {
                    std::size_t startIdx = (farIdx > kFarStride) ? farIdx - kFarStride : 0;
                    const std::size_t maxStart = selectedCenter->size() - 1 - 2 * kFarStride;
                    if (startIdx > maxStart) startIdx = maxStart;
                    const float kPx = bird::estimateSignedPathCurvaturePx(
                        *selectedCenter, startIdx, kFarStride, 16, &okK);
                    if (okK && std::isfinite(kPx) && config::kMetersPerPixel > 0.f)
                        farK = kPx / config::kMetersPerPixel;
                }
                if (okK && std::isfinite(farK)) {
                    kSample[i] = farK;
                    okSample[i] = true;
                    peakK = std::max(peakK, std::abs(farK));
                }
            }
        }
        // 远端噪声/回摆防护：两点同向才采用更大者，异向时只信近端。
        if (okSample[0] && okSample[1] && kSample[0] * kSample[1] > 0.f) {
            farSignedK = (std::abs(kSample[1]) > std::abs(kSample[0])) ? kSample[1] : kSample[0];
        } else if (okSample[0]) {
            farSignedK = kSample[0];
        } else if (okSample[1]) {
            farSignedK = kSample[1];
        }
    }
    result.farCurvature = peakK;
    // 远端预瞄曲率上报（TYPE=1 v3，bit6）：只在普通赛道、且远端明显比近端更急时发送。
    // F407 只用它做入弯前提前降速，不参与转向几何，避免提前打角导致切弯。
    {
        /* 远端预瞄也允许在普通急弯 followingCorner 中发送：转弯几何仍用
         * followingCorner 的近预瞄，远端曲率只给 F407 做入弯前降速。
         * 旧逻辑把 followingCorner 排除，急弯里 F407 只能看到 0.25 m 近端，
         * 刹车自然偏晚。环岛 IN/RUNNING 仍不发送（内岛走廊优先）。 */
        const bool farAllowed = !inTightRing &&
            ringState == bird::RingState::None && !leftRingBegin && !rightRingBegin &&
            !yellowBypassActive && !driftRecoveryActive && !result.singleEdge;
        const float nearK = roadNearK;
        if (farAllowed && std::fabs(farSignedK) > std::fabs(nearK) + 0.25f &&
            std::fabs(farSignedK) > 0.50f) {
            const long milli = std::lround(farSignedK * 1000.f);
            result.wireObservation.farCurvatureMilli =
                static_cast<std::int16_t>(std::clamp(milli, -20000L, 20000L));
            result.wireObservation.validMask |= vision_link::FarCurvatureValid;
        } else {
            result.wireObservation.farCurvatureMilli = 0;
            result.wireObservation.validMask &=
                static_cast<std::uint16_t>(~vision_link::FarCurvatureValid);
        }
    }
    // 基于轮胎侧向附着极限 a_y_safe = 4.2 m/s^2 的弯道目标车速：直道 2.50 m/s，R=0.5m 急弯/环岛自动降至 ~1.45 m/s。
    float recV = std::min(2.50f, std::sqrt(4.20f / std::max(0.25f, peakK)));
    if (ringState != bird::RingState::None || leftRingBegin || rightRingBegin) recV = std::min(recV, 1.48f);
    if (yellowBypassActive || (result.obstacles.hasPrimary && result.obstacles.primary.stable &&
                               result.obstacles.primary.color == obstacle::Color::Yellow &&
                               result.obstacles.primary.forwardDistanceMm < 1050.f)) {
        recV = std::min(recV, 1.50f);
    }
    if (driftRecoveryActive || result.singleEdge) {
        recV = std::min(recV, 1.45f);
    }
    result.recommendedSpeedMps = std::clamp(recV, 0.85f, 2.50f);

    result.previewFound = hasPreview;
    result.leftPoints = sampleL.size(); result.rightPoints = sampleR.size();
    result.cross = state; result.ring = ringState;
    result.crossFilled = crossFilled;
    result.selectedSide = selected.side;
    result.pursuit = pp;
    result.finalCurvature = pp.valid ? pp.curvature : 0.f;
    result.routeMeasured = pp.valid && !estimated;
    result.ringAccumYawDeg = ringMachine.accumYawDeg;
    result.ringIslandBearingDeg = ringMachine.islandBearingDeg;
    result.ringYawSource = ringYawSource;
    if (result.virtualEdge.active()) {
        result.memoryTravelM = result.virtualEdge.traveledM;
        result.memoryAgeMs = (result.virtualEdge.kind == virtual_edge::Kind::RingIn)
            ? virtualRingInTrack.elapsedMs(now)
            : ((result.virtualEdge.kind == virtual_edge::Kind::RingOut)
                ? virtualRingOutTrack.elapsedMs(now)
                : static_cast<float>(result.virtualEdge.missedFrames) * stateDt * 1000.f);
    } else if (ringEstimated && hasLastRingMeasured) {
        result.memoryTravelM = ringMemoryTravelM;
        result.memoryAgeMs = static_cast<float>(
            std::chrono::duration<double, std::milli>(now - lastRingMeasuredAt).count());
    } else if (exitHeld) {
        result.memoryAgeMs = static_cast<float>(
            std::chrono::duration<double, std::milli>(now - ringExitMemory.measuredAt).count());
    }
    result.overlay = vis; result.birdImage = birdView;
    if (!result.obstacles.overlay.empty()) remote.imshow("obstacles", result.obstacles.overlay);
    return result;
}
//

//./test_run "DistortionImage.jpg"
//./test_run "newtest_crop.jpg"
