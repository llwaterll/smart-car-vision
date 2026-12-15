#include "img_handle.hpp"
#include <iostream>
#include <limits>
#include <stdexcept>

// 断言失败立即退出，防止把协议符号相反等错误当作可上车结果。
void check(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
    std::cout << "PASS: " << message << '\n';
}

// 在 WSL 验证曲率数学、TYPE=1 字节以及主链路丢线失效，不控制真实电机。
int main() {
    try {
        {
            // Same symptoms as the right-entry sequence: weak PP, no target,
            // then a straight-branch observation commanding the opposite turn.
            const cv::Point2f car(300.f, 513.f);
            constexpr float radius = 170.f;
            std::vector<cv::Point2f> arc;
            for (int i = 0; i < 24; ++i) {
                const float angle = 0.18f + i * 5.f / radius;
                arc.emplace_back(car.x + radius * (1.f - std::cos(angle)) - 5.f,
                                 car.y - radius * std::sin(angle));
            }
            cv::Point2f target;
            auto pp = calculateRingInPursuit(arc, car, 40.f, +1, false, target);
            check(pp.valid && pp.curvature > 2.f, "the real inner arc raises a weak geometric preview");
            cv::Point2f farther;
            const auto extended = calculateRingInPursuit(arc, car, 40.f, +1, false, farther, true, 20.f);
            check(extended.valid && farther.y < target.y && extended.curvature > pp.curvature,
                  "twenty additional pixels strengthen the inward turn on the measured inner arc");
            const std::vector<cv::Point2f> shortArc(arc.begin(), arc.begin() + 11);
            cv::Point2f nearTip, shortTip;
            const auto near = calculateRingInPursuit(shortArc, car, 40.f, +1, false, nearTip);
            const auto shortResult = calculateRingInPursuit(shortArc, car, 40.f, +1, false, shortTip, true, 20.f);
            check(near.valid && shortResult.valid && shortTip == nearTip &&
                      shortResult.curvature == near.curvature,
                  "an inner arc too short for the extra distance keeps its original pursuit");
            const std::vector<cv::Point2f> wrongBranch{{260.f, 474.f}, {262.f, 449.f}, {268.f, 414.f}};
            check(!calculateRingInPursuit(wrongBranch, car, 80.f, +1, true, target).valid,
                  "an outer straight branch cannot replace the right-ring arc");
            check(!calculateRingInPursuit({{310.f, 517.f}, {325.f, 523.f}}, car, 80.f, +1, false, target).valid,
                  "an all-behind inner arc supplies no pursuit target");

            RingInContinuity continuity;
            const auto now = std::chrono::steady_clock::now();
            check(continuity.update(+1, pp, now) == RingInAction::Measured, "trust measured arc first");
            control::PurePursuitResult lost;
            check(continuity.update(+1, lost, now + std::chrono::milliseconds(35)) ==
                      RingInAction::Estimated && lost.curvature == pp.curvature,
                  "one missing frame retains the measured turn");
            auto opposite = control::calculatePurePursuit(car, {260.f, 410.f}, 0.00234f, 0.1625f);
            check(opposite.curvature < 0.f &&
                  continuity.update(+1, opposite, now + std::chrono::milliseconds(70)) ==
                      RingInAction::Estimated && opposite.curvature == pp.curvature,
                  "wrong branch is replaced by the last right-turn observation");
            lost = {};
            check(continuity.update(+1, lost, now + std::chrono::milliseconds(200)) ==
                      RingInAction::Abandon && !lost.valid,
                  "elapsed timeout abandons the ring without another extrapolated curve");

            RingInContinuity bridged;
            const std::vector<cv::Point2f> edge{{200.f, 460.f}, {220.f, 385.f}};
            check(bridged.update(+1, pp, now, true, &edge) == RingInAction::Measured,
                  "a verified outer bridge is remembered with the measured turn");
            for (int i = 1; i <= 6; ++i) {
                lost = {};
                check(bridged.update(+1, lost, now + std::chrono::milliseconds(16 * i)) ==
                          RingInAction::Estimated && bridged.lastBridge() == edge,
                      "outer bridge hold uses elapsed time at a high frame rate");
            }
            lost = {};
            check(bridged.update(+1, lost, now + std::chrono::milliseconds(161)) ==
                      RingInAction::Abandon && !lost.valid,
                  "the retained bridge expires at its time limit");

            ProcessOptions frameOptions;
            frameOptions.mode = TrackMode::Hsv;
            frameOptions.renderDiagnostics = false;
            frameOptions.curvature.enabled = true;
            frameOptions.curvature.publishSingleEdge = true;
            frameOptions.curvature.publishElements = true;
            const cv::Mat blank(480, 640, CV_8UC3, cv::Scalar(180, 50, 20));
            (void)img_handle(blank, false, frameOptions);
            resetVisionState();
            ringMachine.state = bird::RingState::RightIn;
            ringMachine.turnFrames = 2;
            ringInContinuity.update(+1, pp, std::chrono::steady_clock::now());
            const auto held = img_handle(blank, false, frameOptions);
            check(!held.seedFound && !held.previewFound && held.ring == bird::RingState::RightIn &&
                      ringMachine.turnFrames == 2 && held.wireObservation.validMask == 20 &&
                      held.wireObservation.curvatureMilli < 0,
                  "one dropout sends only a bit4 estimate and preserves measured turn progress");
            const auto secondDrop = img_handle(blank, false, frameOptions);
            check(secondDrop.ring == bird::RingState::RightIn && ringMachine.turnFrames == 0,
                  "two consecutive dropouts clear the measured turn progress");
            FrameResult cleared;
            for (int frame = 0; frame < 3; ++frame) cleared = img_handle(blank, false, frameOptions);
            check(cleared.ring == bird::RingState::None && ringMachine.state == bird::RingState::None &&
                      !cleared.pursuit.valid && cleared.wireObservation.validMask == 0,
                  "persistent dropout clears the actual frame state and stops sending the estimate");
        }
        const cv::Point2f vehicle(300,460);
        const auto right = control::calculatePurePursuit(vehicle, {320,360}, 0.002f, 0.152f);
        const auto left = control::calculatePurePursuit(vehicle, {280,360}, 0.002f, 0.152f);
        const auto straight = control::calculatePurePursuit(vehicle, {300,360}, 0.002f, 0.152f);
        vision_link::TrackObservation wire;
        vision_link::CurvatureOptions options;
        check(!vision_link::mapCurvature(right,true,true,true,options,wire) && wire.validMask == 0,
              "curvature publishing is disabled by default");
        options.enabled = true;
        check(vision_link::mapCurvature(right,true,true,true,options,wire) &&
              wire.validMask == 4 && wire.curvatureMilli == -1923,
              "right-positive Pure Pursuit becomes negative TYPE=1 curvature");
        const auto bytes = vision_link::encodeTrack(1,123,10,wire);
        check(bytes[14] == 0 && bytes[15] == 4 && bytes[22] == 0xf8 && bytes[23] == 0x7d,
              "TYPE=1 encodes right-turn negative curvature in big endian");
        check(vision_link::mapCurvature(left,true,true,true,options,wire) && wire.curvatureMilli == 1923,
              "left turn becomes positive TYPE=1 curvature");
        check(vision_link::mapCurvature(straight,true,true,true,options,wire) && wire.curvatureMilli == 0 && wire.validMask == 4,
              "zero curvature is a valid straight target, not missing data");
        check(!vision_link::mapCurvature(right,false,false,true,options,wire) &&
              wire.validMask == 0 && wire.curvatureMilli == 0 && wire.confidence == 0,
              "track loss clears previous valid curvature and validity confidence");
        check(!vision_link::mapCurvature(right,true,true,false,options,wire),
              "unverified special-element route does not publish ordinary curvature");
        // 单边估计：默认不上报；显式允许时置 bit4、置信度 450。
        check(!vision_link::mapCurvature(right,true,true,true,options,wire,true) && wire.validMask == 0,
              "single-edge estimate is not published unless explicitly allowed");
        options.publishSingleEdge = true;
        check(vision_link::mapCurvature(right,true,true,true,options,wire,true) &&
              wire.validMask == (vision_link::CurvatureValid | vision_link::EstimatedCurvature) &&
              wire.confidence == 450,
              "allowed single-edge estimate sets bit4 with confidence 450");
        const auto estimateBytes = vision_link::encodeTrack(1,123,10,wire);
        check(estimateBytes[15] == 20, "TYPE=1 encodes bit4 alongside the curvature bit");
        {   // 控制端同样要求 bit4 必须与 bit2 同置，且未定义高位必须为 0。
            auto broken = wire; broken.validMask = vision_link::EstimatedCurvature;
            bool rejectedEstimate = false;
            try { (void)vision_link::encodeTrack(1,123,0,broken); }
            catch (const std::invalid_argument&) { rejectedEstimate = true; }
            check(rejectedEstimate, "bit4 without the curvature bit is rejected");
            broken.validMask = 1u << 7; /* bit6 已用于远端预瞄曲率，bit7 仍未定义 */
            rejectedEstimate = false;
            try { (void)vision_link::encodeTrack(1,123,0,broken); }
            catch (const std::invalid_argument&) { rejectedEstimate = true; }
            check(rejectedEstimate, "undefined valid_mask bit7 is rejected");
        }
        options.publishSingleEdge = false;
        // 元素阶段默认保守：环岛/十字不发布；显式 --publish-elements 才放行。
        {
            vision_link::CurvatureOptions elementOpt;
            elementOpt.enabled = true;
            vision_link::TrackObservation elementWire;
            check(!vision_link::mapCurvature(right, true, true, /*ordinaryTrack=*/false,
                                             elementOpt, elementWire) &&
                  elementWire.validMask == 0,
                  "element segments do not publish curvature by default");
            check(vision_link::mapCurvature(right, true, true, /*ordinaryTrack=*/false,
                                            elementOpt, elementWire) == false,
                  "element gate is not silently bypassed by a second call");
        }
        auto invalid = right; invalid.curvature = std::numeric_limits<float>::quiet_NaN();
        check(!vision_link::mapCurvature(invalid,true,true,true,options,wire), "NaN curvature rejected");
        invalid = right; invalid.curvature = 20.001f;
        check(!vision_link::mapCurvature(invalid,true,true,true,options,wire), "out-of-range curvature rejected rather than clipped");
        wire.element = vision_link::Element::RedObstacle; wire.confidence = 800;
        check(vision_link::mapCurvature(left,true,true,true,options,wire) && wire.element == vision_link::Element::RedObstacle &&
              wire.confidence == 800 && wire.validMask == 4,
              "curvature mapping preserves obstacle color and confidence");
        check(!vision_link::mapCurvature(left,false,false,true,options,wire) && wire.confidence == 800 && wire.validMask == 0,
              "lost track may still report obstacle while geometry is invalid");

        {
            // MPC 模式下 bit0/bit1 关闭，但 bit5 赛道几何曲率仍要单独发布：
            // F407 用 bit5 做速度降档，避免贴边纠偏曲率误触发急弯减速。
            vision_link::CurvatureOptions trackOpt;
            trackOpt.enabled = true;
            trackOpt.publishPose = false;
            trackOpt.publishTrackCurvature = true;
            vision_link::TrackObservation w;
            w.validMask = vision_link::CurvatureValid;
            vision_link::mapRoadPose(true, 0.12f, 0.10f, 1.5f, true, true, false, trackOpt, w);
            check(w.validMask == (vision_link::CurvatureValid | vision_link::TrackCurvatureValid) &&
                  w.trackCurvatureMilli == -1500,
                  "track curvature publishes without road pose bits (MPC mode)");
            vision_link::CurvatureOptions noPoseOpt;
            noPoseOpt.enabled = true;
            noPoseOpt.publishPose = false;
            noPoseOpt.publishTrackCurvature = false;
            vision_link::TrackObservation noPoseWire;
            vision_link::mapRoadPose(true, 0.12f, 0.10f, 1.5f, true, true, false, noPoseOpt, noPoseWire);
            check(noPoseWire.validMask == 0 && noPoseWire.trackCurvatureMilli == 0,
                  "--no-pose leaves track curvature disabled");
        }

        cv::Mat image(480,640,CV_8UC3,cv::Scalar(180,50,20));
        cv::rectangle(image,{200,0},{439,479},cv::Scalar(220,220,220),cv::FILLED);
        ProcessOptions process; process.mode=TrackMode::Hsv;
        resetVisionState();
        const auto defaultFrame=img_handle(image,false,process);
        check(defaultFrame.pursuit.valid && defaultFrame.wireObservation.validMask == 0,
              "main pipeline keeps computed curvature local by default");
        process.curvature.enabled=true;
        resetVisionState();
        const auto frame=img_handle(image,false,process);
        check(frame.pursuit.valid && frame.wireObservation.validMask == 4 &&
              frame.wireObservation.curvatureMilli == std::lround(-frame.pursuit.curvature*1000.0),
              "opt-in maps actual pipeline result into TYPE=1 observation");
        check(frame.selectedSide == "NORMAL_MID",
              "normal two-edge track uses the geometric midpoint centerline");
        {
            // 车偏在直道一侧：MPC 转向纠偏曲率很大，但 bit5 道路几何曲率仍接近 0，
            // 远端曲率也不能被纠偏项污染成“弯道”，否则 F407 会误判急弯猛烈减速。
            ProcessOptions offset = process;
            offset.enableMpc = true;
            offset.vehiclePoint = {380.f, 510.f};
            offset.curvature.enabled = true;
            offset.curvature.publishPose = true;
            offset.curvature.publishTrackCurvature = true;
            resetVisionState();
            const auto offsetFrame = img_handle(image, false, offset);
            check(offsetFrame.pursuit.valid && std::abs(offsetFrame.pursuit.curvature) > 0.5f,
                  "straight with lateral offset yields a large steering curvature command");
            check(offsetFrame.mpcActive && offsetFrame.trackCurvatureValid &&
                  std::abs(offsetFrame.trackCurvatureInvM) < 0.15f &&
                  (offsetFrame.wireObservation.validMask & vision_link::TrackCurvatureValid) &&
                  !(offsetFrame.wireObservation.validMask & vision_link::LateralValid),
                  "MPC straight with lateral offset publishes near-zero geometric track curvature");
            check(!(offsetFrame.wireObservation.validMask & vision_link::FarCurvatureValid) &&
                  std::abs(offsetFrame.farCurvature) < 0.2f,
                  "straight with lateral offset does not report a false far bend");
        }

        {
            const cv::Point2f car(315.f, 510.f);
            std::vector<cv::Point2f> arcRight, arcLeft;
            for (int i = 0; i < 24; ++i) {
                const float a = static_cast<float>(i) * 5.f / 170.f;
                arcRight.emplace_back(car.x + 170.f * (1.f - std::cos(a)), car.y - 170.f * std::sin(a));
                arcLeft.emplace_back(car.x - 170.f * (1.f - std::cos(a)), car.y - 170.f * std::sin(a));
            }
            const float kRight = bird::estimateSignedPathCurvaturePx(arcRight, 0, 6, 20) /
                                 config::kMetersPerPixel;
            const float kLeft = bird::estimateSignedPathCurvaturePx(arcLeft, 0, 6, 20) /
                                config::kMetersPerPixel;
            check(kRight > config::kCurveInnerMinInvM,
                  "right-hand arc raises positive path curvature for inner-edge selection");
            check(kLeft < -config::kCurveInnerMinInvM,
                  "left-hand arc raises negative path curvature for inner-edge selection");

            // 赛车线：直道不偏移；弯道向弯内平移且幅值受限。
            std::vector<cv::Point2f> straight;
            for (int i = 0; i < 24; ++i) straight.emplace_back(315.f, 470.f - i * 5.f);
            const auto straightRace = bird::buildInsideRacingCenter(straight, config::kMetersPerPixel);
            float maxStraightShift = 0.f;
            for (std::size_t i = 0; i < straight.size(); ++i)
                maxStraightShift = std::max(maxStraightShift,
                    static_cast<float>(cv::norm(straightRace[i] - straight[i])));
            check(straightRace.size() == straight.size() && maxStraightShift < 0.5f,
                  "racing line leaves a straight centerline unchanged");

            std::vector<cv::Point2f> arcRightLong, arcLeftLong;
            for (int i = 0; i < 45; ++i) {
                const float a = static_cast<float>(i) * 5.f / 170.f;
                arcRightLong.emplace_back(car.x + 170.f * (1.f - std::cos(a)), car.y - 170.f * std::sin(a));
                arcLeftLong.emplace_back(car.x - 170.f * (1.f - std::cos(a)), car.y - 170.f * std::sin(a));
            }
            const auto raceR = bird::buildInsideRacingCenter(arcRightLong, config::kMetersPerPixel);
            const auto raceL = bird::buildInsideRacingCenter(arcLeftLong, config::kMetersPerPixel);
            const float midShiftR = (raceR[22].x - arcRightLong[22].x) * config::kMetersPerPixel;
            const float midShiftL = (raceL[22].x - arcLeftLong[22].x) * config::kMetersPerPixel;
            float maxAbsShift = 0.f;
            for (std::size_t i = 0; i < arcRightLong.size(); ++i)
                maxAbsShift = std::max(maxAbsShift,
                    static_cast<float>(cv::norm(raceR[i] - arcRightLong[i])) * config::kMetersPerPixel);
            check(midShiftR > 0.03f && midShiftL < -0.03f,
                  "racing line shifts curved centerlines toward the inside of the turn");
            check(maxAbsShift <= 0.101f,
                  "racing line offset stays within the 10.0 cm lane-safe clamp");
        }
        const auto lost=img_handle(cv::Mat(480,640,CV_8UC3,cv::Scalar(180,50,20)),false,process);
        const auto gapBytes = vision_link::encodeTrack(2, 123, 10, lost.wireObservation);
        check(!lost.pursuit.valid && lost.wireObservation.validMask == 0 && lost.wireObservation.curvatureMilli == 0 &&
              lost.wireObservation.element == vision_link::Element::Gap && gapBytes[24] == 3,
              "blue gap sends wire element 3 with no stale curvature");
        const auto dark = img_handle(cv::Mat(480,640,CV_8UC3,cv::Scalar(20,20,20)),false,process);
        check(dark.wireObservation.element == vision_link::Element::None,
              "dark track loss does not send gap element");
        const auto recovered = img_handle(image,false,process);
        check(recovered.wireObservation.element == vision_link::Element::None &&
              recovered.wireObservation.validMask == vision_link::CurvatureValid,
              "white road after gap resumes measured curvature");

        // 第 4/5 节专项断言：
        // 1) test_exit_aligned_zero_k：已锁出口且切向对齐时，0、±0.03 1/m 微调必须放行。
        {
            const cv::Point2f car(315.f, 510.f);
            std::vector<cv::Point2f> straightExit;
            for (int i = 0; i < 40; ++i) straightExit.emplace_back(315.f, 480.f - i * 5.f);
            const cv::Point2f preview(315.f, 415.f);
            for (int exitDir : {-1, +1}) {
                for (float kVal : {0.0f, 0.03f, -0.03f}) {
                    control::PurePursuitResult cand;
                    cand.valid = true;
                    cand.curvature = kVal;
                    std::string rej;
                    check(validateRingExitCandidate(straightExit, car, preview, cand, exitDir, true, true, rej),
                          "test_exit_aligned_zero_k accepts aligned 0 / +-0.03 1/m exit");
                }
            }
        }
        // 2) test_exit_rejects_reverse_branch：朝向原入口反弯的候选即使近端曲率同号也必须拒绝！
        {
            const cv::Point2f car(315.f, 510.f);
            // 右环 (exitDir=+1)，但远端主干强烈折向左侧（原入口方向）
            std::vector<cv::Point2f> reverseRightExit;
            for (int i = 0; i < 30; ++i) {
                reverseRightExit.emplace_back(315.f - i * 4.5f, 480.f - i * 3.0f);
            }
            control::PurePursuitResult deceptiveSameSign;
            deceptiveSameSign.valid = true;
            deceptiveSameSign.curvature = +0.45f; // 即使曲率同号！
            std::string rej;
            check(!validateRingExitCandidate(reverseRightExit, car, {320.f, 420.f},
                                             deceptiveSameSign, +1, true, true, rej) &&
                  rej == "exit_reverse_branch",
                  "test_exit_rejects_reverse_branch rejects right-ring branch heading back to entry even with same-sign k");

            std::vector<cv::Point2f> reverseLeftExit;
            for (int i = 0; i < 30; ++i) {
                reverseLeftExit.emplace_back(315.f + i * 4.5f, 480.f - i * 3.0f);
            }
            deceptiveSameSign.curvature = -0.45f;
            check(!validateRingExitCandidate(reverseLeftExit, car, {310.f, 420.f},
                                             deceptiveSameSign, -1, true, true, rej) &&
                  rej == "exit_reverse_branch",
                  "test_exit_rejects_reverse_branch rejects left-ring branch heading back to entry even with same-sign k");
        }
        // 3) 端到端符号与掩码断言：右转 k=+1.20 -> -1200 mrad/m，左转 k=-1.20 -> +1200；
        //    --single-edge-trusted 绝不能把历史虚拟推算 (ringEstimated) 伪装成实测！
        {
            vision_link::CurvatureOptions copts;
            copts.enabled = true;
            copts.publishSingleEdge = true;
            copts.publishElements = true;
            vision_link::TrackObservation wRight, wLeft;
            control::PurePursuitResult ppR, ppL;
            ppR.valid = true; ppR.curvature = +1.20f; ppR.targetDistance = 0.25f;
            ppL.valid = true; ppL.curvature = -1.20f; ppL.targetDistance = 0.25f;
            check(vision_link::mapCurvature(ppR, true, true, true, copts, wRight, false) &&
                  wRight.curvatureMilli == -1200 && wRight.validMask == vision_link::CurvatureValid,
                  "end-to-end sign: right k=+1.20 maps to wire curvatureMilli=-1200");
            check(vision_link::mapCurvature(ppL, true, true, true, copts, wLeft, false) &&
                  wLeft.curvatureMilli == +1200 && wLeft.validMask == vision_link::CurvatureValid,
                  "end-to-end sign: left k=-1.20 maps to wire curvatureMilli=+1200");

            // 验证 --single-edge-trusted 下环岛历史推算依然强制带 bit2 | bit4 (20)
            ProcessOptions trustedOpts;
            trustedOpts.mode = TrackMode::Hsv;
            trustedOpts.renderDiagnostics = false;
            trustedOpts.singleEdgeTrusted = true;
            trustedOpts.curvature.enabled = true;
            trustedOpts.curvature.publishSingleEdge = true;
            trustedOpts.curvature.publishElements = true;
            const cv::Mat blankBlue(480, 640, CV_8UC3, cv::Scalar(180, 50, 20));
            resetVisionState();
            ringMachine.state = bird::RingState::RightIn;
            ringInContinuity.update(+1, ppR, std::chrono::steady_clock::now());
            const auto estHeld = img_handle(blankBlue, false, trustedOpts);
            check(estHeld.wireObservation.validMask == (vision_link::CurvatureValid | vision_link::EstimatedCurvature) &&
                  estHeld.wireObservation.element == vision_link::Element::Ring,
                  "single-edge-trusted never disguises ring historical prediction as measured (bit2|bit4 + Element::Ring)");
        }
        // 4) 底部回钩裁剪 (Smoking Gun #1) 验证：向后钩被剔除，正常直道无损保留
        {
            std::vector<cv::Point2f> hooked;
            for (int i = 0; i < 5; ++i) hooked.emplace_back(420.f + i * 2.f, 440.f + i * 4.f); // 向下回钩 dy > 0
            for (int i = 0; i < 20; ++i) hooked.emplace_back(428.f, 456.f - i * 5.f);          // 正常前向
            const auto trimmed = bird::trimBackwardStartHook(hooked);
            check(trimmed.size() < hooked.size() && trimmed[1].y < trimmed[0].y,
                  "trimBackwardStartHook removes bottom-corner downward hook");
            std::vector<cv::Point2f> clean;
            for (int i = 0; i < 20; ++i) clean.emplace_back(420.f, 460.f - i * 5.f);
            check(bird::trimBackwardStartHook(clean).size() == clean.size(),
                  "trimBackwardStartHook is a no-op on clean forward edges");
        }
        std::cout << "All curvature tests passed; real camera calibration and F407 integration remain unverified.\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "FAIL: " << error.what() << '\n'; return 1;
    }
}
