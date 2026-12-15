# 校赛图像处理原型

这是从原考核代码复制出的独立工作目录，不修改原考核程序和参考固件。当前第一步聚焦校赛白色 PVC / 蓝色背景的前端适配，并提供离线回放与调试输出。

## 当前实现

- 原考核灰度边线模式保留，可用 `--mode gray` 对照。
- 新增 HSV 白色候选掩膜与蓝色排除掩膜；小型封闭的非蓝色缺口可填补，蓝色缺口始终保留。
- 只在画面近端搜索赛道起点，避免越过蓝色缺口直接捕获远处白色赛道。
- 普通双边赛道（无环岛/十字/断路/单边/黄障）的控制中线直接取左右边线的逐行几何中点（`NORMAL_MID`），不再固定用左侧边线内推 96 px；单侧边线的宽度/胶带偏差不会再变成整车固定外偏。环岛、十字、断路、单边仍走各自的专用几何。
- 速度/控制分档阈值与 F407 对齐：直道 `|κ|<0.50`、缓弯 `0.50≤|κ|<1.20`、急弯 `|κ|≥1.20`。
- 急弯（`|κ|≥1.20`）优先使用**弯道内侧边线**推算的中线：左弯 `INNER_LEFT`、右弯 `INNER_RIGHT`；直道和缓弯（`|κ|<1.20`）仍用几何中点 `NORMAL_MID`。
- MPC 默认权重为 qLat=190、qHeading=20、rYawRate=0.60、rDeltaU=0.45：适度加大角速度与增量平滑代价，抑制高频抖舵和入弯突打，同时保持曲率前馈稳态零偏；缓弯（`0.50≤|κ|<1.20`）进一步采用较柔和的权重（qLat=140、qHeading=15、rYawRate=0.70、rDeltaU=0.50），让车头更稳地平行中线、车身保持在车道中心；直道/急弯/环岛保持默认权重。
- 普通双边赛道启用入弯内切赛车线（`bird::buildInsideRacingCenter`）：按局部几何曲率向弯内平移选中中线，`d(s)=clamp(0.060·κ_smooth, ±0.100 m)`，曲率/偏移均按 0.20 m 半径平滑，只作用普通实测双边且环岛/十字/补线/单边/黄障禁用；bit5 道路曲率、MPC/PP 和 F407 限速同步基于该赛车线计算。
- 图像丢失赛道时会清空边线和预瞄/Pure Pursuit 有效标志，避免复用上一帧的结果。
- 支持单张图片、视频文件、摄像头回放；可保存每帧 CSV 和抽样的输入、mask、蓝色排除图、边线叠加图、鸟瞰图。
- 默认不启动 TCP 服务器；需要远程查看时显式传 `--tcp`。
- 不包含电机控制输出。

## 编译与测试（WSL Ubuntu）

```bash
# 编译正式视觉程序（仅在 vision/ 中生成 vision）
cd vision_inspection/vision
bash build.sh vision

# 编译并运行单元测试（测试源码、构建脚本与产物统一放在 vision_inspection/tests/，绝不污染 vision/）
cd ../tests
bash build_tests.sh --run test_frontend test_gap test_obstacles test_obstacle_task test_vision_link
# 一键编译并跑全量视觉单测：
bash build_tests.sh --run all
```

若 Ubuntu 缺少 OpenCV 开发包，需要先安装 `libopencv-dev`。

## 一键启动（推荐，避免路径/相机控制名写错）

```bash
chmod +x run.sh    # 只需执行一次；也可以直接用 bash run.sh
bash run.sh
# 可选覆盖：
CAM=/dev/video1 VISION_UART=/dev/ttyS5 VISION_TCP=0 bash run.sh
```

`run.sh` 会：

- `cd` 到脚本自身所在目录，**从任何目录调用都不会再出现 `cd: smartcar/vision: No such file`**；
- 先 `pkill -9 -x vision` 释放相机；如果旧进程是 `sudo` 启动的、脚本无权结束，会提示先执行 `sudo pkill -9 -x vision`；
- 源码（`*.cpp`/`*.hpp`）比 `vision` 新或二进制不存在时，自动执行 `bash build.sh vision`；不想编译可设 `VISION_NO_BUILD=1`，强制重编译设 `VISION_FORCE_BUILD=1`；
- 自动在 `/dev/video*` 中选支持 **MJPG + 640x480** 的节点（跳过 UVC metadata 节点），并把它换算成 `--camera N`；
- 把 `CAM_EXPOSURE`（默认 100，即 UVC 手动 10 ms）和 `CAM_GAIN`（默认 6）传给 `./vision`；程序打开相机后**按 V4L2 control ID** 写 `auto_exposure`、`exposure_time_absolute`、`gain`、`exposure_dynamic_framerate`，每项都回读校验并打印 `[camera]` 结果。**不再依赖 `v4l2-ctl` 的控制项名字，也不会再出现 `unknown control 'auto_exposure'`；** 如果相机确实不支持手动曝光，会明确打印 `FAILED` 和当前菜单/范围，而不是静默跳过；
- 退出（含 Ctrl-C）时默认把相机恢复成自动曝光（与原启动块的 trap 一致）；想保留手动 10 ms 设 `CAM_RESTORE_AUTO=0`；
- 默认串口 `/dev/ttyS5`，默认带 `--tcp`；可用 `VISION_UART`、`VISION_TCP=0` 覆盖；
- 默认使用 `--single-edge-trusted --single-edge-arc-extend --publish-curvature --obstacle --sudoku --sudoku-every 2`。

曝光覆盖：

```bash
CAM_EXPOSURE=0 bash run.sh                 # 恢复自动曝光
CAM_EXPOSURE=80 CAM_GAIN=4 bash run.sh     # 画面偏暗时提高曝光/增益
CAM_EXPOSURE=100 CAM_GAIN=6 bash run.sh    # 默认：手动 10 ms + gain 6
CAM_DELAY_MS=50 bash run.sh               # 标定的相机曝光→到达延迟（ms）
```

`--camera-delay-ms`（`CAM_DELAY_MS`）用于高速时的延迟补偿：它会计入 TYPE=1 的 `AGE_MS`，F407 的斑马线计圈/位姿外推按“曝光时刻”回推，而不是只按帧到达时刻。实际值请按相机/USB/解码延迟标定；不填时按 0 处理。

只验证曝光、不启动巡线（会打印 V4L2 回读和 8 帧平均亮度后退出）：

```bash
./vision --camera 0 --camera-mjpg --camera-fps 60 \
  --camera-exposure 100 --camera-gain 6 --camera-probe
```

## 离线回放

输入图像需为标定尺寸 `640x480`，并按 BGR 读取。

```bash
# === 实车正式跑（当前推荐，camera 0 + MJPG + 手动 10 ms + 自动握手 + 曲率 + 可信单边） ===
./vision --camera 0 --camera-mjpg --camera-fps 60 \
  --camera-exposure 100 --camera-gain 6 \
  --vision-uart /dev/ttyS5 --publish-curvature --single-edge-trusted --status
# 只调视觉、不接车 / 不推流：把上面整行的 --vision-uart ... --publish-curvature 去掉即可
./vision --camera 0 --camera-mjpg --status

./vision --image /path/to/frame.png --output /path/to/new-output-dir
./vision --video /path/to/recording.avi --output /path/to/new-output-dir --save-every 10
# SSH 终端显示视觉状态，同时通过 TCP 看图
./vision --camera 0 --camera-mjpg --tcp --status
# 旧部署兜底：没有 F407 TX 反向线时，人工确认车已 STOP 后只发一次 HELLO
./vision --camera 0 --vision-uart /dev/ttyS5 --legacy-hello
# 单边估计只发 bit4（保留控制端 200 ms~6 s 衰减兜底），不按实测发
./vision --camera 0 --camera-mjpg --vision-uart /dev/ttyS5 --single-edge-send
# 开启数独识别（每 2 帧一次），确认块按 TYPE=2 发送
./vision --camera 0 --camera-mjpg --sudoku --tcp --status
# 在 WSL 回放并检查协议曲率字段（测试产物统一输出到 ../tests/bin/）
bash ../tests/build_tests.sh --run test_curvature
./vision --video ../tests/test_fixtures/sequence.avi --publish-curvature --output /tmp/vision-curvature --save-every 5
```

## 比赛相机采集帧率

`./vision --camera 1 --race --status` 默认请求 640×480 MJPG、60 fps。相机编号按 `v4l2-ctl --list-devices` 的结果选择。启动日志显示驱动协商出的格式与帧率，每秒的 `fps=` 表示实际处理循环帧率。`--camera-fps N` 可覆盖比赛默认值，设为 0 则交由驱动决定。不使用比赛预设时，可用 `--camera-mjpg --camera-fps 60` 指定同样的采集参数。

实测（DECXIN UVC，640×480）：

| 模式 | 循环帧率 | capture_ms | processing_ms |
|---|---|---|---|
| YUYV（原驱动默认） | **15 fps** | 50 | 15 |
| MJPG | **30 fps** | 20 | 13.5 |

上述数据为此前视觉程序的循环帧率。香橙派上用 `v4l2-ctl` 对 `/dev/video1` 单独采集 300 帧，640×480 MJPG 请求 60 fps 后，末次报告为 59.45 fps。纯采集将压缩帧直接丢弃；比较完整程序的吞吐时还需计入 MJPG 解码和视觉处理。

实时相机由独立线程持续取帧、解码，主循环每次领取最新一帧巡线。`fps` 统计实际处理帧率，`frame_wait_ms` 是主循环每帧等图的平均时间，`camera_skipped` 是本周期被更新帧替换的已采集帧数。`capture_ms` 在采集线程中计时，与巡线时间可能重叠；`sudoku_ms` 是报告周期内的累计耗时。图像和视频文件回放仍逐帧处理。

`--vehicle-point X Y` 覆盖鸟瞰图中的车辆参考点，当前调试默认值为 `320 513`，不代表已测得真实后轴位置。可用 `--vehicle-point 300 460` 对比旧参考点。允许点在画布外（此时 `bird` 不会绘出车点本身）。参考点同时影响选线、预瞄、曲率和元素距离判定，未核实前不要用新坐标上车。预瞄距离默认 120 px，用 `--lookahead` 调整。

默认开关（与早期版本不同，注意）：

| 项 | 默认 | 开关 |
|---|---|---|
| 元素段曲率（环岛/十字） | **发** | `--no-publish-elements` 关 |
| 路障检测 | **关** | `--obstacle` / `--obstacle-every N` 开 |
| 单边曲率 | 不发 | `--single-edge-send`（bit4）或 `--single-edge-trusted`（按实测发） |
| 预瞄距离 | 120 px | `--lookahead PX` |
| 车辆参考点 | 320,513 | `--vehicle-point X Y` |

输出目录必须不存在，程序不会覆盖现有数据。`frames.csv` 对所有处理帧留记录；PNG 按 `--save-every` 抽样。`--show` 打开本机窗口，`q` 或 ESC 退出、空格暂停视频。默认 HSV 阈值在 `track_frontend.yml`，或用 `--config` 指定另一份配置。运行灰度对照时添加 `--mode gray`。

示例合成数据：

```bash
./vision --video ../tests/test_fixtures/sequence.avi --output /tmp/vision-replay --save-every 4
```

## 验证情况

- `build.sh vision`、`build.sh test_frontend`、`build.sh test_gap` 与 `build.sh test_obstacles` 已在 WSL Ubuntu / OpenCV 4.6 编译通过。
- 合成前端用例 25 项通过，覆盖纯白/纯蓝拒绝、亮度变化、非蓝暗背景、彩色小遮挡、蓝色缺口保护、断路附近远赛道拒绝、图像边界截断、空图、配置合法性、二值边线搜索及丢线输出清空，以及单边回退的裁切识别、默认关闭、纯蓝不出路和不发布曲率。
- 合成视频 15 帧离线回放通过：5 帧赛道、5 帧蓝色缺失区、5 帧赛道；CSV 中缺失区输出 `seed_found=0`、边线计数为零、`preview_found=0`、`pp_valid=0`，恢复后重新有效。
- `test_obstacles` 覆盖三色圆形目标、白/蓝背景误检、长条/边缘/小噪声排除、非法配置、3 帧稳定确认、短暂消失恢复和长期消失清理。
- `test_vision_link` 覆盖 CRC 标准向量、控制仓库 Python 参考 TYPE=1/HELLO 字节向量、TYPE=1 v2（赛道曲率）与 v3（远端预瞄曲率，18 字节/bit6）编码、路障 element 4/5/6 映射、字段范围和保留字段检查；UART 硬件尚未接线验证。
- `test_cross_fill` 覆盖十字补线几何：向前延长到目标、丢弃拐点外张开段、保持 y 单调、方向不可信时拒绝补线、点数不足不补、延长距离上限，并验证"边线变短时补线能把预瞄距离从 <55 px 恢复到 >70 px"；同时确认普通直道不触发补线且预瞄仍有效。
- `test_sudoku` 新增端到端用例：合成棋盘（Tag 4/5 在对角、格线贯穿、九格给 `1,2,3/4,5,6/2,4,1`）必须逐格读对，并断言四边形是规整矩形（长短边比 <1.5）而非 `minAreaRect` 的窄斜条、格线能被定位到。这条用例专门拦"透视矫正退化"这类回归。
- `test_obstacles` 新增两项：同帧两个相近同色候选必须保持两条轨迹；单条旧轨迹一帧只能被推进一次（`hits` 不能靠重复命中虚增）。
- `test_cross_fill` 新增一项：补线裁掉张开段后点数减少，仍应通过"末端前伸距离"判定为已补线。
- `test_ring_state`（9 项）覆盖环岛状态机：空边线（环岛内常态）不会触发 `front()` 越界、单边为空、`LEFT_BEGIN`/`RIGHT_BEGIN` 入口判定、长直道判定对空线与单点线返回 false。
- `test_handshake`（47 项）覆盖状态机场景：RUN 不发 HELLO、STOP 未绑定首次即发且 300 ms 重试、重绑内复用会话、绑定后停发、uptime 回退视为复位、完赛关会话重绑、reject=3/5 换会话、reject=4/age>160 进降级且无观测样本不得退出、1000 ms 断流只停 HELLO 而 TYPE=1 继续、协议错误停止刷帧、无 STATUS 时绝不自动 HELLO、legacy 兜底只能显式启用一次。
- `test_serial_pty`（13 项）用 Linux 伪终端模拟 F407 做真实字节收发：STATUS 驱动换会话、HELLO 线上字节与编码器逐字节一致、绑定后 TYPE=1 带正确会话且序号从 1 开始、CAMERA_STATUS 为 17 字节、垃圾字节后仍能重同步、RUN 状态挂起 TYPE=1 且不发 HELLO。
- 合成图像不能证明实车识别率，也不能证明闭环车辆安全或速度。

## 重要限制与下一步

- HSV 参数只是初始值，必须用比赛实拍数据校准，包括曝光、阴影、白色 PVC、蓝底、蓝锥桶、黄色/红色障碍和数独纸面。
- 已加入独立的 `gap_state.hpp` 断路状态机：由路线层显式使能，使用编码器累计距离、车速、帧间隔、IMU 航向有效标志和图像重新出现确认，输出 `APPROACH/CROSSING/RECOVERING/COMPLETE/FAULT`、建议速度、航向保持和异常停车建议。它只输出意图，不直接控制电机；尚未与实际编码器/IMU/控制器接线，也没有实车验证，不能用于无人值守通过断路。V1.1 的右上角位置只应由路线层在经过前置地标后使能，不能由本类猜测。
- 已加入 `obstacle_detector.hpp` 三色路障识别：红色采用 HSV 首尾双区间，黄色/绿色采用独立色相区间；轮廓经过面积、圆形度、外接框长宽比、填充率和画面位置筛选；`Stabilizer` 按颜色和像素位置跨帧关联，连续 3 帧确认后标记 `stable`。当前 CSV 增加路障数量、主目标颜色/位置/面积/置信度/稳定标志，并保存 `obstacles` 叠加图。
- 已加入 `obstacle_task.hpp` 路障任务状态机：绿障请求直行通过；黄障请求绕行；红障第一圈请求忽略、第二圈及以后请求停车 5 秒。事件带递增 ID，等待控制端确认；只有动作 `COMPLETED` 且目标连续离开视野后才重新布防。状态机只输出事件，不执行车辆动作。交互字段和时序见 `控制组路障交互指南.md`。
- 路障任务接口目前是进程内 C++ 结构体，尚未序列化到 UART/CAN 等板间链路；需要控制组和硬件组确定通信方式后再实现传输层。颜色阈值仍需真实相机/路障样本校准。
- 已加入 `vision_link.hpp`/`vision_serial.hpp`：按控制仓库的 TYPE=1、HELLO、TYPE=2、TYPE=3、CRC16/CCITT-FALSE、大端字段和 115200 8N1 Linux UART 收发；`vision` 只有显式指定 `--vision-uart DEV` 才打开串口，**默认自动握手**：收到 F407 的 36 字节 STATUS 后按 `allow_hello` / `bound_session` 自动决定何时发 HELLO、何时发 TYPE=1，不需要也不应该再加 `--hello`。`--legacy-hello` 仅用于反向线未接的旧部署，人工确认 STOP 后发一次。接线：F407 UART4 `PC10`(TX) → 香橙派 RX、香橙派 TX → F407 `PC11`(RX)、GND 共地、3.3 V TTL。**串口连上后必须加 `--publish-curvature`**，否则控制端 `Menu_StartCondition` 要求的曲率有效位永远不会出现，车到不了 READY；`--single-edge-send` 的 bit4 估计不可发车，只能降级行驶。默认上报稳定路障的 element 4/5/6 和置信度。协议是观测链路，STATUS 只是握手/诊断通道，不是路障动作 ACK，不能承载 `obstacle_task` 的 ACCEPTED/COMPLETED 握手。
- 主程序已接入数独流程（`--sudoku`，默认关闭）：每 `--sudoku-every N`（默认 2）帧做一次识别，一帧只调一次 ArUco 检测供四块复用，`sudoku_reader.hpp` 要求**同一块连续两帧格值完全一致**才确认；缺 Tag、矫正失败或有未知格都会清零该块计数，已确认结果不重复发送，格值变化后重新确认。确认块按 TYPE=2 经 `sendTile()` 用全会话序号发送，处理年龄超过 200 ms 跳过本次发送。`--output` 时额外写 `sudoku.csv`（frame,tile,c0..c8,age_ms,sent），`--status` 打印 `[sudoku]` 行，每秒报告 `sudoku_ms`。
- 十字补线（默认开启，`--no-cross-fill` 关闭）：检测到十字后，以拐点为起点、按拐点前（靠车一侧）约 10 个采样点估计走向，把左右边线各自向前延长到 `预瞄距离 + 60 px`，丢弃拐点之外向外张开的那段，再用延长后的边线推算中线。目的解决"路口内边线变短 → `findPreviewPoint` 退回线末端 → 预瞄距离骤降 → 转向突然变急"的问题。延长时要求走向确实向前（`dir.y < -0.2`）、边线不少于 4 点、延长长度不超过 300 px，方向不可信时宁可不补。`--status` 会输出 `cross_filled=0/1`，`bird` 画面里补线用橙色标出。
- **数独透视矫正根因修复（重要）**：原实现把两个对角 Tag 的全部 8 个角点丢给 `minAreaRect` 取外接框。对"对角两个小方块"这种分布，`minAreaRect` 会返回**面积更小的窄斜条**（实测 140×932 而非 660×660），透视矫正因此把整块子块压扁成斜带——Tag 变成上下两条满宽横带、格线消失，九格全部错位，这正是此前"九格全读成 1"的根因。现改为 `buildTileQuad()`：用 Tag 自身两条相邻边定义子块坐标轴，取 Tag A 的最小投影角与 Tag B 的最大投影角确定对角线，再合成规整四边形，并校验宽高比在 0.5–2.0（子块是 30×30 cm 正方形）。修正后合成用例 `correct=9/9`、`conf=1`、`grid_found=1`。
- 数独去格线（参考 OpenCV 常用的形态学取线法）：在**整块矫正图**上用半个图幅长的核分别提取横线、竖线并从墨迹掩膜中相减，再按格切掩膜识别。核长取半幅是关键——只有贯穿大半幅的格线会被减掉，长度有限的数字笔画保留。`detectGridRect` 也改为同一套形态学长线提取取外接框，比原先按行列暗像素比例找峰值更耐受透视矫正后的细线变灰；找不到可信网格时仍回退到"按外接框三等分"，不会比旧行为更差。
- 数独数字识别：合成用例（Tag 在对角、格线贯穿、九格给不同数字）已能 **9/9 全对**；但真实纸面字体、光照、Tag 与格线的实际相对位置仍未验证，现场仍需用 `--sudoku-dump` 导出 `tile*_rect.png` 与格图核对一次。
- F407 状态握手与自动重绑（按控制侧 2026-11-28 回执实现）：`vision_serial.hpp` 的 `Handshake` 是纯状态机（OFFLINE / WAIT_ALLOW / REBIND / BOUND / LOW_LATENCY / PROTOCOL_ERROR），串口改为 `O_RDWR` 并做非阻塞有界读，跨调用保留残帧、坏帧滑动一字节重同步。规则要点：**没有 STATUS 就不自动发 HELLO**；只在 `state=STOP && allow_hello && !finish_pending` 时重绑，每次重绑换新会话、同一重绑周期内复用、HELLO 间隔 ≥300 ms；`bound_session` 匹配后停 HELLO 并发 TYPE=1；`uptime_ms` 回退视为 F407 复位；`session_valid=0` 或 `reject=3/5` 触发重绑；`reject=4` 或 `obs_age>160` 进 LOW_LATENCY（跳过调试图与数独，只保留数值处理），只有拿到 ≤160 ms 的新鲜年龄样本才退出降级；`reject=6/7/8` 停止刷帧并报 PROTOCOL_ERROR。**STATUS 断流超过 1000 ms 只停 HELLO，已绑定的 TYPE=1 继续发送**（控制侧裁决 (a)），避免比赛被误判视觉丢失。
- TYPE=3 相机状态帧每 250 ms 发一次，**整帧 17 字节**（payload=1，SEQ=0、AGE=0），有画面发 1、无画面发 0；它不占用业务序号。相机在启动时打不开也不退出：进程保活、每 500 ms 退避重开、期间持续上报 CAMERA_STATUS=0。
- 全部串口读写都在主线程完成，采集侧不持有 fd，TYPE=1/TYPE=2/TYPE=3 不会并发写同一端口。
- 环岛状态机修复未定义行为：`update()` 里原来直接用 `leftLine.front()`/`rightLine.front()` 取近端点，但环岛内整条内侧边线消失是常态，对空 vector 调 `front()` 属于未定义行为（可能崩溃或读到垃圾值）。现在先判空再取。新增 `test_ring_state`（9 项）用空边线驱动 `LEFT_BEGIN`/`RIGHT_BEGIN`、单边为空、长直道判定等路径。
- 路障稳定器修复：同一帧内多条同色候选不会再重复命中同一条轨迹（原先两个相近候选可在一帧内把 `hits` 累加到判定为 stable），并且每条旧轨迹一帧最多匹配一次，采用最近距离匹配。
- 数独识别结果会打印到香橙派终端（需同时加 `--status`）：先输出 `[sudoku] tags=...`（本帧检测到的 36h11 编号，`none` 表示没有任何标签被识别，通常是标签族不对、太小或太模糊），再在每块状态变化时输出一行 `[sudoku] tileN found|missing cells=... conf=... streak=k/2 [confirmed]`，格值中 `.` 表示已识别的空白、`?` 表示低置信度未识别；四块全部确认后打印 6×6 题面与求出的答案（无解时提示检查数字或旋转）。只在变化时打印，不会每帧刷屏。
- AprilTag 检测依赖 OpenCV 内置的 `DICT_APRILTAG_36h11` 字典（按编码规则解码编号 0–7），不需要预存实物样片；但换成 25h9、16h5 或 ArUco 4×4/5×5 等其他族会完全检测不到。
- 数独区会把白色纸面变成"假赛道"：白纸满足 `S<85,V>110`，只要周围有蓝底就可能被 `findSeed` 选中，且黑格线与数字会被 `fillSmallNonBlueHoles`（≤1500 px）补平，使整张纸更像路面。做数独时需注意它对巡线的干扰，必要时由路线层限制。
- 已加入 `sudoku.hpp` 数独视觉基础链路：使用 OpenCV `DICT_APRILTAG_36h11` 定位 Tag 0/1、2/3、4/5、6/7，按四块编号透视矫正；提供 3×3 数字识别回调接口、四块拼接和 6×6（2×3 宫）求解。`vision_link.hpp`/`vision_serial.hpp` 已支持 TYPE=2 子块帧，`SerialSender::sendTile()` 可发送块编号和 9 个 0..6 格值。
- 数字识别默认实现只是高对比度轮廓基线，实际识别应通过 `recognizeGrid` 注入模板/OCR/模型回调；当前没有实物数独图片和字体标定，不能宣称数字识别完成。
- `--vision-uart` 只允许实时摄像头输入，禁止图片/视频回放发送；默认自动握手，`--legacy-hello` 仅是无反向线兜底。发车必须带 `--publish-curvature`（或直接用 `--race` 预设）。
- **发车联调清单**：1) 接好 `PC10`/`PC11`/GND；2) F407 上电保持 STOP；3) `./vision --camera N --vision-uart /dev/ttySx --race`；4) 等终端出现 `[link] F407 state=BOUND`，F407 发车页显示"视觉: 已开启"；5) 没有反向线时才用 `--legacy-hello`。
- 鸟瞰边线在既有加权平滑前增加了小窗口横向中值尖峰抑制，默认只替换与邻域中值差异超过 4 px 的孤立点，持续横移（如真实拐角）保留。参数位于 `track_config.hpp` 的 `kLateralMedianRadius` / `kLateralMedianMaxDeviationPx`；合成毛刺和持续台阶测试通过，实际阈值仍需相机画面调校。
- **赛道边缘黑胶带干扰（控制中线切向放大）**：胶带在掩膜边上通常只咬出 1~3 px 的小缺口，但 `offsetToCenter` 原来用 ±2 采样点（±10 px）估计切向，缺口会把切向扭转 10° 以上；再内推 `kRoadHalfWidth=96 px` 后，沿线跳变被放大到 15~20 px，预瞄点沿折线回卷、Pure Pursuit 曲率虚高。用现场截图复现（预瞄 135 px）：同一帧 PP 曲率 4.27 /m、转角 34.8°（实车录屏 4.11 /m、33.8°），画面出现 V 形尖峰。现控制中线（`centerL/centerR`、单边回退、调试中线）改用 `kCenterTangentSpan=6`（±30 px）估计切向；圆弯上对称弦与中点切线平行，几何不变，但缺口引起的法向抖动降到约 1/3。同一帧改为 k=2.18 /m、19.5°。`test_edge_filter` 新增"3 px 胶带缺口"和"圆弯不压平"两项回归。
- 性能优化：HSV 模式共享同一帧的 HSV 转换结果给赛道和路障检测；路障轮廓颜色纯度只在候选 ROI 创建掩膜；无调试图订阅时跳过原图叠加、鸟瞰绘制和障碍物叠加图。灰度边线目前保留原阈值算法，没有使用积分图。
- `test_performance` 验证绘图开/关时，边线、十字/环岛状态、路障候选/置信度和 TYPE=1 字节完全一致。WSL OpenCV 4.6 固定内存帧中位处理时间：灰度 8.62 ms → 5.56 ms，HSV 15.75 ms → 11.77 ms。WSL 数值不是 Orange Pi 的实时 FPS。
- Orange Pi 上用 `./vision --camera 1 --tcp --status` 测量实际帧率；TCP 只订阅 `Camera` 时不会请求 `maze`/`bird`/`obstacles` 绘图。观察 `capture_ms` 和 `processing_ms` 判断是相机采集等待还是算法耗时占主导。
- `--single-edge-preview` 启用普通赛道的单边回退：只有当双边起点搜索失败、白色路面一侧被画面边界裁切、可见边外侧确有蓝底、可见边在鸟瞰中长度≥12 个采样点且纵向伸展≥40 像素、且没有十字/环岛/断路任务或稳定路障时，才用该边线沿向内法线偏移 `kRoadHalfWidth`（96 像素 ≈ 22.5 cm）生成中线，再照常找预瞄点和算 Pure Pursuit。该估计**只在本地和调试画面使用，绝不置 TYPE=1 曲率有效位**，避免把估算值伪装成双边实测。默认关闭；合成用例验证左右裁切、默认关闭、纯蓝不出路，`--status` 会输出 `single_edge=0/1`。
- `--single-edge-send` 在 `--single-edge-preview` 基础上把单边估计按 TYPE=1 **bit4** 上报（`valid_mask = bit2|bit4 = 20`），置信度固定 **450**，与 `Car_Vision.h` 的 `VISION_CURVATURE_ESTIMATED` 约定一致。控制端 `Car_Race.c` 已实现该位的降级语义：估计帧只在 `RACE_TRACK` 更新曲率、不刷新 700 ms 丢线计时、不算 `measured_road`（因此不能触发黄/红动作、不能确认断路接回）、并把速度压到 `RACE_VISION_HOLD_SPEED_MPS = 0.18 m/s`。接收端 `accept()` 允许 v1/v2（`valid_mask ≤ 63`）与 v3（`≤ 127`，bit6 必须配 18 字节载荷），并强制 bit4 必须与 bit2 同置。
- 注意文档与代码的差异：`Docs/Vision_Interface.md` 写“单边估计最多连续 4 帧、距最近实测不超过 250 ms”，而当前 `Car_Race.c` 实际是 700 ms 超时、无帧数上限（按 15 FPS 约 10 帧）。以代码为准；若需严格 250 ms，应先改控制端再依赖该数值。
- `--publish-curvature` 显式启用普通赛道的 TYPE=1 曲率字段。协议采用左转为正，单位为 `0.001 m⁻¹`。默认关闭，丢线或检测到特殊路段时，曲率有效位清零。可通过 `frames.csv` 的 `wire_valid_mask` 和 `wire_curvature_milli` 在 SSH 采集或离线回放时核对数值。现有鸟瞰参数沿用考核相机安装，仍需在新安装位置校准。若联调时启用板间 UART，也需先核对控制组固件的曲率正方向和过期保护。
- 仓库中 `TCP_BIND_IP` 默认绑定所有网卡；仅在可信局域网运行 `--tcp`。
