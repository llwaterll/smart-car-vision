> **注意（2026-12）**：STATUS 当前默认 v5（62 字节），TYPE=1 支持 v3（远端预瞄曲率）。本文部分版本说明针对 v4，升级顺序与握手规则仍适用。

# 图像端正式跑启动指令（协议 v4 / 分圈预瞄屏幕实时同步）

> 适用：香橙派 + 640×480 UVC 相机 + F407 UART4（115200）。
> 本版本已包含：STATUS v4（50 字节：圈数/数独块掩码/里程 + 第一/二圈普通预瞄、环岛预瞄、数独预瞄与活跃区位图，F407 屏幕修改后 20 ms 内自动同步到香橙派并支持 Flash v5 掉电保存）、**纯斑马线 3 次过线计圈与完赛**（已彻底删除里程判二圈与里程判完赛：识别到斑马线全程不减速，刚识别即锁存车体到斑马线最前端距离，第 1 次过线保持第一圈、第 2 次车尾越过最前端切入第二圈速度与预瞄、第 3 次车尾越过最前端立即完赛停车）、
> 数独块免 200 ms 时效与周期重发、第二圈数独区独立转速与预瞄，
> 以及图像端航向/横向误差（TYPE=1 bit0/bit1）与赛道曲率（bit5）。
> 默认 `publishPose=true`；只想跑纯跟踪时加 `--no-pose`。
>
> **F407 与图像端必须同版烧录/编译**：F407 现在发 50 字节 STATUS v4，新版图像端兼容 v1/v2/v3/v4，但旧图像端不认 v4 会丢掉 STATUS 导致无法握手。请两端同步更新。

## 正式跑

```bash
./vision --camera 0 --camera-mjpg --camera-fps 30 \
  --mode hsv \
  --vehicle-point 320 513 \
  --lookahead 120 \
  --vision-uart /dev/ttyS5 \
  --race \
  --publish-curvature \
  --publish-elements \
  --obstacle-every 1 \
  --sudoku-every 2 \
  --single-edge-trusted \
  --status
```

### 每个参数的含义

| 参数 | 当前值 | 说明 |
|---|---|---|
| `--camera 0` | 0 | V4L2 设备号；也可能是 1，用 `v4l2-ctl --list-devices` 确认 |
| `--camera-mjpg` | 开 | 必须加；YUYV 实测只有 15 fps，MJPG 才稳定 30 fps |
| `--camera-fps 30` | 30 | 这颗相机上限就是 30 fps，填 60 也不会更快 |
| `--mode hsv` | hsv | 环岛/十字/斑马线/数独都按 HSV 前端工作 |
| `--vehicle-point 320 513` | 320 513 | 鸟瞰车辆参考点；换相机/支架后必须重新标定 |
| `--lookahead 120` | 120 px | 预瞄距离；实际约 0.28 m，按赛道调 |
| `--vision-uart /dev/ttyS5` | ttyS5 | 按香橙派实际串口改；F407 UART4 PC10/PC11，115200 8N1 |
| `--race` | 开 | 等价于曲率 + 数独 + 路障检测全开 |
| `--publish-curvature` | 开 | 控制端发车要求曲率有效位，不能关 |
| `--publish-elements` | 开 | 环岛/十字等元素段继续发曲率（默认开） |
| `--no-cross-fill` | 不传 | 十字补线默认开启；仅排查时传 `--no-cross-fill` 关闭（无 `--cross-fill` 开关） |
| `--obstacle-every 1` | 1 | 每帧做三色路障；想省 CPU 可改 2 |
| `--yellow-bezier-steer` | 不传（实车关闭） | 实车 UART 模式默认由 F407 200Hz 陀螺仪固定角度 + 编码器里程三段式闭环右绕接管；视觉保持直道巡线并只上报 `element=5` + 距离，防止提前扭头破坏入障航向基准或被邻道/十字劫持 |
| `--sudoku-every 2` | 2 | 每 2 帧做一次数独识别；识别吃力可改 3 |
| `--single-edge-trusted` | 开 | 单边补线按“实测曲率”发（不带 bit4）；不想让单边参与控制就去掉 |
| `--status` | 开 | 终端打印握手、帧率、数独块状态；正式跑也建议保留 |
| `--no-pose` | 不传 | 默认发 bit0/bit1/bit5；加它则退回只发曲率、不发道路位姿 |

### 第一圈不跑数独

F407 的 STATUS v3 会带回当前圈数。图像端只在 `lap >= 2` 时识别/发送数独，
第一圈可省下 ArUco + 36 格识别的 CPU。

- 台架单独测数独：**不要加 `--vision-uart`**（离线回放不门控），或让 F407 用
  `TRACK_START_LAP=2` 直接按第二圈起步。
- 接了 UART 但 F407 还没发 STATUS 时，Pi 现在**不跑数独**。Zero 3 上
  ArUco + MLP 很吃 CPU，启动/台架阶段不应把主循迹拖到 10 几帧。

### 60 fps 实跑（你当前调好的参数）

```bash
echo performance | sudo tee /sys/devices/system/cpu/cpu*/cpufreq/scaling_governor > /dev/null

sudo nice -n -10 ./vision \
  --camera 0 --camera-mjpg --camera-fps 60 \
  --camera-exposure 100 --camera-gain 6 \
  --vision-uart /dev/ttyS5 \
  --publish-curvature \
  --single-edge-trusted --single-edge-arc-extend \
  --vehicle-point 285 510 --lookahead 108 \
  --obstacle-every 2 \
  --sudoku --sudoku-every 2 --status
```

`--camera-exposure 100 --camera-gain 6` 由程序在打开相机后直接按
V4L2 control ID（`V4L2_CID_EXPOSURE_AUTO`、`V4L2_CID_EXPOSURE_ABSOLUTE`、
`V4L2_CID_GAIN`、`V4L2_CID_EXPOSURE_AUTO_PRIORITY`）写入并逐项回读，
**不需要先运行 `v4l2-ctl`**，也不会再受 `auto_exposure` / `exposure_auto` 名字差异影响。
启动日志会打印：

```text
[camera] auto_exposure: auto_exposure=1 (range 0..3)
[camera] exposure_time_absolute: exposure_time_absolute=100 (range 1..5000)
[camera] gain: gain=6 (range 0..255)
...
auto_exp=1, exp=100, gain=6, dyn_fps=0
```

其中 `auto_exp/exp/gain` 是 V4L2 回读值（不再是 OpenCV 缓存值），
`cv_auto_exp/cv_exp/cv_gain` 才是 OpenCV 的 `get()`。若某行出现 `FAILED`，
说明该相机不支持对应控制项，日志会同时打印范围/菜单和 errno。

**注意：你原来的 60 fps 命令没有 `--sudoku`**，所以数独识别、`element=8`、
数独区限速都不会启动。加 `--sudoku` 后，异步数独 worker 才会工作（主线程仍跑 60 fps）。
如果加 `--sudoku` 后帧率掉，先把 `--sudoku-every` 改 3 或 4。

### 如果还不是 60（先确认手动曝光 + governor 已生效）

手动 10 ms + `performance` governor 通常是主因；先确认启动行是
`auto_exp=1, exp=100, gain=6`，再看 `--status` 的
`fps= / capture_ms= / processing_ms= / sudoku_async_ms=`。

只有在 `capture_ms` 仍 >16.7 ms（相机/曝光）或 `processing_ms` 仍明显偏高时，
再按下面顺序降配；这些功能本身通常不是主因：

1. 去掉 `--tcp`（图像编码/推流最伤帧率）；
2. `--obstacle` → `--obstacle-every 2`（黄障稳定器仍够用）；
3. 去掉 `--single-edge-arc-extend`（单边帧的圆弧延长很费时）；
4. `--sudoku-every 2` → `4`；
5. 加 `--opencv-threads 1`（Zero 3 只有 4 核，主循迹/相机/数独 worker 已占 3 核，
   OpenCV 再开 4 线程会互相抢核）；
6. 程序在 `--camera-fps >= 30` 时已自动把 `exposure_dynamic_framerate` 写 0，
   不需要再单独跑 v4l2；
7. 如果 `capture_ms` 仍 > 16.7 ms，说明相机/曝光在限速：看
   `v4l2-ctl -d /dev/video0 --list-formats-ext` 是否真有 MJPG 640x480 @60；
   暗光下自动曝光需要 >16.7 ms 的快门，物理上不可能 60——要么补光，要么改手动
   `--camera-exposure 100 --camera-gain 6`。

最大性能命令（自动曝光 + 跳帧；`--camera-exposure 0` 显式恢复自动）：

```bash
bash -c '
set -e
sudo pkill -9 -x vision 2>/dev/null || true
sleep 0.5
sudo nice -n -10 ./vision \
  --camera 0 --camera-mjpg --camera-fps 60 \
  --camera-exposure 0 \
  --mode hsv --single-edge-trusted \
  --publish-curvature --obstacle-every 2 \
  --sudoku --sudoku-every 4 \
  --vision-uart /dev/ttyS5 \
  --vehicle-point 285 510 --lookahead 170 \
  --opencv-threads 1 --status
'
```

确认稳定 60 后，正式跑可以把 `--status` 去掉（它每秒打印一次，开销很小，但比赛不需要）。
`--opencv-threads 1` 需要重新编译后的二进制；它默认 0（OpenCV 自己决定），不影响旧命令。

### 黄障避障（F407 200Hz 陀螺仪固定角度 + 编码器里程三段式闭环右绕）

为彻底根除视觉绕障在离开赛道后被左侧相邻环岛/十字劫持以及顶灯反光漏检碾盘的问题，实车正式采用 **F407 硬件惯导+编码器固定角度右绕**（`CODE/Track_Fsm.h` 默认 `TRACK_YELLOW_BYPASS_ENABLE=1U`、`TRACK_BYPASS_SIDE=-1.0f`）：

- 视觉端（只需传 `--obstacle` 或 `--obstacle-every 2`，**不要传** `--yellow-bezier-steer`）全程只做高抗反光黄色圆盘识别与逆透视距离标定，保持正常巡线零干扰，连续稳定上报 `element=5` + 距离；
- F407 在距黄障 `<= 0.72 m` 且车身拉直连续确认 2 帧后，**全程不降速**，直接以纯陀螺当前直道零位依次执行：
  1. **OUT**：固定右偏航 `-30°` 精准切出至右侧 `-0.25 m`（彻底远离左侧仅 16 cm 的紧邻环岛）；
  2. **PASS**：陀螺锁 `0°` 平行清尾越障 `+0.18 m`，**完全无视视觉**，绝不会被任何邻道或十字拐跑；
  3. **RETURN**：固定左偏航 `+25°` 精准回正至原赛道中线 `0.0 m` 与 `0°` 航向（到中线自动归零，绝不左冲）后再交回视觉巡线。
- 即使老启动脚本里残留了 `--yellow-bezier-steer`，实车 `--vision-uart` 模式也会自动忽略它以防入障前提前扭头；仅当你手动用 `-DTRACK_YELLOW_BYPASS_ENABLE=0` 编译 F407 且确实要用纯视觉绕障时，才传 `--force-yellow-bezier-steer`。

`--camera-exposure 100` 对应 UVC 的 `exposure_time_absolute=100`，即**手动 10 ms**；
`--camera-gain 6` 对应 `gain=6`。程序**没传 `--camera-exposure` 时不会主动改曝光**，
会保留驱动/`v4l2-ctl` 之前的设置；传了就按 V4L2 control ID 写入并回读校验。
画面偏暗/偏亮就调 `--camera-exposure`（或 `CAM_EXPOSURE`）和 `--camera-gain`（或 `CAM_GAIN`）。
如果启动日志的某一行是 `FAILED ... control not present`，说明这颗相机没有对应的
V4L2 控制项，任何按名字写的 `v4l2-ctl` 命令也无法凭空创建它。

### 当前实车选择：手动 10 ms + performance governor + 全功能

直接一条命令（不建脚本；曝光由程序内部锁定）：

```bash
bash -c '
set -e
sudo pkill -9 -x vision 2>/dev/null || true
sleep 0.5
echo performance | sudo tee /sys/devices/system/cpu/cpu*/cpufreq/scaling_governor > /dev/null
sudo nice -n -10 ./vision \
  --camera 0 --camera-mjpg --camera-fps 60 \
  --camera-exposure 100 --camera-gain 6 \
  --mode hsv --single-edge-trusted --single-edge-arc-extend \
  --publish-curvature --obstacle \
  --sudoku --sudoku-every 2 \
  --vision-uart /dev/ttyS5 \
  --vehicle-point 285 510 --lookahead 170 --ring-lookahead 105 \
  --status --tcp
'
```

- `bash -c` 是**一条命令**，不是 `.sh` 文件。
- `--camera-exposure 100 --camera-gain 6` 在程序打开相机后通过 `VIDIOC_S_CTRL`
  按 control ID 写入并回读；不再需要 `v4l2-ctl ... auto_exposure=1`，也不会因为
  控制项叫 `auto_exposure` 还是 `exposure_auto` 而失败。
- 程序首次打开相机时仍会快照 V4L2 曝光/增益/动态降帧；行车途中 USB 瞬断
  （`errno=19 No such device`）重连后会自动恢复，日志打印
  `dyn_fps=0, v4l2_restored=1`，不会再被相机重置成 `auto_exp=3` 跌到 8 fps。
  启动行应显示 `auto_exp=1, exp=100, gain=6, dyn_fps=0`；若某行是 `FAILED`，
  按上面“曝光”小节的提示检查相机是否支持手动曝光。
- `echo performance | sudo tee .../scaling_governor` 把所有 CPU 调到 performance，
  避免 A53 降频。
- `sudo pkill -9 -x vision` 终止其他所有 vision 实例；`sleep 0.5` 后再启动。
- 这条 `bash -c` 退出后手动曝光保留在相机里；想恢复自动曝光，运行
  `CAM_EXPOSURE=0 bash run.sh` 或 `./vision ... --camera-exposure 0`。
  用 `run.sh` 时默认退出即恢复自动曝光，想保留手动设 `CAM_RESTORE_AUTO=0`。
- 所有功能保留：`--obstacle` 每帧、`--single-edge-arc-extend`、
  `--sudoku-every 2`、`--status --tcp`；不额外降配。
- `--tcp` 是远程看图；不需要就删掉，帧率会更稳。

对应行为：

- 不传 `--camera-exposure`：程序不改驱动曝光，保留当前值（可能是自动，也可能是上一次手动设置）。
- F407 发 STATUS v3 且 `lap=1` 时：Pi **不跑数独**；过第二圈起点、`lap=2` 后才开始
  ArUco/数字识别和 `element=8`。
- 若 F407 还没发 STATUS（没连/没上电）：Pi 也不跑数独。台架单独测数独时去掉
  `--vision-uart`，或让 F407 用 `TRACK_START_LAP=2`。
- 若 F407 还是旧 v2 固件（没有 `lap` 字段）：Pi 的兼容分支会允许第一圈数独；
  第一圈门控要求刷本次的 v3 控制固件。

如果不想用 `bash -c`，可以先单独执行 `sudo pkill -9 -x vision`，再执行里面的
`./vision` 命令。退出后手动曝光会保留；要恢复自动曝光，运行
`./vision ... --camera-exposure 0`（或 `CAM_EXPOSURE=0 bash run.sh`），
不需要再依赖 `v4l2-ctl` 的控制项名字。

### 数独限速与实时上屏

当前行为（`--sudoku` 开启时）：

- 图像端 `lap >= 2` 且任意数独 Tag（0..7）可见（且 4/4 子块尚未全部获 F407 ACK）→ 立即发 `element=8`（优先附带前向距离，远端越出地面映射表时仍发 `element=8`）；
- F407 在第二圈收到 `element=8`（无距离字段或距离 ≤ `TRACK_SUDOKU_TRIGGER_DIST_M = 2.2 m`）立即进入数独区，限速 **`TRACK_SUDOKU_SPEED_RPM = 100 rpm`**（`0.34 m/s`）；
- **Tag 还在视野里就不断刷新保持窗口**；4/4 子块 ACK 后图像端停止发射 `element=8`，Tag 消失后再保持 `TRACK_SUDOKU_HOLD_DIST_M`（1 m）或 `HOLD_MS`（6 s）平滑退出；
- **数独实时上屏**：图像端（TCP `maze`/`dashboard` 与本地 `--show` `"Dashboard"` 窗口）收到单帧定位即青色预览、确认即白色上盘、4/4 自动绿字求解；F407 LCD 收到任意 `TYPE=2` 子块即刻自动切到数独页实时渲染 6×6 棋盘，收齐 4/4 后主循环立即求解并绿字显示完整 6×6 答案（无需等到终点停车）；
- 与 GAP/BYPASS/RED 冲突时，赛段限速优先（取更低速度）。

如果想**第一圈也限速**：把 `CODE/Track_Fsm.h` 的 `TRACK_SUDOKU_LAP_MIN` 改成 1，
并把 `vision_inspection/vision/main.cpp` 里的 `sudokuLapOk` 门控去掉（否则 Pi 第一圈
根本不识别 Tag，也就不会发 element=8）。代价是第一圈会跑完整数独识别，CPU 占用增加；
异步 worker 仍在后台，主循迹帧率通常不受影响。

### 曝光

- **不传 `--camera-exposure`**：程序不改驱动曝光，保留当前值（例如之前用
  `v4l2-ctl` 设过的手动 10 ms + gain 6）。
- **传 `--camera-exposure 0`**：显式恢复自动曝光。
- **传 `--camera-exposure N`（N>0）**：程序内锁定手动快门，单位 0.1 ms；
  例如 `--camera-exposure 100 --camera-gain 6` = 手动 10 ms + gain 6。
- 程序用 **V4L2 control ID** 而不是控制项名字：`V4L2_CID_EXPOSURE_AUTO`
  （手动/自动）、`V4L2_CID_EXPOSURE_ABSOLUTE`（快门）、`V4L2_CID_GAIN`、
  `V4L2_CID_EXPOSURE_AUTO_PRIORITY`（动态降帧）。因此
  `auto_exposure` / `exposure_auto`、`exposure_time_absolute` /
  `exposure_absolute` 的名字差异不会再造成 `unknown control`。
- 每个控制项写入后都会 `VIDIOC_G_CTRL` 回读；启动日志会打印实际值、范围和
  `FAILED` 原因（errno/菜单），不会再“静默跳过”。

只想确认曝光是否真的生效，用 `--camera-probe` 单独跑一条命令（不会启动巡线/UART）：

```bash
./vision --camera 0 --camera-mjpg --camera-fps 60 \
  --camera-exposure 100 --camera-gain 6 --camera-probe
```

它会打印每个控制项的实际回读值、流启动后的再次回读，以及 8 帧画面的平均亮度：

```text
[camera] auto_exposure: auto_exposure=1 (range 0..3)
[camera] exposure_time_absolute: exposure_time_absolute=100 (range 1..5000)
[camera] gain: gain=6 (range 0..255)
Camera requested ... auto_exp=1, exp=100, gain=6, dyn_fps=0
[camera] probe: frames=8 mean_luma=118 (0..255)
[camera] probe readback after stream: auto_exp=1, exp=100, gain=6, dyn_fps=0
```

`mean_luma` 太低（例如 <60）就增大 `--camera-exposure`/`--camera-gain`，
太高（例如 >200）就减小；每次改完重新 probe，直到画面亮度合适再跑车。
如果 `probe` 后的回读变成 `auto_exp=3`，说明驱动在流启动时重置了曝光，
把这条日志发我，我再补流启动后的强制重写。

### 不改程序、只跑一条 v4l2-ctl 命令（按 control ID，不会报 unknown control）

`v4l2-ctl` 的 `-c` 支持用 control ID 指定，不依赖
`auto_exposure`/`exposure_auto` 这种名字。先确认采集节点
（`v4l2-ctl --list-devices`，选同时支持 MJPG + 640x480 的那个），以
`/dev/video0` 为例：

```bash
v4l2-ctl -d /dev/video0 \
  -c 0x009a0901=1 \
  -c 0x009a0903=0 \
  -c 0x009a0902=100 \
  -c 0x00980913=6
# 必须回读确认真的写进去了
v4l2-ctl -d /dev/video0 \
  --get-ctrl=0x009a0901,0x009a0902,0x00980913,0x009a0903
```

ID 对照（UVC）：

| ID | 控制项 | 目标值 | 含义 |
|---|---|---|---|
| `0x009a0901` | `V4L2_CID_EXPOSURE_AUTO` | 1 | 手动曝光 |
| `0x009a0902` | `V4L2_CID_EXPOSURE_ABSOLUTE` | 100 | 10 ms（单位 0.1 ms） |
| `0x009a0903` | `V4L2_CID_EXPOSURE_AUTO_PRIORITY` | 0 | 关闭动态降帧 |
| `0x00980913` | `V4L2_CID_GAIN` | 6 | 增益 |

`--get-ctrl` 应回读 `1 / 100 / 6 / 0`。如果它打印的名字是
`exposure_auto` / `exposure_absolute`，没关系，同一个 ID 就是同一个控制项；
如果回读不是目标值，说明节点选错或相机不支持该控制项。这个命令只影响
当前相机寄存器，退出后仍保留；想恢复自动曝光改成 `0x009a0901=3`。
执行前先停掉 `vision`（`sudo pkill -9 -x vision`），避免相机被占用。

### 帧率只有 10 几

先看 `--status` 每秒输出的这一行：

```text
fps=... capture_ms=... processing_ms=... sudoku_ms=...
```

按瓶颈分：

| 现象 | 原因 | 处理 |
|---|---|---|
| `capture_ms` 高、`processing_ms` 低 | 相机/USB/格式没到 60 | 看启动行 `Camera requested ... reported ... fourcc=... fps=...`；`v4l2-ctl -d /dev/video0 --list-formats-ext` 确认 MJPG 640x480 是否支持 60；不支持就用 30 |
| 启动行 `fourcc=YUYV` | MJPG 没生效 | 相机拒绝 MJPG 或模式不支持；换 YUYV 30/15 或换相机 |
| `processing_ms` 高 | 主循环 CPU 不够 | `--obstacle-every` 改 2/3；去掉 `--single-edge-arc-extend`；`--sudoku-every` 改 3/4 |
| `sudoku_ms` 高、且 F407 没发 STATUS | 数独 worker 抢 CPU | 现在没 STATUS 不跑；台架测试不要加 `--vision-uart` |
| 两个 `vision` 同时跑 | 相机/UART 被占用 | `sudo pkill -9 -x vision`，只留一个 |

另外，`--yellow-bezier-steer` 只在黄障出现时才额外计算；没有黄障时它不会持续拖慢主循环。

### 启动后应看到

```text
[link] F407 state=BOUND session=0x........
[sudoku] tags=0,1,2,3
[sudoku] tile0 found cells=... conf=... streak=2/2 confirmed
...
fps=30 capture_ms=... processing_ms=... sudoku_ms=...
```

`BOUND` 之前不要发车；F407 发车页应显示“视觉: 已开启”。

## 横向误差 / 航向误差

图像端**现在会输出**：

- `--publish-curvature` 打开曲率观测；
- `publishPose` 默认 `true`（没加 `--no-pose`），会发 TYPE=1：
  - bit0 `lateralMm`：车体参考点相对选中中线的横向误差，左正；
  - bit1 `headingMrad`：选中中线在车体处的切向航向误差；
  - bit5 `trackCurvatureMilli`：近端预瞄点处沿控制中线拟合出的道路几何曲率（TYPE=1 v2，不含横偏纠偏分量）。
- 普通双边赛道视觉默认输出入弯内切赛车线（最大内移 10.0 cm，按曲率 0.060 m² 比例平滑（0.20 m 半径平滑）），bit5 与转向曲率均按该线计算；环岛/十字/补线/单边/黄障仍用原中线。
- **H21 抓地上限 10 m/s² 目标配置（50 Hz 视觉 / 40 ms 延迟）**：预瞄 120 px、`a_lat_limit=9.50`、回退航向锁 Kp=10.0、角速度环 Kp=5.0 / Ki=2.5 / Kd=3.0，仿真纵向加速上限 `car_accel=5.0 m/s²`（0.5g，低于抓地 10）。此时圈速约 18.70 s、赛道均速（48.893 m/圈速）2.615 m/s、off=0、最大横向误差约 0.114 m；若纵向加速仅 2.5 m/s²，均速上限约 2.58 m/s。

- **MPC 模式（默认开启）下 bit0/bit1 会被关闭，防止 F407 切回位置环；bit5 仍继续发送。**
  F407 只用 bit5 做弯道速度分档和降速规划，绝不能用 bit2 转向指令判断弯道——
  bit2/MPC 输出包含横向偏差纠偏分量，车贴边时直道也会出现很大曲率而误减速。
  远端预瞄曲率（bit6）同样改由中线上远端采样点的几何曲率计算，不再混入车辆横向偏差。
- 姿态来自 `bird::calculateRoadPoseError(selectedCenter, vehiclePoint, metersPerPixel)`，
  是**车体处的横偏/切向角**，不是 Pure Pursuit 预瞄点的 `lateralError`，两者不能混用。
- 只有主曲率门禁通过且不是单边估计时才发 pose。`--single-edge-trusted` 把单边帧
  按实测语义发送（不带 bit4），所以单边帧也会发 pose；`--single-edge-send`（bit4）
  会抑制 pose。
- 用 `--status` 看终端里的 `wire_lat_mm` / `wire_hdg_mrad`；没有这两行说明
  `LateralValid/HeadingValid` 没置位，先查曲率门禁/中线是否有效。

上车前一定用左右各 5 cm 的物理偏移验证 bit0 的符号和 F407 的 `est_lateral_m`
方向一致，再开纯 Stanley；符号反了会越偏越打。

## 需要按实车改的编译期常量（CODE/Track_Fsm.h）

| 常量 | 默认 | 用途 |
|---|---|---|
| `TRACK_START_LINE_OFFSET_M` | 0.0 | 起步点到起跑斑马线的距离 d0，米；终点里程兜底用 |
| `TRACK_ZEBRA_REAR_M` | 0.20 | 参考点到车尾最外沿，米；卷尺量 |
| `TRACK_ZEBRA_CROSS_MARGIN_M` | 0.05 | 完全过线余量，米 |
| `TRACK_ZEBRA_LAP2_RATIO` | 0.75 | 第二/第三次过线的最小圈长比例（约 41.3 m） |
| `TRACK_ZEBRA_SLOW_ENABLE` | 0 | 默认 0：斑马线只计圈，不减速 |
| `TRACK_SUDOKU_TRIGGER_DIST_M` | 2.20 | Tag 距离小于该值进入数独区，米 |
| `TRACK_SUDOKU_SPEED_MPS` | 0.35 | 数独区限速，m/s |
| `TRACK_SUDOKU_HOLD_DIST_M` | 1.00 | 数独区保持低速的里程，米 |

## 常用变体

```bash
# 只调视觉、不接车
./vision --camera 0 --camera-mjpg --status

# 录一份 CSV/PNG 回放（输出目录必须不存在）
./vision --camera 0 --camera-mjpg --vision-uart /dev/ttyS5 --race \
  --output /tmp/run-$(date +%s) --save-every 10

# 远程看图（占带宽/CPU，正式跑别开）
./vision --camera 0 --camera-mjpg --vision-uart /dev/ttyS5 --race --tcp --status
```

Orange Pi Zero 3 的 26 针排针使用 UART5（物理 8 脚 TX、10 脚 RX）。使用官方 Linux 6.1 镜像时，运行前先用 `stty -F /dev/ttyS5 -a` 确认串口可用。如果出现 `Input/output error`，在 `sudo orangepi-config` 的 System → Hardware 中启用 `ph-uart5`，保存并重启。[Orange Pi Zero 3 用户手册](https://uelectronics.com/wp-content/uploads/2026/01/OrangePi_Zero3_H618_user-manual_v1.3.pdf#page=142)

### TCP 图传窗口名称对照（端口 9000）

| 窗口名称 | 分辨率 | 显示内容 |
|---|---|---|
| `maze` / `dashboard` / `hud` / `sim` | `1000×528` | **默认仿真级复合仪表盘**：顶部全宽遥测栏 + 左 640×480 真彩色原视角（含补线/路障/斑马线/AprilTag）+ 右上鸟瞰 IPM 与虚拟车道 + 右下 6×6 实时数独盘面与控制条形仪 |
| `pov` | `640×480` | 纯真彩色原视角叠加画面（更低带宽） |
| `bird` | `640×640` | 单独鸟瞰 IPM 画面 |
| `Camera` / `mask` / `blue` / `obstacles` | `640×480` | 原始彩色图 / 白路掩膜 / 蓝底掩膜 / 路障检测图 |
