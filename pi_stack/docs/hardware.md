# 硬件清单与固件归属

这份文件回答三个现场最容易被问住的问题：**车上到底装了什么**、**烧的是哪版固件**、**odom 的刻度该在哪里标定**。
内容来自课程材料 `projects/project_docs/3. Group Projects Materials.pdf` 与厂商仓库 `projects/MicroROS-Board/`。

## 1. 课程发的硬件（BOM）

| 部件 | 型号 / 备注 |
| --- | --- |
| 主控扩展板 | **Micro-ROS Controller Board for Raspberry Pi 5**（Yahboom）：ESP32-S3 协处理器、4 路编码器电机驱动、2 路 PWM 舵机、1 路雷达接口、6 轴 IMU，**出厂预装 micro-ROS 固件**，同时给 Pi 5 供 5.1 V / 5 A |
| 上位机 | Raspberry Pi 5 8 GB + 散热风扇 + 32 GB 卡 |
| 相机 | **Camera Module 3** + 排线（本项目的二维码识别用它） |
| 雷达 | **MS200** + 转接板（`oradar_lidar` 驱动） |
| 驱动轮 | **65 mm 麦克纳姆轮** ×4 + 310 电机转接件 |
| 电机 | **310 DC Encoder Motor** ×4 |
| 舵机 | **MG996（180°）**，接在板上 `servo_s1`，本项目用它做升降（`lift_bridge.py` 里 `s1_up 90 / s1_down 50`） |

接线警告（材料原文）：310 电机的**白色插头接控制板、黑色插头接电机**，接反会烧控制板。

## 2. 烧的是哪版固件

板子出厂就带 Yahboom 的 micro-ROS 固件，走 WiFi-UDP 与树莓派上的 agent 通信：

```bash
sudo docker run -it --rm -v /dev:/dev -v /dev/shm:/dev/shm --privileged \
  --net=host microros/micro-ros-agent:jazzy serial --dev /dev/ttyUSB0 -b 921600 -v4
```

仓库里两份底盘代码的分工，别搞混：

| 路径 | 是什么 | 比赛用吗 |
| --- | --- | --- |
| `chassis_firmware/` | ESP-IDF + micro-ROS 的固件工程，**与板子里预装的是同一血统**；发布 `/odom`、`/rpms`，订阅 `/cmd_vel`（含 `linear.y`）、`/set_pwm`、`/set_rpm`、`/set_pid`，带 500 ms `cmd_vel` 超时与 `rmw_uros_sync_session` 对时 | **是** |
| `motor_control_XYR/` | 组里照厂商基础教程写的四份 Arduino sketch（`single_motor_pwm` → `single_motor_pid` → `four_motors_pid` → `mecanum_cmd_vel`），只发 `/rpms`、没有 `/odom`、没有升降、没有超时 | 否，台架调参用 |

所以：**如果车上还能连上 agent 并看到 `/odom`，说明跑的是 `chassis_firmware` 这一版**；如果只有 `/rpms` 没有 `/odom`，那就是 Arduino 那版，得先刷回去。

底盘几何常量在 `chassis_firmware/components/car_motion/car_motion.h`：

```c
#define ROBOT_WIDTH  (0.159f)   // 2 * 0.0795，轮距
#define ROBOT_LENGTH (0.164f)   // 2 * 0.082，轴距
#define ROBOT_APB    (0.1615f)  // 半轴距 + 半轮距 = 0.082 + 0.0795
```

`ROBOT_APB` 直接影响正逆解：写成 Yahboom 默认的 0.115 会让 odom 转角**虚报 1.40 倍**（发同样的角速度，车实际只转 0.71 倍），闭环转 180° 会提前停。

## 3. odom 刻度在哪儿标定

厂商教程 `projects/MicroROS-Board/05. Robot basic course/` 给了现成流程，**不要自己发明**：

1. 起 agent（上面那条 docker 命令），车开机连上。
2. 线速度：`ros2 launch yahboomcar_bringup yahboomcar_bringup_launch.py` → `ros2 run yahboomcar_bringup calibrate_linear` → `ros2 run rqt_reconfigure rqt_reconfigure`，调 `odom_linear_scale_correction`，让"命令直行 1 m"与卷尺量出来的一致。
3. 角速度：同法跑 `calibrate_angular`，调 `odom_angular_scale_correction`，让"命令转 360°"与地上贴的角度一致。
4. 源码参考：`/home/yahboom/yahboomcar_ws/src/yahboomcar_bringup/`（`calibrate_linear.py`、`calibrate_angular.py`）。

标定前先把 `ROBOT_APB` 改对，否则标定系数会把几何错误一起吸收掉——换场地或换底盘就又错了。

## 4. 现场必量的数（与 `RUN_GUIDE.md` §3.4 同一张表）

| 要量的 | 量法 | 量完改哪里 |
| --- | --- | --- |
| 四个货架中心 | 卷尺从场地左下角量 `(x, y)`，二维码面朝起点 | `python3 tools/make_game_params.py --centres "A:x,y;B:x,y;C:x,y;D:x,y"` |
| 二维码边长 | 卡尺量黑框外沿 | `qr_side`（相机节点参数） |
| 货架腿内净宽 | 卡尺量两条前腿之间 | 与车宽 0.194 m 比较，小于 0.24 m 就要改 `target_width` |
| 轮径 | 卡尺量轮子外径 | 固件 `WHEEL_RADIUS` / Arduino `WHEEL_RADIUS` |
| 半轴距 / 半轮距 | 量四个轮心 | `ROBOT_APB = 半轴距 + 半轮距` |
| 升降行程与中心 | 卷尺量抬起到位时托板高度 | `lift_cmd` 的 `s1_up` 角度 |

## 轮子周长：固件里最容易错的一个常数（2026-11-17 已修）

`components/motor/motor.h` 原来写 `MOTOR_WHEEL_CIRCLE (150.8)`，那是 Yahboom 原厂
**48 mm** 小车的轮子。我们这台车是 **65 mm 麦轮**（`03. Group Projects Materials.pdf`
与 `models/7503car/meshes/M_wheel.STEP` 量的 65.00 mm 外径），周长应为 **204.2 mm**。

影响链：`motor.c:67` 用 `MOTOR_WHEEL_CIRCLE / MOTOR_ENCODER_CIRCLE / MOTOR_PID_PERIOD`
把脉冲换成 m/s。周长少 26% ⇒ **odom 报的里程只有实际的 0.739 倍**，Nav2 会一路冲过目标，
AMCL 会把粒子往错误方向拉。仿真里看不到（仿真用 `v*dt` 积分），只有真车会犯。

现在的值：

| 常数 | 值 | 依据 | 复核方式 |
| --- | --- | --- | --- |
| `MOTOR_WHEEL_DIA` | 65.0 mm | Materials.pdf + `M_wheel.STEP` | 卡尺量外径 |
| `MOTOR_WHEEL_CIRCLE` | 204.2 mm | π × 65 | 贴胶带做记号推 10 圈，总距离 ÷ 10 |
| `MOTOR_ENCODER_CIRCLE` | 1040 | 13 PPR × 1:20 × 4 倍频 | 手转 10 圈看计数是否 10 × 1040 |

`tests/test_config_contract.py` 现在守着这三条：周长必须等于 π×直径 ±2 mm、直径必须是
65 mm、每圈脉冲必须是正整数，改错立刻报红。

## 相机内参：`/camera/camera_info` 没标定时会怎样

`qr_scanner/qr_node.py` 的 `_on_info()` 只在 `k[0] > 1` 且 `k[4] > 1` 时采用 K，
否则回退到 `hfov`（默认 1.0 rad ≈ 57°）。回退时节点会打一条 `warn`
（只打一次），提示你"内参不可用，正在用 FOV 估算"。

两条都要量：

- **真实水平 FOV**：左右各放一个标志物，量能同时进画面的最大夹角。Camera Module 3
  标准版标称 66°（1.15 rad），和默认的 57° 差 9%，在 0.6 m 处就是 9 cm 的横向误差。
- **棋盘格标定一次**：给出真实的 `fx, fy, cx, cy`，写进 launch 的 `camera_info_url`。
  标定之后距离误差比 FOV 估算小一个量级（仿真里 0.45 m 处 fwd 误差 0.9 cm，是理想内参）。

### 怎么标（`pi_stack/tools/camera_calibrate.py`）

棋盘格：`assets/calibration/chessboard_9x6_25mm_A4.png`，**9×6 内角、25.0 mm 方格、A4**。
打印时必须 **100% 比例**（打印对话框里关掉"适应页面"），打出来后用钢尺量一个方格：
不足 25.0 mm 就把实测值传给 `--square-mm`，否则焦距会按比例偏掉。

**没有打印机**：用 `assets/calibration/chessboard_8x6_screen.png`（7×5 内角、8×6 格，图上自带一条"必须是 100 mm"的标尺条）。

1. 浏览器打开，`F11` 全屏，**100% 不缩放**；
2. 量那条标尺：正好 100 mm → 方格就是 **29.1 mm**；量出来是 92 mm 就是 `29.1 × 92 / 100 = 26.8 mm`；
3. 屏幕亮度调到最高、别让反光进镜头、别贴太近（< 12 cm 会拍到像素栅格与摩尔纹，15–40 cm 最稳）。

```bash
# 1) 举着板子在相机前晃 30–60 秒：远近都来一遍、四角都要、倾斜 30–45°、别出画
python3 pi_stack/tools/camera_calibrate.py --capture 40

# 2) 拟合，写 ~/.ros/camera_info/camera.yaml（camera_ros 默认就读这个）
python3 pi_stack/tools/camera_calibrate.py --calibrate
```

关键看两个数：`RMS reprojection error` 要 **< 0.6 px**（大于这个数就重拍），
`fx, fy` 两个应相差 < 1%。写完重启 `camera_node`，`/camera/camera_info` 就有真 K 了，
`qr_node` 不再打 `falling back to hfov`。

合成图自检（不用相机就能验工具本身）：用 12 张透视变换过的棋盘格图跑 `--calibrate`，
真值 `fx=1500` 时恢复出 **1500.17 / 1500.58**，`cx,cy = 643.9 / 361.3`（真值 640/360），
RMS 0.20 px。

## 整车实测（2026-11-18 上传的 CAR CAD）

来源：组仓库 `model-URDF/`（`CAR_Assembly.SLDASM` + `URDF/7503car`，含 11 个 link 的 URDF 与 STL/DAE 网格）。
用 `pi_stack/tools/measure_cad.py` 与一个临时脚本把每个 link 的网格包围盒搬到 `base_link` 坐标系后得到：

| 量 | 值 | 取自 | 落到哪里 |
| --- | --- | --- | --- |
| 地面相对 `base_link` | **−0.0522 m** | 轮心 z −0.01975、轮半径 0.0324 | 所有"离地高度"都要减去它 |
| 轮径 / 轮宽 | **64.88 / 35.0 mm** | `Link_wheel_*.dae` | `MOTOR_WHEEL_CIRCLE` 204.2（按名义 65） |
| 轮心 | x ±0.082、y ±0.0795、z −0.01975 | URDF `wheel_*` joint | `ROBOT_APB` 0.1615 |
| 外廓（含轮） | **229 × 189 mm** | base_link 200×138 + 轮外沿 | `FOOT_HX/FOOT_HY` 0.1244/0.1045（含 1 cm 余量） |
| 最高点 | **175 mm**（`lift_reference_link` 顶面） | 0.1226 − (−0.0522) | 规则限 180 mm，**只剩 5 mm** |
| 相机光心 | **(0.1086, 0, 0.0795)**、离地 **132 mm**、光轴 = `+x`，**pitch 0** | `camera_link` (0.1, 0.0125, 0.094) + `camera_optical_frame` (0.00855,−0.0125,−0.0145)、rpy (−90,0,−90) | `camera_forward` 0.1086；仿真 `CAM_Z/PITCH` |
| 雷达扫描面 | (0, 0, 0.0648)、离地 **117 mm**、装在**车体中心** | `lidar_link` z 0.038 + `laser_frame` z 0.0268 | `ms200_scan.launch.py` 的静态 TF |
| 升降托板 | **117.5 × 104 mm**，中心 (−0.005, 0)，静止时顶面离地 175 mm | `lift_reference_link.STL` | 判断能不能托住 350×140 的货架 |

### 两个直接后果

1. **相机比原来以为的低 38 mm，而且是水平看**（原来按 170 mm + 上仰 5.7° 建模）。
   货架二维码牌中心在 0.2325 m 时，牌在 0.27 m 以内就出了画面顶部 —— 也就是说
   **站位比 0.30 m 更近就瞎**。已改：接近站位 0.30 → **0.35 m**、仿真竖直视场闸门
   0.30 → **0.40 rad**（真实 CM3 竖直半视场 0.454 rad，留 12% 余量），并给节点加了
   "看不见就后退 0.11 m 再看一次"（`dock_backoff_*` 三个参数）。
2. **雷达 TF 原来写的是"离地 0.093 m"，但静态 TF 是相对 `base_link` 的**，应当填
   0.0648 m。差 28 mm 会让 `/scan` 整体偏一层，代价地图里墙的位置跟着偏。

## 比赛供电方案（2026-11-22 结论）

现场不能插墙电，Pi 5 峰值约 20–25 W（5 V 侧 4–5 A），**不能**从扩展板的 5 V 引脚取电
（实测空载 4.92 V、满载 4.72–4.80 V，跌破 4.63 V 就断电，见 `FIX_NOTES.md` §35/§36.2）。
三个可行方案，按推荐顺序：

| 方案 | 接线 | 优点 | 代价 |
| --- | --- | --- | --- |
| **A. 独立 5 V/5 A buck**（推荐） | 电池 7.4 V → buck（5.1 V / ≥5 A）→ Pi USB-C；电池 → 扩展板 → 电机/舵机 | 一块电池、最轻、是这套硬件的本来设计 | 要焊/压线，输出并 1000 µF，18 AWG 短线，必须共地 |
| **B. USB-C PD 充电宝** | 充电宝（5 V/5 A，≥30 W，20 Ah）→ Pi USB-C | 免焊、零风险、随时可换 | 多 300–400 g，要固定 |
| **C. 只用低功耗档跑** | 仍走扩展板 5 V | 不改硬件 | 实测仍会掉（4.80 V 就断），**不可靠，只能当兜底** |

验收（每次改完接线都做一次，3 分钟）：
1. `vcgencmd pmic_read_adc | grep EXT5V` 空载 **≥ 4.95 V**；
2. 跑 `start_match.sh --bench --low-power --supervisor` 全 4 架，全程 `power_watch.py` 记录
   `min(EXT5V) ≥ 4.80 V`；
3. 结束后 `vcgencmd get_throttled` 仍为 **0x0**（出现 0x50000 说明中途欠压过）。

### 一块电池同时供 Pi 与底盘（2026-11-22）

可以，做法是**电池后并联两路**，各走各的变换器：

```
              ┌── 扩展板 (7.4 V 输入) ── 电机 M1..M4 / 舵机 S1   ← 原样不动
电池 7.4 V ───┤
(XT60/T 插)   └── 5 V/5 A buck (输出 5.1 V) ── Pi 5 USB-C        ← 新增
                     │ 输出并 1000 µF、输入并 470 µF、串 5 A 保险
```

四条必须遵守：
1. **Pi 只能有一个 5 V 来源**。现在 Pi 的 5 V 是从扩展板排针来的 —— 加了 buck 之后
   必须**断开那条排针供电**（不插那几根 5 V/GND，或剪断），否则两个 5 V 源对着灌电流。
2. **先调压再接 Pi**：buck 空载调到 5.10 V（±0.05），带 5 Ω/10 W 假负载复测一次，再接 Pi。
   直接接上再调压，调压瞬间的过冲会打坏 Pi。
3. 线：18 AWG、≤30 cm、正负绞在一起；输出端 1000 µF 低 ESR 电解靠近 Pi 的插头。
4. 保险：电池正极串 7.5 A  blade 保险，Pi 支路串 5 A。

选件（按省事程度）：
- **最省事**：Geekworm X1201/X1202 之类"Pi 5 UPS/供电模块"（6–18 V 进、5.1 V/5 A 出、带 USB-C），
  直接接电池即可，有软启动；
- **最通用**：RC 用的 **5 V/5 A UBEC**（2–6S 输入，带滤波与软启动），比 XL4015 模块稳；
- **要自己搭**：XL4016/SZBK07 这类 ≥5 A 的 buck 模块 + 上面的电容保险。

验收：空载 `EXT5V ≥ 4.95 V`；跑完 4 架后 `get_throttled = 0x0`；`power.csv` 里 `min(EXT5V) ≥ 4.80 V`。

## 升降舵机：怎么现场定两个角度

舵机装在齿条上，`S <angle>` 直接给角度（固件限幅 `-90 … +100`）。两个数要现场定：

```bash
# 1) 扫一遍，看哪一端是"抬到顶"
for a in 100 80 60 40 20 0 -20 -40 -60 -80; do printf "S %d\n" $a > /dev/esp32; echo "S $a"; sleep 1; done
# 2) 把看到的两个角度写进参数（serial_base / lift_bridge 都是这两个）
ros2 run robot_bringup serial_base --ros-args -p s1_up:=<抬顶角度> -p s1_down:=<落底角度>
```

默认值 2026-11-22 改为 **`s1_up: -70`、`s1_down: 95`**（现场反馈此前 90/50 方向相反、行程也不够）。
判据：抬到顶时托板要把货架抬离地面 15–25 mm，且**不要听到舵机堵转的嗡嗡声**（那说明超出机械行程，把角度往回收 5–10°）。
