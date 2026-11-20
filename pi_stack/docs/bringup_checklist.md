# 真机 bring-up 清单（11-17 → 11-26）

> 每一条都写清：**做什么 / 命令 / 期望输出 / 不对时改哪个文件**。
> 从上往下做，不要跳。前 5 步没全绿，后面的定位和任务全都不作数。
> 桌面自检可以一直用 `python3 tools/preflight.py`（不加 `--move` 不动车）。

时间预算：第 0–5 步约 4 小时（含找工具），第 6–7 步约 2 小时，第 8 步之后是场地时间。

---

## 0. 上电前的接线（20 min，唯一有烧硬件风险的一步）

- [ ] **310 电机两个插头**：白插头 → 控制板（编码器+驱动），黑插头 → 电机本体。
      接反会烧控制板，`03. Group Projects Materials.pdf` 第 4 页有图。
- [ ] 四个电机插到 M1/M2/M3/M4 的顺序：**M1=左前、M2=左后、M3=右前、M4=右后**
      （见 `chassis_firmware/components/car_motion/car_motion.h` 的速度轮映射）。
- [ ] MG996 插 `servo_s1`，**先别装舵盘**，等第 5 步确认 90°/50° 的方向再说；
      装反会把剪叉顶死在限位上（限位 −90…100，见 `components/servo/servo.h:19`）。
- [ ] MS200 雷达 4pin 接控制板雷达口；Camera Module 3 排线**金手指朝板内、卡扣压紧**。
- [ ] 电池 XT60 最后接；接之前用万用表看电压 > 11.0 V（3S）。

> 期望：没有任何一步需要用力。插不进就是插错了。

---

## 1. 网络与 micro-ROS agent（30 min）

- [ ] 板子上电，等 15 s，在笔记本上看 WiFi 里有没有板子的 AP（或让它连到同一路由器）。
- [ ] **先确认三方在同一网段**（换了网络必做，这条最容易忘）：
  - 笔记本：`ipconfig`（Windows）/ `ip a`（Linux）看当前 IPv4，例如 `192.168.43.174`；
  - Pi：`hostname -I`，且能与笔记本互 ping；
  - 板子：`chassis_firmware/sdkconfig` 里 `CONFIG_ESP_WIFI_SSID` 是当前 WiFi、
    `CONFIG_MICRO_ROS_AGENT_IP` **等于笔记本当前那个 IP**（不是文档里的例子），改完 `idf.py build flash`。
  - 三者不在同一网段时，agent 能起来但 `ros2 node list` 永远空。
- [ ] 起 agent（笔记本或 Pi 上，**必须和板子同一网段**）：

```bash
sudo docker run -it --rm -e ROS_DOMAIN_ID=20 \
  -v /dev:/dev -v /dev/shm:/dev/shm --privileged --net=host \
  microros/micro-ros-agent:jazzy serial --dev /dev/ttyUSB0 -b 921600 -v4
```

- [ ] 另开一个终端：

```bash
source /opt/ros/jazzy/setup.bash
ros2 node list        # 期望看到 /YB_Car_Node 或 /micro_ros_... 之类
ros2 topic hz /odom   # 期望 ~50 Hz（>= 20 才算能用）
```

**不对时**：

| 现象 | 原因 | 改哪里 |
| --- | --- | --- |
| `ros2 node list` 空 | 先查 `ROS_DOMAIN_ID`：固件是 20，Pi 的 shell 默认 0，两边不一致时 agent 连上但图里什么都没有（agent 用 `-e ROS_DOMAIN_ID=20`，终端 `export ROS_DOMAIN_ID=20`）。再查 agent IP / 网段 | `chassis_firmware/sdkconfig` 的 `CONFIG_MICRO_ROS_AGENT_IP`，改完重烧 |
| agent 起来但没节点 | 板子 WiFi 没连上 | `CONFIG_ESP_WIFI_SSID/PASSWORD` |
| `/odom` 有但 5 Hz | WiFi 丢包 / agent 参数 | 把 `-v4` 打开看丢包，换 5 GHz |
| 完全连不上 | 板子跑的是别的固件 | 确认烧的是 `chassis_firmware/`（不是 `motor_control_XYR/`） |

---

## 2. 遥控验证：轮子符号（30 min）

先只接一个轮子的电源逻辑，用手扶着车：

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

- [ ] 按 `i`（前进）→ **四个轮子都朝车头方向转**。有一个反 → 那个电机的两根线对调，或改
      `car_motion.c` 里对应轮的符号（`Motion_Ctrl` 四行）。
- [ ] 按 `j`（左转）→ 左轮后退、右轮前进。
- [ ] 按 `u`/`o`（斜走）→ 麦轮应该呈现"左前+右后同向"的组合。

> 这一步过不了，后面 odom 和 Nav2 全部会"看起来对、实际反"。

---

## 3. odom 标定（40 min）

**直行 1 m**：地上贴胶带量 1.000 m，车头顶线。

```bash
ros2 run yahboomcar_bringup calibrate_linear     # 厂商工具
# 或者手动：ros2 topic echo /odom --field pose.pose.position
```

- [ ] 记录 odom 报的位移 `d_odom`，算 `scale = 1.000 / d_odom`。
- [ ] 写进 bringup 参数（`odom_linear_scale_correction`），或直接改
      `chassis_firmware/components/car_motion/car_motion.h` 的 `WHEEL_RADIUS`/`GEAR_RATIO`。

**原地 360°**：

```bash
ros2 run yahboomcar_bringup calibrate_angular
```

- [ ] 让车转整整 4 个 90°（用地砖/胶带做标记），看 odom 报了多少度，算
      `scale = 360 / reported`。
- [ ] 这一步同时验证 `ROBOT_APB`：我们已把它改成 **0.1615**（= 半轴距 0.082 + 半轮距 0.0795，
      来自 `models/7503car/urdf/7503car.urdf`）。如果实测偏差 > 10%，说明轮子实际接地点
      与 CAD 不同，按实测比例再调。

**checklist**：

- [ ] 直行 1 m 误差 < 2 cm
- [ ] 360° 误差 < 5°
- [ ] 走 S 形 3 m 回到起点，横向漂移 < 5 cm

---

## 4. 雷达与相机（30 min）

```bash
ros2 topic hz /scan                 # 期望 ~10 Hz
ros2 topic echo /scan --field header.frame_id
ros2 run rviz2 rviz2                # 加 LaserScan，看墙是不是直的
```

- [ ] 把车放在场地一角，正面离墙 1.000 m：`/scan` 正前方那束应为 1.00 ± 0.02 m。
- [ ] **TF 检查（最容易漏）**：`ros2 run tf2_ros tf2_echo base_link lidar` 必须一直有输出。
      这个变换由厂商 `oradar_lidar` 的 `ms200_scan.launch.py` 发布，本仓库把它从 0.18 m 改成
      **0.0648 m**（= 扫描面离地 0.117 m 减去 base_link 离地 0.0522 m，取自整车 CAD）；
      没有它，`/scan` 进不了代价地图，Nav2 会"有雷达但不动"。
- [ ] 如果左右镜像 → 雷达装反了，在 launch 里加 180° 的 yaw 修正（别改 URDF）。
- [ ] 如果"最近的回波"永远 0.3 m → `laser_min` 设太大，见
      `pi_stack/src/robot_navigation/config/nav2_params.yaml:16,19`。

```bash
ros2 topic hz /camera/image_raw     # 期望 ~15–30 Hz
ros2 run rqt_image_view rqt_image_view
```

- [ ] 画面不过曝、不过暗；二维码在 0.45 m 处能占画面 1/6 以上。
- [ ] 拿一张真牌放在卷尺量好的 0.450 m 处：

```bash
ros2 run qr_scanner qr_node --ros-args -p qr_side:=0.05   # 边长按第 6 步实测改
ros2 topic echo /qr_detection
```

- [ ] `fwd` 与卷尺差 < 1 cm，`left` 符号对（牌在车左侧时 `left > 0`）。

---

## 4.9 确认升降桥真的起来了（最容易漏）

```bash
ros2 node list | grep lift_bridge        # 必须有一行
# 如果没有，而且日志里是 `process has died [exit code 127]` +
# `/usr/bin/env: 'python3\r': No such file or directory`，
# 那是这个文件带着 Windows 换行符被拷过来的：
#   sed -i 's/\r$//' ~/7503_GroupProject/pi_stack/src/robot_bringup/scripts/lift_bridge.py
# 或者跑一遍 `bash install.sh --no-build`，它现在会先统一换行符（FIX_NOTES §23）
ros2 topic echo /lift_state --once       # 手动发一条：ros2 topic pub --once /lift_cmd std_msgs/String "{data: up}"
```

`lift_bridge` 曾经被 `publish_odom_tf` 这个 odom 开关连坐，默认配置下不起，
表现是"对接成功、抬升无响应、整架 abort"。现在由独立参数 `start_lift`（默认 true）控制。

## 5. 升降（20 min）

```bash
ros2 run robot_bringup lift_bridge.py      # 或随 bringup launch 起来
ros2 topic pub --once /lift_cmd std_msgs/String "data: 'up'"
ros2 topic echo /lift_state                # 期望回 'up'
```

- [ ] 顶升到顶时货架**离地 ≥ 20 mm**，且剪叉没到机械限位（听声音）。
- [ ] 放下后货架四脚同时着地，没有一侧悬空。
- [ ] `lift_bridge.py:29-30` 的 `s1_up 90 / s1_down 50` 是按舵机 0–180° 的中间位置写的；
      实际装好后若"上不去/下不来"，先改这两个角度，别改机械。

---

## 6. 量那 11 个数 → 改配置（40 min）

| 数 | 怎么量 | 量完改哪里 | 现在用的假设值 |
| --- | --- | --- | --- |
| 二维码边长 | 卡尺量黑框外沿 | `camera_qr.launch.py` 的 `qr_side` | 0.050 m |
| 货架腿内净宽 | 卷尺，左右腿内侧 | `game_params.yaml` 的接近位姿（> 车宽 0.194 + 0.02） | 0.31 m |
| 升降行程 | 地面到托板下沿，顶起前后各一次 | `lift_bridge.py` 角度 / `mission_supervisor` 的时间 | 未知 |
| 货架内净高 | 地面到上面板下沿 | 与机器人 180 mm 限高比 | 未知 |

> 打印版：`pi_stack/docs/field_measurement_sheet.md`（11 项 + 填哪里 + 填完自检）。
| 四个架中心 | 卷尺从场地内角量 (x, y)，每个架量两个角取中 | `python3 tools/make_game_params.py` 的 `RACK_CENTRES` | 图纸量测 ±25 mm |
| **码牌横向偏移（逐架）** `rack_<k>_qr_offset_y` | 每个架分别量：牌面中心到架子长轴中线的距离，沿 +y 为正、−y 为负 | `game_params.yaml` 的 `rack_a_qr_offset_y` … `rack_d_qr_offset_y`；四个都填了才不用全局值 | 0（照片看 37% 与 47% 两架不同，**每架单独填**） |
| 码牌横向偏移（全局兜底）`qr_offset_y` | 只想填一个数时用它 | `make_game_params.py` 的 `QR_OFFSET_Y` | 0 |
| **码牌中心离地高** | 卷尺，牌中心到地面 | 仿真 `tests/sim_harness.py` 的 `PLATE_Z`；也决定"最近能在多远处看见牌" | 0.2325 m。**这个数最要紧**：相机光心离地只有 0.132 m 且水平朝前，牌越高等价于"必须站得越远"——牌 0.2325 m 时 0.27 m 以内就出画了（节点已加自动退让，但站位仍按 0.35 m 设计） |
| 入架台阶 | 架子底下那块黄色**是地面贴纸**（现场已确认），架子四条腿直接落地 → 没有台阶 | 仿真按平地即正确，不用改 | 0（正确） |
| 架内净高 | 底板上面到顶板下沿 | 剪叉行程够不够把架子抬离地 20 mm | 未知 |
| 轮径 | 卡尺量外径；再推车 10 整圈量总距离 ÷10 得到**有效周长** | `chassis_firmware/components/motor/motor.h` 的 `MOTOR_WHEEL_DIA` / `MOTOR_WHEEL_CIRCLE` | 65.00 mm / 204.2 mm（已按 65 mm 改好） |
| 轴距/轮距 | 卷尺，轮心到轮心 | `car_motion.h` 的 `ROBOT_APB` | 0.1615 m（已改） |

改完必跑：

```bash
python3 tools/make_game_params.py          # 会打印 layout 间隙表，负值就是撞
python3 tests/test_field_layout.py         # 期望 "rack layout OK"
python3 tests/test_config_contract.py      # 期望 "config contract OK"
python3 tests/test_game_manager_sim.py     # 期望 8/8
```

---

## 7. 建图与定位（60 min）

- [ ] 现场 `slam_toolbox` 建一张图，或者用 `python3 tools/make_field_map.py` 生成标称图。
- [ ] 两图叠一起看：墙的位置差 > 5 cm 就场地和图纸不一致，以**现场图**为准。
- [ ] AMCL 初始位姿给 `(2.72, 1.00, π)`（起点），看粒子云是否收敛到 < 10 cm。
- [ ] 手动把车推到每个货架前，看 `/amcl_pose` 与卷尺量的位置差；> 3 cm 就别指望
      纯定位对位，必须靠二维码（当前流程本来就是靠它）。

---

## 8. 端到端（每次练习都做）

```bash
bash src/robot_bringup/scripts/start_robot.sh      # 雷达/相机/odom_tf/lift
bash src/robot_bringup/scripts/start_match.sh      # 任务状态机 + Nav2
# 桌面看分数：
bash src/robot_bringup/scripts/start_match.sh --desk --supervisor
```

- [ ] 一次完整跑通 4 架，记录：总时长、每架送达时刻、撞墙次数、有没有跳过货架。
- [ ] 目标：**< 150 s**（仿真 109 s，留 40 s 给真机打滑和 WiFi 抖动）。
- [ ] 出问题先看 `/mission_result`（`ros2 topic echo /mission_result`），它给的是终止原因。

---

## 9. 交付前（11-24 之后只改配置）

- [ ] 代码冻结，仓库打 tag `submission`。
- [ ] Pi 的 SD 卡做镜像备份（`dd` 或 Win32DiskImager），镜像存两份。
- [ ] SolidWorks **pack-and-go** 的 zip（同学做）+ 程序 zip（`git archive`）。
- [ ] 报告与 PPT：素材在 `projects/sim_videos/`（六段视频 + 海报）与
      `pi_stack/docs/FIX_NOTES.md`（15 节时间线）。
- [ ] 工具箱：塑料箱、显示线、Pi5 27W 电源、备用电池、螺丝刀、卷尺、备用二维码牌。
