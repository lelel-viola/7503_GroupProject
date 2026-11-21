# 运行指南（修改后的完整版）

适用：树莓派 5 + ROS 2 Jazzy（你们现有环境），ESP32 底盘固件。
改了什么、为什么：见 [`pi_stack/docs/FIX_NOTES.md`](pi_stack/docs/FIX_NOTES.md)。

## 0. 先看这个：哪些验证过，哪些没有

| 内容 | 状态 |
| --- | --- |
| 状态机按 **A→B→C→D 字母序**取货（课程强制，见 FIX_NOTES §19；`make_game_params.py` 与 `test_config_contract.py` 都会拒绝非字母序）、钻进货架、抬起、送到槽位、放下、倒出 | ✅ 假世界 8 场景 + 蒙特卡洛 26 项断言全通过（真代码，假 ROS/Nav2/相机） |
| Nav2 / AMCL 按麦轮全向配置（`OmniMotionModel`、`max_vel_y 0.20`）、footprint 用实测矩形 | ✅ `tests/test_config_contract.py` 守着；改回差速、改大 footprint 都会报红 |
| 二维码解码 + 距离/偏移（`solvePnP`） | ✅ 合成图测过，0.45 m 内误差 < 1 cm（5 cm 的码，640x480） |
| 货架坐标、左右、二维码边长、升降方向、车宽 vs 货架腿间距 | ⚠ **估计值，必须现场核对**（第 3 节） |
| 固件改动（超时、时间同步） | ⚠ **没编译过**，请你们编译烧录（第 4 节） |
| 真实 Nav2 / AMCL / 雷达 / 相机 / 升降 | ⚠ 没在真机上跑过 |
| 发行版 | **Jazzy**（Pi 5 / Ubuntu 24.04）。仿真与 `ros_graph_check.md` 是在 WSL 的 Humble 里验证的，包名与节点名一致 |

## 1. 装到树莓派

代码就在这个仓库的 `pi_stack/` 里，**不要再去解压任何 zip**：根目录那个 `7503_GroupProject-fixed.zip` 是 11-12 的
旧快照，已经被 `pi_stack/` 里的版本全面超过（坐标、footprint、全向横移、背面举架、路径优化都不在里面）。

```bash
cd ~/7503_GroupProject-main                       # 或者你们 clone 的位置
rsync -a pi_stack/src/ ~/lidar_ros_ws/src/        # 四个包；工作区里是软链接的话直接改仓库也行
rsync -a ros2_ws/src/oradar_ros/ ~/lidar_ros_ws/src/   # 雷达驱动（包名 oradar_lidar），robot_bringup 会 launch 它

source /opt/ros/jazzy/setup.bash
cd ~/lidar_ros_ws
colcon build --symlink-install --packages-select qr_scanner robot_bringup game_manager robot_navigation
source install/setup.bash

# start_match.sh --supervisor 从这个固定位置找脚本，所以必须先拷过去
mkdir -p ~/dase7503/logs
cp ~/7503_GroupProject-main/pi_stack/tools/mission_supervisor.py ~/dase7503/
```

没有新增系统依赖（`tf2_ros`、OpenCV、numpy 都已在 Jazzy 桌面版里）。

## 2. 先在桌面上跑一遍（不接底盘）

```bash
~/lidar_ros_ws/install/robot_bringup/lib/robot_bringup/start_match.sh --desk --supervisor
```

`--desk` 用 `fake_base` 代替底盘，`--supervisor` 自动注入 START / RACKx / END。你应该看到：

* 状态依次 `DRIVE_TO_RACK → WAIT_RACK_QR → DOCK_RACK → LIFT_UP → DRIVE_TO_DEST → DOCK_SLOT → LIFT_DOWN → EXIT_SLOT`，重复 4 次；
* 日志里 `no QR geometry ...; docking on the nominal rack centre`：桌面上没有真的二维码几何，所以对位走"名义中心"。这是正常的；
* 最后 `score 20`。

对照旧行为：`start_match.sh --desk --supervisor --no-docking`（在接近点直接抬升）。

## 3. 上机前必做的 3 件事

### 3.1 量货架，重新生成参数（最重要）
货架是 140 x 350 mm 的龙门架，二维码朝起点一侧。按 `pi_stack/docs/field_day_checklist.md` 第 5 节：
先确认"站在起点区面向目的区，A、D 在左手边"，量 4 个货架中心，然后

```bash
cd ~/7503_GroupProject-main/pi_stack
python3 tools/make_game_params.py --centres "A:1.334,0.321;B:1.935,1.610;C:1.135,1.460;D:1.835,0.621"
#                                  ↑ 这是从课程图纸量出来的标称值，现场必须换成卷尺量到的值
# 它会写 src/game_manager/config/game_params.yaml，并打印车体与墙/货架的间隙表（出现 COLLIDES 要先处理）
rsync -a src/game_manager/config/ ~/lidar_ros_ws/src/game_manager/config/    # 同步到工作区（用了软链接就不需要）
```

### 3.2 量二维码边长，校准距离
距离读数与 `--qr-side` 成正比。用尺子量打印出来的**黑白方块部分**（不含白边）。

```bash
~/lidar_ros_ws/install/robot_bringup/lib/robot_bringup/start_match.sh --qr-side 0.05   # 换成你量的值
# 另一个终端：把标签立在相机正前方 0.30 m（尺子量相机镜头到标签表面）
ros2 topic echo /qr_detection --field data
# 打印的是 JSON，看里面的 "fwd"（相机到标签的水平距离，m）和 "left"（偏左多少，m）
```
`fwd` 应约 0.30。偏小就把 `--qr-side` 乘以（真实距离 / 读数），偏大则相反。再检查
`ros2 topic echo /camera/camera_info --once`：`k[0]`（焦距，像素，640 宽时约 500–600）不应是 0。
`qr_node` 只在收不到 CameraInfo 时才用 `--hfov`（默认 1.0 rad）估算焦距，正常不用管。

这个码在 640x480 下 **0.45 m 内**能稳定读（5 cm 的码）；码更小就要把 `make_game_params.py` 里的 `APPROACH_RANGE` 调小。

### 3.3 核对升降方向
台架上（轮子悬空、货架不放）：

```bash
ros2 topic pub --once /lift_cmd std_msgs/msg/String "{data: up}"
ros2 topic pub --once /lift_cmd std_msgs/msg/String "{data: down}"
```
`servo_s1` 默认 up = 90°、down = 50°（来自键盘遥控的 z / c 键）。方向反了或角度不对，改
`pi_stack/src/robot_bringup/scripts/lift_bridge.py` 里 `s1_up` / `s1_down` 的默认值（如果升降用的是 S2，同样改 `s2_*`，`-1000` 表示不动）。
还要确认：`up` 之后货架腿离地至少 2 cm（规则：货架不能碰地面）。

### 3.4 现场必量的 6 个数，量完改哪里

| 量什么 | 怎么量 | 改哪里 |
| --- | --- | --- |
| 货架中心 x/y（4 个） | 卷尺从目的区内壁往起点方向量 x，从左墙往上量 y | `python3 tools/make_game_params.py --centres "A:x,y;..."` 重新生成 |
| 二维码边长 | 只量黑白方块部分，不含白边 | `--qr-side`（默认 0.05 m）；读数与它成正比 |
| 货架腿内净宽 | 两个前腿内侧之间 | 小于 0.25 m 就要降 `v_servo`，并在 `nav2_params.yaml` 的 `FootprintApproach` 里收窄 |
| 轮径 | 卷尺量直径 | `chassis_firmware/components/car_motion/car_motion.h` 的 `WHEEL_RADIUS`；`motor_control_XYR` 里同名量 |
| 轮距/轴距（Lx/Ly） | 左右轮心距、前后轮心距的一半 | `car_motion.h` 的 `ROBOT_WIDTH`/`ROBOT_LENGTH`；`ROBOT_APB` 必须等于 半轴距+半轮距（已按实测改成 0.1615） |
| 升降行程与中心 | 抬起到顶时货架腿离地多少、升降面在 base_link 前方多远 | `lift_bridge.py` 的 `s1_up`；`game_params.yaml` 的 `lift_offset` |

硬件清单（发的是什么、烧的是哪版固件、odom 刻度在哪标定）见 [`pi_stack/docs/hardware.md`](pi_stack/docs/hardware.md)：
车上预装的是厂商 micro-ROS 固件，对应 `chassis_firmware/`；`motor_control_XYR/` 只是台架练习，不参加比赛。
odom 刻度用厂商的 `calibrate_linear` / `calibrate_angular` 标（转 360°、直行 1 m 比对），别自己发明。

## 4. 固件：编译、烧录、验证

```bash
source ~/esp/esp-idf/export.sh
cd ~/7503_GroupProject-main/chassis_firmware
idf.py build flash monitor
```
agent（先开，固件上电才会连；`-e ROS_DOMAIN_ID=20` 必须与固件 `CONFIG_MICRO_ROS_DOMAIN_ID=20` 一致，否则 agent 连上但图里什么都没有）：

```bash
sudo docker run -it --rm -e ROS_DOMAIN_ID=20 \
  -v /dev:/dev -v /dev/shm:/dev/shm --privileged --net=host \
  microros/micro-ros-agent:jazzy serial --dev /dev/ttyUSB0 -b 921600 -v4
```

**也别忘在固件烧录前把 agent 的地址填对**：`chassis_firmware/sdkconfig` 里
`CONFIG_MICRO_ROS_AGENT_IP` 要等于跑 agent 那台机器当前的 IP（换网就变，用 `hostname -I` / `ipconfig` 现查），
`CONFIG_ESP_WIFI_SSID` / `CONFIG_ESP_WIFI_PASSWORD` 是当前那个 WiFi。改完 `idf.py build flash` 才生效。

## 7.6 换成本仓库自建的串口固件（不用 micro-ROS）

板子烧 `serial_firmware/`（见该目录 README），Pi 侧只需一个节点：

```bash
ros2 launch robot_bringup robot_bringup.launch.py serial_port:=/dev/esp32
```

它把 `/cmd_vel` 翻译成 `V`、把 `O` 变成 `/odom_raw`、把 `/lift_cmd` 变成 `S`；
`odom_to_tf.py` 照旧产出 `/odom` 与 `odom → base_link`，Nav2 无感。
`serial_port` 留空则回到 micro-ROS 那套。

验证两个改动：

```bash
ros2 topic echo /odom_raw --once        # header.stamp.sec 应是 17xxxxxxxx（当前时间），不是几十
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}}"   # 轮子转
# Ctrl-C 停掉发布：轮子应在 0.5 s 内停（monitor 里会打印 "cmd_vel timeout"）
```
如果 `/odom_raw` 的时间戳仍然不对，不用担心：`odom_to_tf` 默认用树莓派时钟打戳（`use_pi_clock:=true`）。

## 7.7 标定相机内参（10 分钟，一次就够）

`camera_ros` 在没人给它 `camera_info` 时会发全 0 的 K，`qr_node` 于是回退到
`hfov = 1.0 rad`（57°），而 CM3 实际约 66° —— 距离会系统性偏大约 15%，而对接控制器
servo 的正是这个距离。做法见 `pi_stack/docs/hardware.md` 的"怎么标"：

```bash
python3 pi_stack/tools/camera_calibrate.py --capture 40    # 举着板子晃 30–60 秒
python3 pi_stack/tools/camera_calibrate.py --calibrate     # 写 ~/.ros/camera_info/camera.yaml
```

打印 `assets/calibration/chessboard_9x6_25mm_A4.png` 时**必须 100% 比例**，打完量一个方格是不是 25.0 mm。
没有打印机就用 `assets/calibration/chessboard_8x6_screen.png`（浏览器 F11 全屏、100% 不缩放），
量图上那条"必须是 100 mm"的标尺、按比例换算方格边长，加 `--board 7x5 --square-mm <实测>`。
`RMS < 0.6 px` 才算过；写完重启 `camera_node`，`/camera/camera_info` 里 `k[0]` 就会是 ~1500 而不是 0。

## 5. 上场运行

1. 机器人放在**起点区中心** (x = 2.72, y = 1.00)，**车头朝目的区**（AMCL 初始位姿就是这个，写在 `nav2_params.yaml` 里）。
2. 启动：

```bash
~/lidar_ros_ws/install/robot_bringup/lib/robot_bringup/start_match.sh \
    --odom-tf --map ~/field_map.yaml --qr-side 0.05
#   --odom-tf   : /odom_raw → /odom + TF，同时启动 lift_bridge（/lift_cmd → servo_s1）
#   --map       : 实测的 Cartographer 地图；不带就用合成图（只有墙）
#   --qr-side   : 换成你量的值
```
3. 起跑前逐项检查（另开终端）：

```bash
ros2 topic hz /odom                       # ≥ 15 Hz
ros2 run tf2_ros tf2_echo odom base_link  # 有值
ros2 run tf2_ros tf2_echo map base_link   # 有值，且约等于 (2.72, 1.00)
ros2 topic hz /scan                       # ≈ 10 Hz
ros2 topic echo /qr_detected                 # 起点前能读到 START
```
4. 扫到 `START`，计时开始，机器人自动按 **A → B → C → D** 取货、送货。
   `ros2 topic echo /game_state`、`/game_score` 可以看进度。

## 6. 常用参数（`game_params.yaml` 由脚本生成；想长期改请改 `tools/make_game_params.py`）

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `use_docking` | true | false = 旧行为：在接近点直接抬升 |
| `stop_range` | 0.30 | 伺服停在标签前多远（相机到标签，m） |
| `v_servo` / `v_line` / `v_exit` | 0.08 / 0.10 / 0.12 | 对准 / 进入货架 / 倒出的速度，m/s |
| `lift_time` | 1.5 | 等升降到位的秒数，按实际调 |
| `lift_offset` | 0.0 | 升降中心在 base_link 前方多远（m）；不为 0 要填 |
| `dock_timeout` | 25 | 单次对位超时，超时放弃该货架 |
| `servo_acquire_timeout` | 2.5 | 二维码几何一直没来：没有几何功能 → 名义中心；有几何功能但看不到该货架 → 放弃 |
| `rack_scan_sweep_w` | 0.0 | 左右扫视的角速度；0 = 关（现在改成 ±0.16 m 的正弦横移扫视，全程不转头） |
| `rear_dock_enabled` | true | 正面标签读不到时，绕到货架背面、原地转 180° 扫背面标签再托举 |
| `spin_w` | 0.9 | 原地转向的角速度（rad/s）；只在货架背面和终点前各用一次 |
| `rack_<k>_prefer_back` | false | 让某一架直接从背面读码托举；实测在本场地更慢（FIX_NOTES §14），只作实验开关 |
| `mission_timeout` | 180 | 比赛时长 |

节奏：假世界里 4 个货架在约 26 / 52 / 78 / 107 s 送达（可见性图最短路 + 全程不转向、只在货架背面原地转 180° + 对接时停掉 Nav2），全程 110 s，余量约 70 s。真车慢的话先调高 `v_servo`、`v_line`，再考虑 DWB 的 `max_vel_x`（现在 0.25 m/s）。

## 6.5 用笔记本键盘手动开（web teleop）

不需要在 Windows 上装 ROS：`tools/web_teleop.py` 在树莓派上起一个网页，
键盘事件走 HTTP，节点在树莓派上发 `/cmd_vel`。

```bash
# 树莓派上
python3 pi_stack/tools/web_teleop.py              # 打印 http://<pi-ip>:8080/
python3 pi_stack/tools/web_teleop.py --vmax 0.10  # 更慢
python3 pi_stack/tools/web_teleop.py --dry-run    # 只打印不发布
```

浏览器打开那个地址，按键：

| 键 | 动作 | 键 | 动作 |
|---|---|---|---|
| `w` / ↑ | 前进 | `s` / ↓ | 后退 |
| `a` / ← | 左横移 | `d` / → | 右横移 |
| `q` | 左转 | `e` | 右转 |
| 空格 | 立即停 | 滑条 | 20%–100% 速度 |

三条安全机制：**死手开关**（0.5 s 收不到按键就发 0）、**上限钳制**
（`--vmax` 默认 0.20 m/s，低于 DWB 的 `max_vel_x 0.25`）、**页面显示实际发布的指令**
而不是你按的键。

两个注意：

- 现在只有树莓派时，`/cmd_vel` 由 `robot_navigation` 的 `fake_base` 消费，
  动的是虚拟车（`/odom` 会变）。烧好 micro-ROS 固件后，同一张页面直接开真轮子。
- **不要在任务运行时用它**：`game_manager` 也在发 `/cmd_vel`，两边会打架。

## 7. 出问题时

| 现象 | 多半是 |
| --- | --- |
| Nav2 一直起不来 / 报 TF 外推 | `/odom`、`odom→base_link` 没有：`ros2 topic hz /odom_raw` 看固件是否在发；`--odom-tf` 是否加了 |
| 到了货架前读不到二维码，来回扫视后放弃 | 货架坐标不对（先做 3.1）；或 `--qr-side` 不对；或码太小，减小 `APPROACH_RANGE` |
| `rack X: its QR plate is not in view although the scanner works` | 机器人不在该货架前（坐标错、或缓存的是别的货架的码）；对位按设计放弃该货架，不盲钻 |
| 钻货架时蹭到腿 | 车宽 vs 腿内净宽太紧：降 `v_servo`；检查 `plate_to_center`（0.074）、`camera_forward`（0.12）是否与实物一致 |
| 抬起后 Nav2 不动 / 碰撞监视器冻结 | 货架腿被当成障碍：确认 `nav2_params.yaml` 里 `obstacle_min_range` / `laser_min_range` = 0.30 和碰撞多边形 ±0.13 都已生效（重新 build） |
| 抬起货架但没离地 | `s1_up` 角度不够；`lift_time` 太短 |
| 报 `lift_bridge never acknowledged "up"` 后倒车退出 | `lift_bridge` 没起（`ros2 node list` 应能看到）、`/lift_cmd` 话题名对不上、或 micro-ROS 断了；先 `ros2 topic echo /lift_state` 看有没有回送 |
| 报 `lift down not acknowledged` 但不影响别的 | 桥在抬完之后挂了；这一件不计分，检查舵机线再跑 |
| 小车丢了 WiFi 还在跑 | 固件还是旧的（没有 `cmd_vel` 超时）：重新烧录 |
| odom 报的里程比实际短 1/4 | 固件 `MOTOR_WHEEL_CIRCLE` 还是 48 mm 轮的值：应为 204.2（65 mm 轮，见 `docs/hardware.md`） |

## 7.5 上真车之前：preflight

装好硬件、agent 连上之后，第一件事是跑自检，而不是直接开任务：

```bash
source /opt/ros/jazzy/setup.bash          # Pi 5 / Ubuntu 24.04 上装的是 Jazzy
python3 tools/preflight.py                 # 只读：话题频率、frame、参数一致性
python3 tools/preflight.py --move          # 会真的驱动轮子，清出 1 m 空间
python3 tools/preflight.py --move --lateral # 再加麦轮横移方向
```

它会逐项打 `ok/warn/FAIL`，退出码非 0 就是有 FAIL。检查项与"为什么查这个"写在
`tools/preflight.py` 的文件头，逐条操作流程见 `docs/bringup_checklist.md`。

## 7.8 整机 bench：真轮子 + 真舵机 + 假里程

在没有货架、没有场地的情况下跑完整任务（含轮子与升降动作）：

```bash
./pi_stack/src/robot_bringup/scripts/start_match.sh --bench --supervisor
# 结果：mission finished: END QR scanned; 4 shipments, score 20
```

`--bench` = desk 模式 + `/dev/esp32`，和 desk 不同的四点：

| 项 | desk | **bench** |
| --- | --- | --- |
| 里程 | `fake_base` | `fake_base`（**仍是假的**：真轮子在桌上滚会把位姿带出地图）|
| 轮子 | 不动 | `serial_base` 把 `/cmd_vel` 原样发给 ESP32 |
| 升降 | 不动 | `serial_base` 把 `/lift_cmd` 转成 `S 90 / S 50` 驱动 MG996 |
| 二维码 | 无 | supervisor `--geometry` 按名义架心合成 `/qr_detection` |
| 超时 | 180 s | `mission_timeout:=600`、supervisor 600 s |

真机 4 核上跑完一次约 **280 s**（仿真 127 s）。车会跑下桌时请垫起来让轮子空转。

## 7.9 离场扫图（用假里程 + 合成雷达出真地图）

```bash
bash pi_stack/tools/scan_map.sh          # 约 2 分钟，不用人管
```
它会起 `fake_base`（完美里程）+ `fake_lidar`（按场地几何投射的 `/scan`）+ 真的
`slam_toolbox`，让虚拟车走一圈，再 `map_saver_cli` 存图，最后用 `fix_scanned_map.py`
把图旋回场地坐标系，输出 `maps/field_scanned(_aligned).pgm`。

- 结果图里**四个货架是真障碍**，而图纸合成的 `field.pgm` 只有墙。
- 货架在静态图里是 **cost 100（可通行但昂贵）**，不是致命障碍 —— 机器人举货架时就站在
  那个格子上，画成致命会让规划器拒绝从那里出发（`FIX_NOTES.md` §32）。
- 默认的 `field.pgm` 现在是扫描图，旧的图纸图留在 `field_drawing.pgm`，可随时切回。
- 细节与坑见 `pi_stack/docs/FIX_NOTES.md` §31。

## 7.10 供电检查（上机前 30 秒）

Pi 5 满载约 20–25 W，板子上的 5 V 级撑不住就会整机重启（`FIX_NOTES.md` §35 有实测波形）。
上机前先确认：

```bash
vcgencmd get_throttled          # 期望 0x0；0x50000 = 开机以来欠压+降频过
vcgencmd pmic_read_adc | grep EXT5V   # 空载期望 >= 5.00；实测只有 4.92 说明这一级偏低
```

跑任务时用低功耗档（相机 320x240，解码降到 2 Hz），并且**不要同时开看板**：

```bash
start_match.sh --bench --low-power --supervisor
```

需要看过程时单独跑 `pi_stack/tools/view_run.sh 8095`，看完就关。

## 8. 测试（不需要 ROS）

```bash
cd ~/7503_GroupProject-main/pi_stack
python3 tests/test_game_manager_sim.py     # 真 game_manager 在假世界里跑 8 个场景（-v 看详细日志）
python3 tests/test_mission_mc.py           # 名义×8 seed、降速、Nav2 拒单、无位姿、升降失效、摆位误差
python3 tests/test_field_layout.py         # 三张坐标表与课程图纸一致
python3 tests/test_config_contract.py      # Nav2 全向 / footprint / game_params 必须是生成出来的那套
python3 tools/order_study.py --seeds 5     # 24 种取货顺序的用时/撞架排行
python3 tests/test_qr_geometry.py          # 二维码解码 + 位置精度
python3 tests/test_nodes_smoke.py          # qr_node / odom_to_tf / lift_bridge 的真实回调（假 ROS）
python3 tools/make_game_params.py --check  # 只检查布局的碰撞间隙
```

想把任务跑成能放进报告的录像（需要 `ffmpeg` 和 Pillow，画面 3 倍速）：

```bash
python3 tools/render_mission.py --scenario nominal      --out nominal.mp4
python3 tools/render_mission.py --scenario slow-0.7x    --out slow.mp4        # 车速 0.7 倍，看时间余量
python3 tools/render_mission.py --scenario nav-refusals --out nav.mp4         # Nav2 连拒三次
python3 tools/render_mission.py --scenario lift-fault   --out lift.mp4        # 升降不响应，报警倒车
python3 tools/render_mission.py --scenario rear-dock    --out rear.mp4        # C 的正面码不可读，绕到背面转 180°
python3 tools/render_mission.py --scenario alphabetical --out alpha.mp4       # 字母序 A→B→C→D，与 nominal 相同（课程强制顺序）
python3 tools/render_mission.py --scenario dcab         --out dcab.mp4        # 仅对照：非字母序，不合规，别拿去演示
python3 tools/render_mission.py --scenario dfront-rear-rest --out rearrest.mp4  # D 正面、转一次、C/A/B 全背面（字母序，127 s 量级）
python3 tools/render_mission.py --scenario dfront-rear-acb  --out rearacb.mp4    # 仅对照：D,A,C,B 顺序，不合规
#   投放槽位按距离自动挑（FIX_NOTES §15）
```

上面这些都把 ROS 换成假的（跑得飞快，但换不进真实 QoS、`cv_bridge`、OpenCV 编译选项）。上真车前再跑一次真图测试，两步各开一个终端：

```bash
pip3 install --user "numpy==1.26.4" "opencv-contrib-python==4.10.0.84"   # 见下，别用 apt 的
python3 -c "import cv2,numpy; print(cv2.__version__, hasattr(cv2,'QRCodeEncoder'), numpy.__version__)"  # 要 4.x True 1.26.x
ros2 run qr_scanner qr_node                                              # 终端 1
python3 tools/publish_fake_qr.py --text RACKA_4X6M                       # 终端 2，应报 fwd 误差 <1 cm
```

Ubuntu 22.04 的 `apt install python3-opencv` 是 4.5.4、没有 contrib，检测器报 `Library QUIRC is not linked`，`qr_node` 会一声不响地永远解不出码；OpenCV 5.x 又会拖进 numpy 2.x 让 `cv_bridge` 崩。细节与判读方法见 `docs/ros_graph_check.md`。
