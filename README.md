# DASE7503 组项目 — 自主搬运机器人

HKU 2026–27 Semester A · DASE7503 Robotics Systems Integration 组项目。
树莓派 5 上跑感知与任务层（相机 / 二维码 / 雷达 / 比赛状态机 / Nav2），ESP32 跑 micro-ROS 底盘固件，
比赛流程 **START → 依次经过货架（读二维码）→ 放置区 → END**。

截止：**2026-11-26 17:00**。仓库包含可运行的软件、配置和 SolidWorks 整车模型。

## 目录

| 路径 | 内容 |
| --- | --- |
| `pi_stack/` | 树莓派 5 上的 ROS 2 Jazzy 软件：`qr_scanner`、`robot_bringup`、`game_manager`、`robot_navigation`（SLAM / Nav2 配置与地图）、`tools/`；一条 `start_match.sh` 起全场 |
| `chassis_firmware/` | ESP-IDF + micro-ROS 底盘固件：`cmd_vel` → 电机 PID、编码器 `odom` 回传、舵机；`src/car_ws/keyboard_teleop` 是键盘遥控节点 |
| `ros2_ws/` | 组里旧工作区：`car_nav`（导航节点）、`my_amcl_localization`、`oradar_ros`（MS200 雷达驱动，包名 `oradar_lidar`）、`qr_camera_probe`（相机台架脚本，原 `qr_scanner`，改名避免与比赛节点同名）、`team_proj2_pkg`（URDF + 四轮控制器 + 键盘遥控）。比赛只跑 `pi_stack/` |
| `models/7503car/` | **旧的** SolidWorks 导出 URDF 包（5 个 link：车体 + 四轮），ROS 1 catkin 格式；只在早期的 `team_proj2_pkg` 流程里用过，现在是历史文件 |
| `model-URDF/` | 桌面 CAR 的完整 SolidWorks 文件夹（`CAR_Assembly.SLDASM` 总装 + 分部件零件 + `appearances/`）。`URDF/7503car/` 是随附的导出包：11 link / 10 joint / 带质量惯量 / `camera_link`、`lidar_link`、`lift_reference_link` 齐全，但**目前是 ROS 1 catkin 格式**，ROS 2 里不能直接 `launch`（见 `pi_stack/docs/FIX_NOTES.md` §20） |
| `assets/qr_decode_logs/` | 两轮比赛现场跑 `qr_scanner` 的**终端截图**（first_round 5 张、second_round 6 张），用来回溯当时的识别情况；不是码牌图案，见该目录 `README.md` |
| `pi_stack/tests/` | 不依赖 ROS 的测试：状态机假世界仿真（8 场景）、蒙特卡洛（26 项）、货架坐标、Nav2 配置契约、二维码位姿解算、节点冒烟 |
| `pi_stack/docs/hardware.md` | 硬件清单、板子烧的是哪版固件、odom 刻度怎么标定（来自课程材料与厂商教程） |
| `pi_stack/docs/bringup_checklist.md` | **上真车的第一份文档**：接线 → agent → 轮子符号 → odom 标定 → 雷达/相机 → 升降 → 量 11 个数 → 建图 → 端到端，每步带命令和"不对时改哪里" |
| `pi_stack/docs/field_measurement_sheet.md` | 现场量测表：11 个数（底盘 4 / 每架 7 / 相机 3 / 场地 3）、怎么量、填到哪个参数 |
| `docs/` | 搭建与操作记录：`qr_scanning.md`、`build_and_run.md`、`setup/`（树莓派 ROS 安装、SSH 公钥） |

## 硬件

| 项目 | 型号 | 说明 |
| --- | --- | --- |
| 上位机 | Raspberry Pi 5, 8 GB | Ubuntu 24.04 (noble), aarch64, ROS 2 Jazzy |
| 相机 | Camera Module 3 (IMX708) | 640×480 @ 15 fps，XRGB8888 → `bgra8` |
| 雷达 | MS200 (OrADAR) | 360°, 10 Hz, `/dev/oradar`, 230400 baud |
| 底盘 | ESP32 + micro-ROS | 4 轮驱动 + 编码器，**USB 串口**接入 DDS（`micro_ros_agent serial -b 921600`，见 `chassis_firmware/SERIAL.md`） |

树莓派主机名 `rsi-bd-11`。**不要记死 IP**：换网（宿舍 / 实验室 / 手机热点）后地址会变，一律用 `ssh rsi-bd-11.local`（mDNS）或先 `arp -a` 查；旧文档里的 `192.168.3.18` 只在当年那个网段成立。

## 三条入口

**1) 树莓派：一条命令跑比赛**（详见 [`pi_stack/README.md`](pi_stack/README.md)）

```bash
# 桌面排练：传感器 + fake_base + Nav2 desk_mode + game_manager
~/lidar_ros_ws/install/robot_bringup/lib/robot_bringup/start_match.sh --desk

# 现场：传感器 + 已建图场地上的 Nav2 + game_manager
~/lidar_ros_ws/install/robot_bringup/lib/robot_bringup/start_match.sh --map ~/field_map.yaml

# 现场带底盘：同时把 /odom 广播为 TF
~/lidar_ros_ws/install/robot_bringup/lib/robot_bringup/start_match.sh --map ~/field_map.yaml --odom-tf
```

**2) ROS 2 工作区：编译导航 / 雷达 / QR**

```bash
cd ros2_ws
colcon build --symlink-install
source install/setup.bash
ros2 launch oradar_lidar ms200_scan_view.launch.py     # 雷达点云
ros2 launch team_proj2_pkg rviz_launch.py              # 加载 URDF
ros2 run car_nav nav_node                              # 输入 (x, y, yaw) 导航
```

**3) 底盘固件：烧 ESP32**

```bash
source ~/esp/esp-idf/export.sh
cd chassis_firmware
idf.py menuconfig      # micro-ROS Agent IP/Port、WiFi SSID/密码、ROS domain id
idf.py build flash monitor
```

仓库里的 `sdkconfig` 只放占位符：`CONFIG_ESP_WIFI_SSID` / `CONFIG_ESP_WIFI_PASSWORD` /
`CONFIG_MICRO_ROS_AGENT_IP` 请在 `menuconfig` 里填本机实际值，**真实 Wi-Fi 密码不要提交**（仓库是公开的）。

先在电脑端点起 agent，固件上电后才会连上：

```bash
docker run -it --rm -v /dev:/dev -v /dev/shm:/dev/shm --privileged --net=host \
  microros/micro-ros-agent:jazzy serial --dev /dev/ttyUSB0 -b 921600 -v4
```

## 装环境

树莓派上一条命令（apt + rosdep + colcon build，只建软链接不删东西）：

```bash
bash install.sh                 # 装依赖并构建
bash install.sh --no-build      # 只装依赖
```

pip 侧依赖在 `requirements.txt`。装完先跑 `python3 pi_stack/tools/preflight.py`（9 项离线自检）。

## 文档

- [`pi_stack/README.md`](pi_stack/README.md) — 树莓派栈的完整说明（话题、TF、看门狗、故障排查）
- [`RUN_GUIDE.md`](RUN_GUIDE.md) — 修改版完整运行指南：装包、桌面排练、上机前必做的三件事
- [`pi_stack/docs/FIX_NOTES.md`](pi_stack/docs/FIX_NOTES.md) — 2026-11 修复说明：货架几何、闭环取货、odom 与固件接口的改动和依据
- [`pi_stack/docs/field_day_checklist.md`](pi_stack/docs/field_day_checklist.md) — 建图、相机/QR 几何、货架标定、验收测试
- [`pi_stack/docs/rehearsal_2026-10-18.md`](pi_stack/docs/rehearsal_2026-10-18.md) — 第一次端到端排练的时间线与限制
- [`pi_stack/docs/micro_ros_contract.md`](pi_stack/docs/micro_ros_contract.md) — ESP32 固件需要提供的话题与 TF 契约
- [`docs/qr_scanning.md`](docs/qr_scanning.md) — 树莓派上跑二维码识别的环境步骤
- [`docs/build_and_run.md`](docs/build_and_run.md) — 底盘 / 导航 / 雷达 / 遥操作的原版操作记录
- [`docs/setup/`](docs/setup/) — ROS 2 Jazzy 安装、SSH 公钥安装的命令清单

## 没放进仓库的东西

- 课程任务书 PDF（`1.~4.` 四份）与 SolidWorks 原始模型（约 30 MB 的 `modeling/`，含装配体、PCB、雷达 STEP）
  ——体积大且与课程材料版权相关，留在本地 `projects/`，需要时再单独放私有目录。
- `build/` `install/` `log/`、`__pycache__`、`.scratch/`：已在 `.gitignore` 里排除。

## 状态

- 2026-10-18：首次端到端排练跑通（传感器 + fake_base + Nav2 + game_manager），见排练记录。
- 2026-11-12：队员上传的 `7503_GroupProject-fixed.zip` 里是比主线更新的 pi_stack（闭环取货 `DOCK_RACK`/
  `DOCK_SLOT`/`EXIT_SLOT`、二维码位姿 `/qr_detection`、`odom_raw` 修正、`lift_bridge`），已按普通文件入库；
  依据见 `pi_stack/docs/FIX_NOTES.md`。**这份 zip 已从仓库移除**（它成了 11-17 之前的历史快照，留在本地
  `projects/_old_snapshot/`），装机看 `RUN_GUIDE.md` 第 1 节。
- 2026-11-17：货架坐标按课程图纸重测（旧表 y 镜像，偏 0.2~0.25 m）；footprint 换成实测 0.249×0.214 m；
  底盘改成全向（`linear.y`、AMCL `OmniMotionModel`）；新增背面举架（绕到背面、原地转 180° 读背面的码）；
  路径换成可见性图最短路；名义全程 **110 s**（余量约 70 s）。全部改动见 `FIX_NOTES.md` §6–§14。
- 树莓派侧待办：USB 重枚举后的雷达恢复、现场建图与货架标定。
