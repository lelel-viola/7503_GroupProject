# Bring-up 记录 — 2026-11-20（真车，`rsi-bd-11`）

按 `pi_stack/docs/bringup_checklist.md` 的第 0–6 步在真机上逐项做。**能在软件里判的全部做了**；
需要卷尺/目视的四项留在最后一节，逐条写清了怎么量、量完改哪个常数。

机器：Raspberry Pi 5 Model B Rev 1.1，Ubuntu 24.04 + ROS 2 Jazzy，4 核，5.1 V 官方电源
（`EXT5V_V = 5.09–5.10 V`，`get_throttled = 0x0`）。
底盘：ESP32-S3 自建串口固件（`serial_firmware/`，921600 8N1，`/dev/esp32`）。

## 第 0–1 步：接线与链路

| 检查 | 结果 |
| --- | --- |
| `/dev/esp32 → ttyUSB0`（CP2102） | 在，`crw-rw-rw-` |
| `/dev/oradar → ttyACM0`（MS200） | 在，`/scan` 10.0 Hz |
| `/camera/image_raw`（CM3 + camera_ws 覆盖层） | 在，9.3–30 Hz（随负载） |
| `cat /dev/esp32` | 连续 `O 0.0000 0.0000 0.0000`，25 Hz |
| 串口固件启动横幅 | `B 1.0` |

> 相机必须 `source ~/camera_ws/install3/setup.bash`；否则解析到系统里 libcamera 0.2.0 编的
> 二进制，报 `no cameras available`（`FIX_NOTES.md` §28 旁证）。
> `pkill -9 camera_node` 会把 rp1-cfe/ISP 通道打死，只能重启 Pi。

## 第 2 步：轮子方向（`pi_stack/tools/base_check.py`）

六项全 PASS。命令 3 s，读 `/odom_raw` 的位姿增量：

```
forward      vx=+0.06  -> dx +0.164  dy +0.003  dyaw +0.008   PASS
backward     vx=-0.06  -> dx -0.167  dy -0.003  dyaw -0.006   PASS
strafe left  vy=+0.06  -> dx -0.003  dy +0.173  dyaw -0.011   PASS
strafe right vy=-0.06  -> dx -0.005  dy -0.163  dyaw +0.024   PASS
spin left    wz=+0.4   -> dyaw +0.721                          PASS
spin right   wz=-0.4   -> dyaw -0.684                          PASS
```

即 **M1 左前 / M2 左后 / M3 右前 / M4 右后 + 编码器 A/B 极性 + 麦轮横移符号** 全部正确，
不用改 `encoder.h`、也不用在 `car_motion` 里翻符号。

死区（每 3 s 的位移）：`vx=0.02 → 1.6 cm/s`、`0.03 → 2.9 cm/s`、`0.05 → 5.2 cm/s` ——
指令与实际一致，**没有需要补偿的死区**，`car_motion` 的补偿项保持 0。

## 第 3 步：里程标度（空中自测，只能验"编码器→odom"这一段）

| 项 | 值 |
| --- | --- |
| `/odom_raw` 频率 | 24.7 Hz |
| `vx=0.06` 3 s 的位移 | 0.164 m（理论 0.180 m，起步斜坡吃掉 ~0.02 m） |
| `wz=0.4` 2 s 的转角 | 0.72 / 0.68 rad（理论 0.80） |
| 结论 | 编码器计数、`MOTOR_WHEEL_CIRCLE 204.2`、`ROBOT_APB 0.1615` 在这台车上是自洽的；**轮子悬空所以没有打滑**，真实地面仍要量（见末节） |

## 第 4 步：雷达与相机

| 检查 | 结果 |
| --- | --- |
| `ros2 topic hz /scan` | 10.0 Hz（单实例；两个 `oradar_scan` 抢串口会有一个空转） |
| `tf2_echo base_link lidar` | `translation 0 0 0.0648` |
| 相机单跑 | `camera_node --ros-args -p width:=640 -p height:=480` → 30 Hz |
| 内参 | `/camera/camera_info` 的 `k[0] = 0`，`qr_node` 回退 `hfov=0.62 rad`（标定文件已生成，`camera_ros` 未读，见末节） |

## 第 5 步：升降

先订阅再发命令（`lift_bridge` 只在收到命令时发一次 `/lift_state`，事后 `--once` 会错过）：

```
ros2 topic pub --once /lift_cmd std_msgs/String "{data: up}"    -> /lift_state: up
ros2 topic pub --once /lift_cmd std_msgs/String "{data: down}"  -> /lift_state: down
lift_bridge: lift up: S1=90 S2=-1000 / lift down: S1=50 S2=-1000
```

上行 90°、下行 50° 都到串口（`S 90` / `S 50`）。**行程多少毫米没量**（见末节）。

## 第 6 步：还没做的四项（需要卷尺/目视，做完改对应常数）

| # | 怎么量 | 量完改哪里 |
| --- | --- | --- |
| 1 | 地面直行 **1.000 m**（地面贴胶带），读 `/odom_raw` 的 `x` | 若偏差 > 3 %：`chassis_firmware/components/motor/motor.h` 的 `MOTOR_WHEEL_CIRCLE`（现 204.2 = π×65），或实测轮周长写回 |
| 2 | 原地转 **360°**（地面画线对齐车头），读 `dyaw` | 若偏差 > 5 %：`chassis_firmware/components/car_motion/car_motion.h` 的 `ROBOT_APB`（现 0.1615） |
| 3 | 升降从下限到上限，量 **托板抬升的毫米数** | 写进 `pi_stack/docs/hardware.md`；若 < 20 mm，货架举不起来，要换舵盘孔位 |
| 4 | 卷尺量一个黑格 QR 的实际边长（屏幕/打印件） | `qr_side`（现 0.05）与 `make_game_params.py` 的常量 |

另有两项环境相关：货架四中心（`RACK_CENTRES`）、场地内框（`FIELD_W/H`）——
现场用卷尺量"贴纸中心到两面墙的垂距"，见 `field_measurement_sheet.md`。

## 附：本轮修掉的真机级问题

1. **PCNT 输入缺上拉** —— 编码器四路恒 0，`gpio_config(.pull_up_en=GPIO_PULLUP_ENABLE)` 后正常（§25）。
2. **串口固件取代 micro-ROS** —— `libmicroros.mk` 必须从源码编，Pi 拉不动 GitHub，改自写 60 行 codec（§22）。
3. **`qr_scanner` 吃 79.5 % 的核** —— 解码宽度 640 → 320，其余全部跟着变快（§33）。
4. **货架在静态图里画成致命障碍** —— 举着货架的车站在那一格，规划器拒绝出发（§32）。
