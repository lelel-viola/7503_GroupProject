# 串口（UART）连接 Pi 与 ESP32：一次说清

> 这份文档对应 `sdkconfig` 里 `CONFIG_MICRO_ROS_ESP_UART_TRANSPORT=y` 的版本。
> 想回到 WiFi，把这一行改回 `is not set`、`CONFIG_MICRO_ROS_ESP_NETIF_WLAN=y`，
> `main.c` 的 `#if` 会自动走回 `rmw_uros_options_set_udp_address(...)`，不用改代码。

## 0. 先说结论：这块板子的 USB 口有两种可能，插上 10 秒就能确定

| 测试 | 结果 | 说明 |
|---|---|---|
| 把板子的 USB‑C 插到笔记本/Pi，`lsusb` | 出现 `303a:1001 Espressif USB_SERIAL_JTAG` | USB 口是 **ESP32-S3 原生 USB**（本工程 `sdkconfig` 现在就是这个：`CONFIG_ESP_CONSOLE_SECONDARY_USB_SERIAL_JTAG=y`） |
| 同上 | 出现 `1a86:55d3` / `10c4:ea60` 等 | USB 口上串了一颗 **CH343 / CP210x 桥**，桥接的是 UART0（GPIO43/44） |
| 插上后在 `dmesg` 里 | `/dev/ttyACM0` | 原生 USB（CDC‑ACM） |
| 同上 | `/dev/ttyUSB0` | 桥接芯片 |

- **桥接（ttyUSB0）**：直接可用。`sdkconfig` 已经把控制台从 UART0 挪到 USB Serial/JTAG，
  UART0 整条让给 micro‑ROS，波特率按厂家教程 **921600**。
- **原生 USB（ttyACM0）**：这条线本身**不是** UART0 的出口。要么
  (a) 用 Pi 的 40‑pin `GPIO14/15`（`/dev/ttyAMA0`）飞线到板子上的 ESP32 `GPIO43/44`（TX↔RX 交叉、共地），
  要么 (b) 让 micro‑ROS 走 USB‑Serial‑JTAG 传输（需要 micro‑ROS 组件支持
  `set_microros_usb_serial_jtag_transports()`，当前组件的 Kconfig 里没有这一项，得换组件版本）。

**先用 `lsusb` 把这一条定下来，再往下走。**

## 1. 固件这边改了什么

| 文件 | 改动 |
|---|---|
| `main/main.c` | 传输初始化改成 `#if CONFIG_MICRO_ROS_ESP_UART_TRANSPORT` 分支：串口走 `set_microros_serial_transports(rmw_options)`，否则维持原来的 UDP；日志里会打印 `Connecting agent over UART` |
| `sdkconfig:486` | `CONFIG_MICRO_ROS_ESP_UART_TRANSPORT=y` |
| `sdkconfig:484` | `# CONFIG_MICRO_ROS_ESP_NETIF_WLAN is not set`（WiFi 不再初始化） |
| `sdkconfig:972/974` | 控制台 `UART0 → USB Serial/JTAG`，否则 `ESP_LOGI` 会把日志灌进 XRCE 数据流，agent 解析必挂 |

## 2. 编译与烧录

```bash
# 需要 ESP-IDF 5.1.2（dependencies.lock 里就是这个版本），Pi 上没装
cd chassis_firmware
idf.py set-target esp32s3
idf.py menuconfig      # Micro ROS Settings 里确认 transport = UART
idf.py build
idf.py -p /dev/ttyACM0 flash monitor     # Linux/macOS
idf.py -p COM7 flash monitor             # Windows
```

> 工程 `CMakeLists.txt` 里写着 `set(EXTRA_COMPONENT_DIRS "../../extra_components")`，
> 也就是 `micro_ros_espidf_component` 必须在 `chassis_firmware/` 的**上一级**的
> `extra_components/` 里（厂家 VM 里在 `~/esp/Samples/`）。仓库没有把这个组件放进来，
> 换机器编译时要先把它放到位，否则 `micro_ros_espidf_component` 找不到。

烧完串口日志（走 USB Serial/JTAG）应该看到：

```
I (1234) MAIN: Connecting agent over UART
```

连上以后：

```
I (2345) MAIN: Connected agent
```

## 3. Pi 这边

```bash
# 串口设备：桥接是 ttyUSB0，原生 USB 是 ttyACM0；用 by-id 更稳
ls -l /dev/serial/by-id/

# 起 agent（宿主机安装版）
micro_ros_agent serial --dev /dev/ttyUSB0 -b 921600 -v4

# docker 版（必须把设备传进去）
sudo docker run -it --rm -v /dev:/dev --privileged --net=host \
  microros/micro-ros-agent:jazzy serial --dev /dev/ttyUSB0 -b 921600 -v4
```

权限（只做一次，需要 sudo 密码）：

```bash
sudo usermod -aG dialout $USER      # 重新登录生效
```

## 4. 验收

```bash
export ROS_DOMAIN_ID=20
ros2 node list                 # 期望出现 /car_node
ros2 topic list | grep -E "odom|rpms|servo|imu|cmd_vel"
ros2 topic hz /odom            # 期望几十 Hz；没有就是波特率或引脚不对
ros2 topic pub --once /cmd_vel geometry_msgs/Twist "{linear: {x: 0.1}}"
```

## 5. 排障对照

| 现象 | 原因 |
|---|---|
| 固件一直 `Connecting agent over UART` | agent 没起 / 设备路径错 / 波特率不是 921600 / 用户不在 `dialout` |
| agent 报 `framing error` 或一屏乱码 | 控制台还压在 UART0（没按 §1 改 sdkconfig），或波特率不匹配 |
| `ros2 topic list` 里有 `/car_node` 但 `/odom` 没数据 | 编码器/电机没供电，或 `MOTOR_WHEEL_CIRCLE` 与实际轮径不符（见 `components/motor/motor.h`） |
| 插上 USB‑C 完全没有 `/dev/ttyACM*` | 线是**只充电**的，或板子没上电（需要电池/电源接在板子上） |
| 接上后板子不停重启 | 5 V 供电不足（Pi 5 满载 + 4 个 310 电机），要用板子自己的电源口供电 |
