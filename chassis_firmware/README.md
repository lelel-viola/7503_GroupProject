# ESP32 底盘固件（ESP-IDF + micro-ROS）

四轮驱动底盘：订阅 `cmd_vel`、跑电机 PID、回传编码器里程计、控制升降舵机。传输方式二选一，由 `sdkconfig` 决定：**串口（默认，`CONFIG_MICRO_ROS_ESP_UART_TRANSPORT=y`）** 或 WiFi-UDP 8090；接线与排障见 `SERIAL.md`。

切换传输方式不用手动改 `sdkconfig`，用一条命令（会同时写 WiFi 名字/密码/agent 地址）：

```bash
./switch_transport.sh status                       # 看当前是哪一种
./switch_transport.sh udp --ssid "手机热点名" --pass "密码" --agent 192.168.43.51
./switch_transport.sh uart                         # 回到串口（921600, GPIO43/44）
idf.py build && idf.py -p /dev/ttyACM0 flash monitor
```

> 板子的 USB‑C 只能烧录/看日志，**不承载 micro-ROS 数据**；`out5v` 那根线只供电。

## 编译前必须自己填的三项

仓库里的 `sdkconfig` / `sdkconfig.old` 只保留占位符，**真实凭据不提交**（本仓库公开）：

| 配置项 | 仓库里的值 | 你要改成 |
| --- | --- | --- |
| `CONFIG_ESP_WIFI_SSID` | `YOUR_WIFI_SSID` | 现场 Wi-Fi 名称 |
| `CONFIG_ESP_WIFI_PASSWORD` | `YOUR_WIFI_PASSWORD` | 现场 Wi-Fi 密码 |
| `CONFIG_MICRO_ROS_AGENT_IP` | `192.168.1.100` | 跑 micro-ROS agent 那台电脑的**当前** IP（换网就变，`ipconfig` / `ip a` 现查；填错的表现是板子上电后 `ros2 node list` 空，改完要重烧） |
| `CONFIG_MICRO_ROS_AGENT_PORT` | `8090` | 仅 WiFi-UDP 模式用；与 agent 的 `--port` 一致 |
| `CONFIG_MICRO_ROS_DOMAIN_ID` | `20` | 与树莓派 `ROS_DOMAIN_ID` 一致 |

```bash
source ~/esp/esp-idf/export.sh
cd chassis_firmware
idf.py menuconfig      # 改上面几项
idf.py build flash monitor
```

改完不要把 `sdkconfig` 里的真实值提交上来；只想本地保有凭据的话，`git update-index --skip-worktree chassis_firmware/sdkconfig`。

## 话题契约

固件侧提供的话题、坐标系与超时行为见 [`../pi_stack/docs/micro_ros_contract.md`](../pi_stack/docs/micro_ros_contract.md)；
2026-11 加的 `cmd_vel` 超时（500 ms）与 `rmw_uros_sync_session` 说明见 [`../pi_stack/docs/FIX_NOTES.md`](../pi_stack/docs/FIX_NOTES.md)。
