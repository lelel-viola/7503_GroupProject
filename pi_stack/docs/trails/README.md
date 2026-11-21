# Bench runs — full stack on the real Pi

真 Pi（`rsi-bd-11`，4 核，Ubuntu 24.04 + Jazzy）上的整机排练：**真轮子 + 真升降舵机 + 真相机 +
真雷达**，里程用 `fake_base`（桌面跑真里程会漂出地图），二维码用 `mission_supervisor --geometry`
合成。机器人架起来，不落地。

两份证据：

| 日期 | 结果 | 任务时长 | 导航失败 | 路径 | 图 |
| --- | --- | --- | --- | --- | --- |
| 2026-11-20 | 4/4，score 20 | 143 s | 1 次（A 重试后成功） | 16.52 m | `bench_2026-11-20_4of4.png` |
| **2026-11-22** | **4/4，score 20** | **143.8 s** | **0 次** | **16.52 m** | `bench_2026-11-22_4of4.png` |
| 2026-11-22 第二轮 | 4/4，score 20 | 145 s | **0 次** | 见 `bench_2026-11-22_run2_pose.csv` | `bench_2026-11-22_run2_replay.mp4` |

两次跑的都是同一套状态机（`game_manager_node.py`），差别是 11-22 那轮改用**墙插电源**（5 V 轨
5.119 V、`throttled=0x0`，此前电池经扩展板只有 4.72 V，跑到 120 s 必掉电）并把
`bond_timeout` 提到 20 s。

## 2026-11-22（墙插电源）

| 项 | 值 | 出处 |
| --- | --- | --- |
| 结果 | 4/4 架送达，score 20，END QR 扫到 | `bench_2026-11-22_game_manager.log` |
| 任务时长 | START 1795281487.9 → END 1795281631.8 = **143.8 s** | 同上 |
| 逐架送达 | +0 / +41 / +33 / +37 s | 同上 |
| 取码 | `RACKA_4X6M` → `RACKB_7K2P` → `RACKC_9Q1L` → `RACKD_3W8N` | 同上 |
| 投放槽 | 1 (0.20,0.52) / 2 (0.20,1.48) / 4 (0.55,1.48) / 3 (0.55,0.52) | 同上 |
| 升降 | `lift up` ×4（舵机 S1 90°，放下 50°） | 同上 + `bringup.log` |
| 导航失败 | **0 次**（`grep -c "navigation failed"` = 0） | 同上 |
| 路径长度 | **16.52 m**，7247 个采样 | `bench_2026-11-22_pose.csv` |
| 雷达 | `/scan` 平均 5.7 Hz（4 核满载 + 相机 + 看板同时跑） | `bench_2026-11-22_monitor.csv` |
| 相机 | `/camera/image_raw` 平均 5.6 Hz | 同上 |
| 负载 | load average 峰值 ~12.8（看板 + 监视器 + 任务同时跑） | `uptime` |

![trail](bench_2026-11-22_4of4.png)

## 2026-11-20（电池供电）

| 项 | 值 | 出处 |
| --- | --- | --- |
| 结果 | 4/4 架送达，score 20 | `bench_2026-11-20_game_manager.log` |
| 任务时长 | START 1795189889 → END 1795190032 = **143 s** | 同上 |
| 逐架送达 | +0 / +41 / +74 / +111 s | 同上 |
| 路径长度 | 16.52 m，9775 个采样 | `bench_2026-11-20_pose.csv` |

![trail](bench_2026-11-20_4of4.png)

## 图怎么读

蓝 = 去货架、橙 = 对接（舵机在这里动作）、绿 = 带货架去投放区、红 = 下放、灰 = 其它/转身。
白圈 = 取到二维码的位置（字母是货架），X + 数字 = 四个投放槽。

## 2026-11-22 第二轮（同一天，为出回放重跑）

| 项 | 值 |
| --- | --- |
| 结果 | 4/4，score 20，END QR 扫到 |
| 任务时长 | START 1795282001.5 → END 1795282146.4 = **144.9 s** |
| 逐架送达 | +0 / +41 / +23 / +38 s |
| 取码 | `RACKA_4X6M` → `RACKB_7K2P` → `RACKC_9Q1L` → `RACKD_3W8N` |
| 导航失败 | **0 次** |
| 回放 | `bench_2026-11-22_run2_replay.mp4`（15 fps，2411 帧，160 s，含状态/载重/升降/速度指令 HUD） |
| 原始数据 | `bench_2026-11-22_run2_{pose.csv,monitor.csv,game_manager.log}` |

回放由 `pi_stack/tools/replay_real.py` 从上面三份日志离线渲染，不依赖 ROS：

```bash
python3 pi_stack/tools/replay_real.py pose.csv game_manager.log \
        --monitor monitor.csv --out replay.mp4 --fps 15
```

## 跑之前修掉的三件事

1. **Nav2 bond 心跳**：4 核满载时 `lifecycle_manager` 4 s 收不到心跳就把整套栈拆掉
   （`CRITICAL FAILURE: SERVER smoother_server IS DOWN`），之后所有目标被拒。
   `nav2_bringup` 不给它传 params 文件，所以只能在运行时
   `ros2 param set /lifecycle_manager_navigation bond_timeout 20.0`。
2. **目标被拒 = 丢货架**：`_on_goal_response()` 原来直接判失败。改成 5 次 × 2 s 重试。
3. **supervisor 的 START 只发一次**：game_manager 起得晚，START 会丢；改成连发 3 次。

## 怎么复现

```bash
# Pi 上
bash pi_stack/tools/pi_teardown.sh                                 # 清场
~/dase7503/bin/run_mission.sh --bench --supervisor                 # 起任务
ros2 param set /lifecycle_manager_navigation bond_timeout 20.0     # 起来后立刻执行
python3 pi_stack/tools/bench_monitor.py                            # 可选：录 monitor.csv
python3 pi_stack/tools/plot_trail.py pose.csv                      # 出轨迹图
```
