# Bench run 2026-11-20 — full stack, 4/4 racks

真 Pi（`rsi-bd-11`，4 核，Jazzy）上的一次完整跑：真轮子 + 真升降舵机 + 真相机 + 真雷达，
里程用 `fake_base`（桌面跑真里程会漂出地图），二维码用 `mission_supervisor --geometry` 合成。

| 项 | 值 | 出处 |
| --- | --- | --- |
| 结果 | 4/4 架送达，score 20，END QR 扫到 | `bench_2026-11-20_game_manager.log` |
| 任务时长 | START 1795189889 → END 1795190032 = **143 s** | 同上 |
| 逐架送达 | +0 / +41 / +74 / +111 s（相对第一架） | 同上 |
| 升降 | `lift up` ×4、`lift down` ×5（舵机 S1 90° / 50°） | 同上 + `bringup.log` |
| 路径长度 | **16.52 m**（仿真同路线 9.4 m，含绕行与重试） | `bench_2026-11-20_pose.csv` |
| 位姿采样 | 9775 行 / 196 s ≈ 50 Hz | 同上 |
| 相机 | `/camera/image_raw` 9–30 Hz（4 核满载时 ~9 Hz） | `live_view` / `bench_monitor` |
| 雷达 | `/scan` 10.0 Hz，`base_link→lidar` z = 0.0648 | `tf2_echo` |
| 轮子 | `/odom_raw` 24.7 Hz；`base_check.py` 六向全 PASS | `bringup_record_2026-11-20.md` |

![trail](bench_2026-11-20_4of4.png)

轨迹配色：蓝=去货架、橙=对接（舵机动作点）、绿=带货架去投放区、红=下放、灰=其它/转身。
白圈 = 取到二维码的位置（字母是货架），X + 数字 = 四个投放槽。

## 这次跑之前修掉的三件事

1. **Nav2 bond 心跳**：4 核满载时 `lifecycle_manager` 4 s 收不到心跳就把整套栈拆掉
   （`CRITICAL FAILURE: SERVER smoother_server IS DOWN`），之后所有目标被拒。
   `nav2_bringup` 不给它传 params 文件，所以只能在运行时
   `ros2 param set /lifecycle_manager_navigation bond_timeout 20.0`。
2. **目标被拒 = 丢货架**：`_on_goal_response()` 原来直接判失败。改成 5 次 × 2 s 重试。
3. **supervisor 的 START 只发一次**：game_manager 起得晚，START 会丢；改成连发 3 次。

## 怎么复现

```bash
# Pi 上
~/dase7503/bin/run_mission.sh --bench --supervisor
ros2 param set /lifecycle_manager_navigation bond_timeout 20.0     # 起来后立刻执行
python3 pi_stack/tools/bench_monitor.py                            # 可选：录 monitor.csv
```

看板：`http://<pi>:8095/`（地图+相机）、`/hw`（四个轮子与舵机示教器）、`/state.json`。
