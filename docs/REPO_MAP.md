# 仓库地图

一份"这堆东西分别是什么、现在还用不用"的索引。写于 2026-11-26（比赛当天），
目的是让下一个接手的人不必先读完 74 MB 才能找到该动的那 8 个文件。

---

## 1. 顶层：哪些在跑，哪些是历史

| 路径 | 是什么 | 状态 |
| --- | --- | --- |
| `pi_stack/` | 树莓派 5 上的 ROS 2 Jazzy 软件：`src/`（4 个包）+ `tools/`（106 个脚本）+ `tests/`（15 个离线测试）+ `docs/` + 现场脚本 20 个 | **比赛实际跑的就是这里** |
| `pi_stack/tools/lidar_pose.py` | 雷达求解器，唯一发布 `map→odom` 的东西 | **运行关键** |
| `pi_stack/tools/real_feed.py` | 把真车暴露成 HTTP（`/cam.jpg`、`/telemetry.json`、`/map.png`） | **运行关键** |
| `pi_stack/tools/live_stream.py` | PC 侧看板（镜头 + 场地图 + 里程表 + 遥操） | **演示关键** |
| `pi_stack/tools/mission_supervisor.py` | 监工：只看不动手，超时/出界就停 | 运行关键 |
| `chassis_firmware/` | ESP32 + micro-ROS 底盘固件（`cmd_vel` → 电机 PID、编码器 `odom`、舵机） | 要烧固件才动 |
| `ros2_ws/` | 组里**早期**工作区：`car_nav`、`my_amcl_localization`、`team_proj2_pkg`、`qr_camera_probe`，以及**仍在用的** `oradar_ros`（MS200 驱动，包名 `oradar_lidar`） | 半历史；只有 `oradar_ros` 还在被 `robot_bringup` 启动 |
| `models/7503car/` | 早期 SolidWorks 导出的 ROS **1** catkin URDF 包，5 个 link | 历史（ROS 2 里加载不了） |
| `model-URDF/` | 桌面整车的完整 SolidWorks 目录 + 随附 ROS 1 导出包（11 link / 10 joint） | 历史，但它是**图纸来源**（相机/雷达/举升几何从这算） |
| `motor_control_XYR/`、`serial_firmware/` | 早期电机控制尝试与串口固件草稿 | 历史（被 `chassis_firmware` 取代） |
| `assets/` | 二维码样例、标定棋盘格、两轮现场解码截图 | 参考 |
| `docs/` | 建站与操作记录：`qr_scanning.md`、`build_and_run.md`、`setup/` | 参考 |

## 2. 体积热点（74.5 MB 里谁占的）

| 目录 | 大小 | 说明 |
| --- | --- | --- |
| `model-URDF/` | **50.8 MB** | SolidWorks 零件（`*.SLDPRT/SLDASM`）+ `URDF/7503car/meshes/*.dae,*.STL`。`.dae` 与 `.STL` 成对存在，同一个 link 存两份 |
| `pi_stack/` | 11.8 MB | 其中 `docs/trails/` **8 MB**（11-20、11-22 的 bench 日志、`pose.csv`、5 段回放 `mp4`） |
| `assets/` | 4.7 MB | 现场解码截图 11 张 PNG（每张约 0.5 MB） |
| `ros2_ws/` | 1.9 MB | 含 1.09 MB 的 `base_link.STL`（与 `models/7503car` 里那份**字节相同**） |

git 里存这些二进制不是错误，但要知道：`model-URDF` 一动，仓库就再涨几十 MB。

## 3. 运行关键文件（改代码时只看这 8 个）

```
pi_stack/src/game_manager/game_manager/game_manager_node.py   状态机（~2200 行，改这里）
pi_stack/src/game_manager/config/game_params.yaml             全部现场参数
pi_stack/src/qr_scanner/qr_scanner/qr_node.py                 相机 → /qr_detected
pi_stack/tools/lidar_pose.py                                  雷达 → map->odom
pi_stack/tools/real_feed.py                                   Pi 侧 HTTP
pi_stack/tools/live_stream.py                                 PC 侧看板
pi_stack/tools/mission_supervisor.py                          监工
pi_stack/src/robot_bringup/scripts/start_match.sh             一条命令起整场（老入口）
```

现场跑的顺序、参数含义、症状对照表在 **`pi_stack/docs/FIELD_RUNBOOK.md`**。

## 4. 重复内容（四处，均为 ROS 样板或导出副产品）

- `test_flake8.py` / `test_pep257.py` / `test_copyright.py` / `__init__.py`：
  在 `chassis_firmware/.../keyboard_teleop`、`ros2_ws/src/{car_nav,my_amcl_localization,team_proj2_pkg}` 各有同一份（ROS 2 自动生成的样板，删了下次 `ros2 pkg create` 还会回来，留着）。
- `base_link.STL` 1.09 MB × 2：`models/7503car/meshes/` 与 `ros2_ws/src/team_proj2_pkg/team_proj2_pkg/meshes/`。
- `models/7503car/` ⊂ `model-URDF/URDF/7503car/`：后者是前者的超集（多 6 个 link、带惯量）。
- `.dae` 与 `.STL` 成对：URDF 用 `.dae`，SolidWorks 导出用 `.STL`，两者都留着是为了别人不改 URDF 也能看模型。

## 5. `pi_stack/tools/` 106 个文件怎么读

不是 106 个都要读。按用途分四类：

| 类 | 大致数量 | 例子 | 什么时候用 |
| --- | --- | --- | --- |
| 运行关键 | 4 | `lidar_pose.py`、`real_feed.py`、`live_stream.py`、`mission_supervisor.py` | 每场都跑 |
| 场上诊断 | ~20 | `dump_n.py`、`replot_scan.py`、`pad_pic.py`、`fit_lines_csv.py`、`solve_lines_csv.py`、`why_reject.py`、`diag_lines.py`、`line_dump.py`、`scan_check.py`、`field_view.py`、`spin_map.py`、`localize.py`、`tf_probe.py`、`qr_watch.py`、`ready_probe.py`、`bench_monitor.py`、`pose_log.py` | 定位不对、读不到码时 |
| 一次性标定/bench | ~50 | `camera_calibrate.py`、`odom_scale.py`、`spin_scale.py`、`base_check.py`、`servo_sweep.py`、`measure_cad.py`、`qr_*.py`（7 个）、`scan_*.py`（5 个）、`wall_*.py`、`auto_map.py`、`auto_tour*.py`、`scout_scan.py` | 已经做完，留着当记录 |
| 工具与渲染 | ~30 | `render_mission.py`、`replay_real.py`、`plot_trail.py`、`make_field_map.py`、`make_game_params.py`、`make_qr_cards.py`、`preflight.py`、`sim_*`（在 `tests/`） | 出图、出视频、生成配置 |

**没有 docstring 的 4 个**：`dbg_detect.py`、`scan_check.py`、`sign_check.py`、`qr_rate_sweep.py`；
`write_slam_yaml.py` 的 docstring 只有一个词 `solver`（明显是坏的）。这些是最难读的，建议补一行。

## 6. 文档索引

| 文档 | 内容 | 什么时候看 |
| --- | --- | --- |
| `README.md`（根） | 仓库总览、硬件、三条入口、目录表 | 第一次进来 |
| `RUN_GUIDE.md` | 从装系统到跑完一场的完整步骤（21 KB） | 换一台新 Pi |
| `pi_stack/README.md` | 软件包结构、每个包做什么、`start_match.sh` 用法 | 改包结构 |
| **`pi_stack/docs/FIELD_RUNBOOK.md`** | **现场四条命令、参数表、手算几何、症状对照、日志位置** | **每次上真车** |
| `pi_stack/docs/FIX_NOTES.md` | 39 节按时间排的工程日志（每个 bug 的现象 → 证据 → 改法） | 想知道"为什么这样写" |
| `pi_stack/docs/bringup_checklist.md` | 接线 → agent → 轮子符号 → odom 标定 → 雷达/相机 → 升降 | 硬件事变 |
| `pi_stack/docs/field_measurement_sheet.md` | 现场要量的 11 个数 | 换场地 |
| `pi_stack/docs/hardware.md` | 硬件清单、固件归属、odom 刻度 | 换件 |
| `pi_stack/docs/micro_ros_contract.md` | ESP32 侧必须提供什么 | 改固件 |
| `pi_stack/docs/trails/README.md` | 11-20 / 11-22 的 bench 记录说明 | 复盘 |

## 7. 已知的整理空间（未动手，列在这里免得再查一遍）

1. `pi_stack/docs/trails/` 8 MB 的历史日志与回放可以整体移到 `docs/trails/2026-11/`，
   或者挪出仓库（它们只服务一次复盘）。
2. `pi_stack/tools/` 可以按第 5 节分成 `tools/field/` 与 `tools/bench/`；
   **但注意** `solve_lines_csv.py`、`pad_pic.py`、`replot_scan.py` 之间有 `import`，
   分目录要一起改，收益不大。
3. `models/7503car/` 是 `model-URDF/URDF/7503car/` 的子集，可以只留一份（需要确认没人再引用 `models/`）。
4. `remote_field.sh`、`remote_table3.sh` 会起静态 `map->odom`，与新的雷达链冲突；留着但要在
   `pi_stack/README.md` 里标一句"雷达接管后不要用"（本文件与 runbook 已标）。
5. `docs/FIX_NOTES.md` 已经 1677 行、44 个小节，缺目录；补一个目录即可（见提交记录）。
