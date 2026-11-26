# 现场运行手册（2026-11-26 版）

这份文档只讲一件事：**把车放到 START 垫上之后，按什么顺序跑，出问题看哪里。**
背景知识（为什么这样设计）在 `FIX_NOTES.md`，硬件与接线在 `bringup_checklist.md`，
量测表在 `field_measurement_sheet.md`。本文记录的是 2026-11-26 晚上真正跑通的那一套。

---

## 0. 一句话流程

```bash
# 树莓派上，按顺序四条
bash ~/7503_GroupProject/pi_stack/sensors_only.sh    # 传感器 + 网页数据源
bash ~/7503_GroupProject/pi_stack/pose_daemon.sh     # 雷达求解器（map->odom 由它发布）
bash ~/7503_GroupProject/pi_stack/preflight.sh       # 只打印，不拦路
bash ~/7503_GroupProject/pi_stack/launch_run.sh      # 游戏状态机 + 监工 → 开跑
```

PC 侧双击 `pi_stack/pc/run_all.cmd` 也能一口气做完上面四步（含开看板、5 秒反悔窗口、跟日志）。
停机：`bash ~/7503_GroupProject/pi_stack/stop_mission.sh`（只停车与状态机），
`bash ~/7503_GroupProject/pi_stack/stop_all.sh`（连传感器一起停）。

---

## 1. 机器与设备

| 项 | 值 |
| --- | --- |
| 主机名 | `rsi-bd-11`（IP 随网络变，优先 `ssh rsi-bd-11.local`；实验室热点段是 `192.168.43.51`） |
| 私钥 | 本机 `C:\Workplace\.ai-ssh\rsi-bd-11_ed25519`（不带 `-i` 会 Permission denied） |
| 底盘 | `/dev/esp32` → `ttyUSB0`（micro-ROS，921600） |
| 雷达 | `/dev/oradar` → `ttyACM0`（MS200，230400） |
| 相机 | Camera Module 3，`/camera/image_raw`，640×480 @ 15 fps |
| 网页数据源 | `tools/real_feed.py --port 8097`（`/cam.jpg`、`/telemetry.json`、`/map.png`、`/map.html`） |
| 看板 | PC 侧 `tools/live_stream.py --real <pi>:8097 --origin 2.72,1.00,3.1416 --port 8790` |

`/tmp` 每次重启清空：所有日志与临时脚本都会消失，但 `~/7503_GroupProject/pi_stack/` 下的脚本是持久的。

---

## 2. 每个脚本干什么

| 脚本 | 作用 | 看什么 |
| --- | --- | --- |
| `sensors_only.sh` | 清栈 → bringup（相机/雷达/串口）+ `real_feed` | `rates {'cam': ~14, 'scan': ~10, 'odom': ~24}`、`/map.png` 返回 200 |
| `pose_daemon.sh` | 重启 `tools/lidar_pose.py --publish --mirror --yaw-deg 90 --frames 8 --off-x 2.72 --off-y 1.00 --off-yaw 180` | `/tmp/lidar_pose_daemon.log` 里 `pose (x, y, yaw) from N lines on M walls` |
| `preflight.sh` | 六项只读检查：有没有残留 manager / 有没有静态 `map->odom` / bringup / real_feed / 求解器在跑且能解 / 相机与轮速 | 末行 `all ok` 或 `offset from the pad centre: …` |
| `launch_run.sh` | 起 `game_manager`（`use_nav2:=false use_docking:=true direct_drive:=true`）+ `mission_supervisor --geometry --timeout 900`，并 `pose_reanchor true` | `/tmp/tb_gm.log` |
| `field_now_lidar.sh` | 一条命令起全套（含 manager），并把任何静态 `map->odom` 发布者杀掉 | 三次 `map→odom` 采样 |
| `go_pad.sh [run]` | 只重启求解器并打印 `pose / pad off / wheels / 静态 TF 数 / manager 数`；带 `run` 再起 `launch_run.sh` | 五行读数 |
| `watch_pose.sh` | 1 Hz 把 `pose_x/y/yaw + lidar + state + score + vx/wz` 追加到 `/tmp/tb_watch.log` | 复盘用 |
| `verify_field.sh` / `verify_dock.sh` | 核对线上参数（`rack_*`、`rack_hold`、`via2`…）与节点里的探针字符串 | 逐行 `参数 = 值` |
| `deploy_pi.sh` | 部署 `game_manager_node.py` + `game_params.yaml`：备份 → 替换 → AST 校验 → 打印 md5/inode/探针 | `PI AST OK …` |
| `run_lidar.sh` | 求解器的完整启动参数（老的长版本，含注释解释每个开关） | — |
| `stop_mission.sh` / `stop_run.sh` / `stop_all.sh` | 五连零速 → 杀 supervisor/manager（`stop_all` 再杀传感器） | `pgrep` 为空、`raw ±0.0001` |
| `quick_check.sh` / `restart_sensors.sh` | 30 秒预检 / 只重启传感器 | — |
| `remote_field.sh` | 老的一体脚本：**会起静态 `map->odom`**，雷达接管后不要再用 | — |

PC 侧（`pi_stack/pc/`）：

| 文件 | 作用 |
| --- | --- |
| `run_all.cmd` | ping → 开看板 → `go_pad.sh` → 5 秒反悔 → `launch_run.sh` → 跟日志 |
| `stop_all.cmd` | 停车与状态机 |
| `log.cmd` | `log.cmd` 跟 gm 日志；`log.cmd sup|lidar|watch|all` 跟其他路 |

---

## 3. 现场参数（2026-11-26 线上值）

```yaml
mission_timeout: 600.0        # 3 分钟不够：一次转头搜索就要 22 s
end_scan_timeout: 30.0        # END 现在要绕柱子走车道，20 s 会在进近途中到期
rack_scan_timeout: 15.0
rack_dock_timeout: 48.0       # 架前静置 2.5 + 转头搜索 22 + 居中 3 + 推进 8，25 s 不够
dock_timeout: 25.0            # 投放槽位仍按 25 s
rack_hold: 2.5                # 到位先站住
rack_turn_step: 15.0          # 转头搜索每步 15°
rack_turn_amp: 32.0
rack_turn_rate: 0.16          # rad/s（约 9°/s）
rack_turn_settle: 0.9         # 每步停 0.9 s 让解码器拿安静帧
rack_qr_far: 1.00             # 1 m 内的一帧也收（门限仍要 3 条中值才动）
rack_scan_strafe: 0.0         # 不再左右横移（会撞架腿）
rear_dock_enabled: false      # 绝不绕后面
stop_range: 0.3700            # 相机到牌 0.371 m
camera_pitch: 0.1920          # 11°（相机是物理垫起来的，这个键对真机无效，仅仿真用）
rack_a_x/y: 1.6690 / 0.5190   # 接近点 = 牌 x + 0.48
rack_b_x:   2.3670
rack_c_x:   1.8640
rack_d_x:   2.4720
rack_d_y:   0.3480            # 南移 2 cm：否则投放时蹭 slot 3 里的 A
rack_a_via_x/y/yaw: 1.62 / 0.72 / 3.1416
rack_d_via_x/y/yaw: 2.78 / 1.000 / -1.5708
rack_d_via2_x/y/yaw: 2.78 / 0.368 / 3.1416
narrow_lane_racks: ''         # 打开会让 A、D 都无法居中（只送 2/4）
```

---

## 4. 改参数前必须知道的手算几何

| 事实 | 数值 | 为什么重要 |
| --- | --- | --- |
| 车体 | 0.2288 × 0.189 m | 走廊、停靠点的余量都按这个算 |
| START 柱 | 中心 (2.48, 0.66)，12 cm 方柱，牌法线 45° | 车从西南读；C→D 倒车时车尾会扫到它 |
| END 柱 | 中心 (0.74, 0.36) | 原来两段式进近会横穿柱子，已改成三段车道 `lane_y = ty + 0.26` |
| 牌的位置 | 架中心 **+0.07 m**（A 中心 1.119 → 牌 1.189） | `rack_*_x` 是**车心**：要 0.48 m 中心距就写 牌 x + 0.48 |
| 相机前伸 | 0.1086 m；水平半视场 ±17.9°；牌 3.86 cm | 相机离牌 0.235 m 时牌一进画面就出画（曾因此 0/4） |
| A/D 走廊 | 柱子充气东界 2.71，东墙充气西界 2.84 → **只有 0.13 m** | 车心只能走 x = 2.78；放 2.85 会出界，规划器绕路又蹭柱子 |
| 架 D 与柱子之间 | 0.16 m 净缝 | 车体 0.23 m，过不去，必须绕走廊 |

---

## 5. 雷达链（`tools/lidar_pose.py`）

**它做什么**：每帧扫描拟合直线 → 用线段方向定航向（四个墙法向投票）→ 两轴最小二乘解 x/y →
发布 `map→odom`。垫上通常只支持一轴（只看到两面墙），此时另一轴保留里程计。

| 参数 / 约定 | 值 |
| --- | --- |
| 安装角 | **90°**（曾以为 96°，是病态的平移场拟合；车体自遮挡半平面实测 +91° 支持 90°） |
| 倒装 | **先转安装角、再把车体系 y 取反**（顺序反过来就会画出斜掉的点云） |
| 墙模型 | `--x0 0.0 --y0 0.0 --w 3.02 --h 2.00`（隔板就立在评分区印刷线外沿，实测 40 内点 / 中位 0.025 m） |
| 多帧中值 | `--frames 8`：静止时逐束 σ 从 5 mm 降到 2 mm |
| 丢线 | `LINE_MIN_PTS` 太粗，现按线长放宽（每 10 cm 至少一点）：3 m 处束距 9 cm，1.1 m 的远墙只有二十几点 |
| 不投票 | `PRIOR_GATE 0.60`：离先验超过 0.6 m 的"墙"是货架面/木轨，不参与 |
| 不发布 | 少于 2 条线、两轴支撑不足 `SUPPORT_MIN 0.40`、单轴残差 > 0.30、跳变 > 0.45 m 全判 `no fix` |
| 发布 | `/lidar_pose`、`/wheel_pose`（用启动时冻结的锚点，显示"完全不修正时轮子会说到哪"）、`/lidar_status` |

**已知未修的偏差**：车停在垫子正中时，求解器读 **(2.82, 1.04)**，比 (2.72, 1.00) 偏 +0.10 / +0.04 m。
四次测量一致，判为"挡板立在评分区印刷线外、模型按印刷线算"。改模型（把 y0 推到 −0.04）会让 x 完全跑偏
（曾解出 (0.97, 1.05)），所以**保持现状**：偏差是常数、四架二维码会重锚，mission 不受影响。

---

## 6. 症状 → 原因 → 处理

| 页面 / 日志 | 原因 | 处理 |
| --- | --- | --- |
| 横幅 `solver running: no fix: N line(s) in view, need 2` | 车没进场地 / 只看到一面墙 | 车放回垫子；若在场地角上就转个方向 |
| 横幅 `solver stopped publishing N s ago` | 求解器进程没了（Pi 重启后常见） | `pose_daemon.sh` |
| 蓝色（wheels）与青色（lidar）箭头差 1.7 m | `/odom_raw` 不为 0（编码器计数在 ESP32 上，Pi 重启不清零），种子被当成 `map→odom` 写死 | 重插 ESP32 / 断底盘电池让 odom 归零，再起求解器 |
| `no map -> base_link TF; docking aborted` | 求解器在对接期间停发 TF | 已修：门控分支改为冻结重发 |
| `docking with rack X failed on its front face; skipping it` | 正面牌一直读不到 | 正常兜底（绝不绕后面）；检查牌是否被挡 |
| `docking with rack X ran out of time (phase push)` | `rack_dock_timeout` 不够 | 现在 48 s |
| `no QR on the front face; going round to the back` | 旧代码（`_go_round_back` 现已 `return False`） | 若还出现说明部署了旧节点 |
| 页面不出图但 `cam.jpg` 正常 | `POINTS` 截断把点裁光过；现在裁剪留了 0.30 m 余量 | 重启 `real_feed` |
| Pi 突然掉线（ping 不通） | 电池/DC 头；`vcgencmd get_throttled` 重启即清零不能作证 | 看电源，插好再起栈 |

---

## 7. 日志在哪

| 路径 | 内容 |
| --- | --- |
| `/tmp/tb_gm.log` | 状态机全部日志（`START QR in view`、`slot plan`、`staging at`、`under rack A: pushed …`、`delivered …`） |
| `/tmp/lidar_pose_daemon.log` | 求解器每帧 `pose (…)`，含 `from N lines on M walls` |
| `/tmp/tb_pose.log` | `watch_pose.sh` 的 1 Hz 时间线 |
| `/tmp/tb_watch.log` | pose + state + score + 轮速 |
| `pi_stack/docs/trails/` | 已归档的 bench 现场记录（11-20 / 11-22） |

Pi 重启后 `/tmp` 全空 —— 要留证据就先 `scp` 回来。

---

## 8. 一次成功的整场长什么样

```
START QR in view; squaring the body up
slot plan: A->3, B->1, C->2, D->4 (14.0 m)
staging at (1.62, 0.72) before rack A
rack QR confirmed: RACKA_75CS
rack A: no plate in frame after standing still; turning in place slowly through [+15, -15, +30, -30, +0] deg
plate centred; rack centre (1.122, 0.649) from the QR
under-rack push for rack A: 0.553 m
under rack A: pushed 0.553 m of 0.553 m (centre from QR)
… LIFT_UP → DRIVE_TO_DEST → SPIN_END → drop slot …
shipment delivered (1 total, score 5)
```

判断标准：`staging` 出现 → 每个架都有 `rack QR confirmed` → `pushed … of 0.553 m` → `delivered` 累计到 4。
