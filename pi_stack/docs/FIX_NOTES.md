# 修复说明（2026-11）：自动导航到 A→B→C→D 并取货放货

结论：原来的状态机**按 A→B→C→D 的顺序**走是对的，但货架坐标、货架尺寸/朝向、取货动作、底盘接口有问题，
真车上基本跑不通。本次修改的目标是让"逻辑上能跑通"的东西也"几何上能跑通"。

## 目录

- 1        发现的问题和依据
- 2        修改了什么
- 3        新的流程
- 4        验证了什么、没验证什么
- 5        已知的限制
- 6        2026-11-17 更正：货架坐标（上一版的 1.3 判断错了）
- 7        2026-11-17 仿真扩容：24 种顺序、失效注入、摆位误差
- 8        2026-11-17 收掉上面两条
- 9        2026-11-17 修正：仿真里的 Nav2 是"瞬移"，路径会穿过货架
- 10       2026-11-17 修正：全向底盘、0.32 m 圆、以及"对接时 Nav2 和节点抢方向盘"
- §11      2026-11-17 第二次修正：车体全程不转
- §12      2026-11-17 第三次修正：背面举架（两面二维码，真的是绕过去扫）
- §13      2026-11-17 第四次修正：无用路径（可见性图最短路 + 换顺序 + 缩短接近距离）
- 14       2026-11-17 实测：背面读码会不会更快？
- 15       2026-11-17 投放槽位改成按距离挑（不是按送达次序）
- §16      2026-11-17 装机与交件修补（全仓审计后的一批小改）
- 17       2026-11-18 用整车 CAD 重算相机与雷达几何
- 18       2026-11-18 策略穷举：哪种取货顺序/正背面组合最快
- 19       2026-11-20 取货顺序改成字母序 A→B→C→D
- 20       2026-11-20 第三次全仓审计：URDF 包在 ROS 2 里根本加载不了
- 21       2026-11-20 第一次上真机（Raspberry Pi 5 / ROS 2 Jazzy）暴露的三个问题
- 22       2026-11-20 传输方式从 WiFi-UDP 改成串口
- 23       2026-11-20 真机第一次跑起来：CRLF 吃掉 lift_bridge（exit 127）
- 23.1     同一次真机会话里确认的健康项
- 24       2026-11-20 键盘遥控（web teleop）＋ fake_base 其实是差速模型
- 25       2026-11-20 自建串口固件跑通：编码器缺上拉、Pi 侧 serial_base
- 26       2026-11-20 四轮不一致的真相：不是机械，是测速量化
- 27       2026-11-20 相机标定工具（`camera_calibrate.py`）＋ 棋盘格图
- 28       2026-11-20 Pi 5 在桌面标定时反复断电：是供电，不是"晃棋盘"
- 29       2026-11-20 真机相机实测：视场只有 36°×27.5°，不是 66°
- 29       Camera field of view measured on the bench (2026-11-20)
- 30       2026-11-20 整机 bench（真轮子 + 真舵机）
- 31       2026-11-20 离场建图：用假里程 + 合成雷达扫出一张带货架的 field 图
- 32       全链排练跑满 4/4：货架在静态图里不能是"致命障碍"（2026-11-20）
- 33       全链排练从 422 s 压到 179.5 s：真瓶颈是 qr_scanner（2026-11-20）
- 34       真车首轮 bring-up：六项轮子方向全 PASS（2026-11-20）
- 35       供电预算：整机满载把 5 V 拉到 4.72 V，Pi 直接重启（2026-11-22）
- 36       掉线不是掉电：是 WiFi 链路断（2026-11-22 更正）
- 37       bench 用 `direct_drive` 走直线的移速路径（2026-11-22）
- 38       举起的货架必须当车的一部分来避让（2026-11-22）
- 39       2026-11-22 绕行必须避开四面墙；回放不再画"影子货架"

> 每节都是"现象 → 证据 → 改法"的顺序，按时间倒着读最省事：越靠后的节越接近现在的代码。

## 1. 发现的问题和依据

### 1.1 货架 C、D 的位置互换（高置信度）
课程示意图（Game Field Map，带字母）、物理场地照片和演示视频都显示：

* **A、C 靠近目的区，D、B 靠近起点区**；A 和 D 在同一侧墙边，B 和 C 在另一侧。
* 视频里 "Scan the Rack D QR code" 的画面中，D **紧挨着 START 立柱**。

原配置：A (1.275, 1.580)、D (1.325, 0.200) 靠近目的区；B (1.825, 0.510)、C (1.925, 1.720) 远离目的区——
**C 和 D 的 x 反了**（相差约 0.6 m），与示意图矛盾。这一点与坐标系左右手无关。

### 1.2 货架尺寸与朝向（高置信度）
* 货架是**龙门架，140 mm（x，深）x 350 mm（y，宽）**。示意图里的黄色矩形是 357 x 109 mm，图纸标注 `350.00` 和 `140.00` 对应这两个尺寸。
  原配置按 150 x 140 mm 的小方块处理。
* **二维码标签在朝起点一侧（+x）的那一面**，机器人从起点这一侧正对着开过去（视频、照片均如此）。
  原配置从 ±y 方向（货架的短边端头）接近，相机根本看不到标签，而且接近位姿的车体与货架重叠。

### 1.3 货架左右（中等置信度，请现场确认）
示意图里的货架位置换算到图纸坐标系后，与图纸尺寸链推出的 4 个图标位置吻合到 13–23 mm（镜像换算），旋转换算则差约 1 m。
也就是说示意图与图纸坐标是镜像关系。视频里测得货架端头到侧墙的间距 A ≈ 0.36 m、D ≈ 0.25 m，
与"A、D 在 y 小的一侧"的估计（A 0.35 m、D 0.21 m）吻合，与另一种解释（A 0.13 m、D 0.44 m）不吻合。
所以估计的真实中心（map 坐标，原点在左下角，x 向起点，y 向上）：

| 货架 | 估计中心 | 原配置 |
| --- | --- | --- |
| A | (1.130, 0.525) | (1.275, 1.580) |
| B | (1.830, 1.385) | (1.825, 0.510) |
| C | (1.320, 1.695) | (1.925, 1.720) |
| D | (1.920, 0.385) | (1.325, 0.200) |

**这些是估计值，不是实测。** `docs/field_day_checklist.md` 第 5 节给了 10 秒自检和量法。

### 1.4 取货没有闭环
原流程：Nav2 开到"离货架 0.35 m"，然后发 `/lift_cmd up`。机器人从来没有钻进货架；`/lift_cmd` 也没有任何节点订阅
（固件只有 `servo_s1/s2` 的 `Int32`）。

### 1.5 底盘接口与固件不一致
* 固件把里程计发在 `odom_raw`，坐标系 `odom_frame` → `base_footprint`，时间戳来自 agent 时钟（固件没调 `rmw_uros_sync_session`，
  时间戳是"开机以来的秒数"）。`odom_to_tf` 和 Nav2 订阅的是 `/odom`。真车上没有 `/odom`，也没有 TF，Nav2 起不来。
* 固件没有 `cmd_vel` 超时。底盘通过 WiFi 连接，一旦断线或 Nav2 崩溃，小车保持最后一条速度继续开（碰撞扣分，也不安全）。

### 1.6 投放槽位放不下
货架 0.35 m 宽，原来 4 个投放点沿 y 排一列（0.45 … 1.62），首尾货架会超出目的区（y 0.30–1.70）。整个目的区 1.4 m 宽，一列也放不下 4 个。

### 1.7 排练只验证了一部分
`desk_mode` 关了雷达避障、冻结 AMCL、用 `fake_base`，二维码由 `mission_supervisor` 在到达时注入。
它证明了状态机顺序和 Nav2 action 衔接，没有证明定位、避障、读码。（他们自己的文档也写了这一点。）

## 2. 修改了什么

| 位置 | 修改 |
| --- | --- |
| `pi_stack/tools/make_game_params.py` **（新）** | 输入 4 个货架中心，生成 `game_params.yaml`：接近位姿（START 侧、朝 -x）、2x2 投放槽位和停靠点；并检查车体与墙/其余货架的间隙（考虑"此刻哪些货架已被搬走"），有碰撞就报错 |
| `game_manager/config/game_params.yaml` | 由上面的脚本重新生成；新增 `use_docking`、`stop_range`、`stage_distance`、`v_servo` 等参数 |
| `game_manager/game_manager/motion.py` **（新）** | 视觉伺服 `servo_cmd`、沿线行驶 `line_cmd`（前进/倒车都保持车身朝向） |
| `game_manager/game_manager/game_manager_node.py` | 新增状态 `DOCK_RACK`（二维码视觉伺服 → 沿货架法线开到货架正中）、`DOCK_SLOT`（沿线开进投放槽）、`EXIT_SLOT`（倒出）；二维码看不到时左右扫视；等 END 时原地慢转找码；到不了投放点时不再结束整场比赛，而是就地放下继续下一个；`use_docking:=false` 恢复旧行为 |
| `qr_scanner/decoder.py`、`geometry.py` **（新）**、`qr_node.py` | 解码时同时返回四个角点；用 `solvePnP` 算出标签相对相机的 `fwd/left/up/bearing`，发布到 `/qr_detection`（JSON）；`/qr_fast_mode` 切换 3 Hz / 8 Hz 解码；640 宽的图也做 2x 放大候选（0.45 m 处成功率 83%→100%）；读 `CameraInfo` 的焦距 |
| `robot_bringup/scripts/odom_to_tf.py` | 订阅 `/odom_raw`，发布修正后的 `/odom`（坐标系 `odom`→`base_link`）和 TF；时间戳改用树莓派时钟 |
| `robot_bringup/scripts/lift_bridge.py` **（新）** | `/lift_cmd` 的 `up`/`down` → `servo_s1` 角度（默认 90 / 50，来自键盘遥控的 z/c 键，**升降方向需上机核对**） |
| `robot_bringup/launch`、`CMakeLists.txt`、`scripts/start_match.sh` | 接入 lift_bridge；新增 `--qr-side`、`--no-docking` 选项；相机俯仰角传给二维码节点 |
| `robot_navigation/config/nav2_params.yaml` | AMCL 和障碍层忽略 0.30 m 以内的回波（抬着的货架腿）；碰撞监视器改用 ±0.13 m 的窄多边形（货架腿在 0.15–0.18 m 处，否则抬起货架后小车会被自己的货架"冻住"） |
| `robot_navigation/maps/field.pgm`、`tools/make_field_map.py` | 静态图只画墙，不再画货架（货架会被搬走，画进去就是幽灵障碍） |
| `chassis_firmware/main/main.c` | 加 500 ms `cmd_vel` 超时（定时器里检查，agent 掉线也会停车）；`rmw_uros_sync_session` 后再取时间 |
| `docs/*`、`RUN_GUIDE.md` | 更新旧坐标，新增检查表步骤和运行指南 |
| `pi_stack/tests/` **（新）** | 不需要 ROS 的测试（见下） |

## 3. 新的流程

```
WAIT_START ─START─► DRIVE_TO_RACK ─► WAIT_RACK_QR ─RACKx_─► DOCK_RACK ─► LIFT_UP
   (在起点 START 侧, 朝 -x,        (看不到就左右扫视)   (视觉伺服+沿线      │
    相机离标签 0.25–0.40 m)                              钻进货架)           ▼
                                                                       DRIVE_TO_DEST (停靠点, 投放点后 0.35 m)
 ... ◄─ EXIT_SLOT ◄─ LIFT_DOWN ◄─ DOCK_SLOT (沿线开进槽位) ◄────────────────┘
```

## 4. 验证了什么、没验证什么

在没有 ROS 的环境里用假世界验证（`tests/`）：

| 测试 | 结果 |
| --- | --- |
| `test_game_manager_sim.py`：**真正的** `game_manager_node.py` 在运动学假世界里跑 7 个场景 | 全部符合预期：标准场景 4/4 送达、0 碰撞；货架提示偏 8 cm、没有二维码几何（用名义中心）、车体只有 1.5 cm 余量、Nav2 第一次失败重试，均为 4/4；C/D 提示互换时跳过而不乱抬（A、B 送达）；**原配置在同一块场地上 0 个送达** |
| `test_qr_geometry.py`：5 cm 二维码经 640x480 针孔相机投影后解码 + `solvePnP` | 0.45 m 内误差 fwd < 1 cm、left < 0.3 cm；0.45 m 内无解码失败；0.55 m 开始不可靠（5 cm 的码） |

没有验证（请上机）：

* **固件**：改动没编译、没烧录（环境里没有 ESP-IDF）。改动很小（在 `main.c` 里搜索 `CMD_VEL_TIMEOUT_MS` 和 `rmw_uros_sync_session`），但需要你们编译确认。
* **真实 Nav2/AMCL/雷达/相机**：假世界里 Nav2 是"瞬移 + 到达误差"，没有避障和定位。
* **升降机构**：`s1_up / s1_down` 的方向和角度；升降是否真的把货架顶离地面；机器人能否真的从货架两腿之间通过（假世界按车宽 0.26 m、货架腿内净宽 0.31 m 假设）。
* **货架实际坐标和左右**（见 1.3）、**二维码实际边长**（默认 0.05 m）、相机视场角和安装位置。
* **时间**：假世界里 4 个货架分别在约 27、75、113、147 s 送达（2026-11-17 改成沿真实路线行驶后；旧数字 28/72/116/161 是瞬移时代的），**余量约 26 s**。真车比这慢的话只能送 3 个；
  可以在 `game_params.yaml` 里把 `v_servo`、`v_line` 提高，或提高 DWB 的 `max_vel_x`。

## 5. 已知的限制

* A 的正前方 0.7 m 处就是 D（取 A 时 D 还在场上），所以 A 的接近距离只有 0.25 m，余量约 11 cm。A 的坐标要量准。
* `/qr_detection` 的距离与 `qr_side` 成正比，量错二维码边长，进货架的距离就会错。
* 货架内净宽只比车宽大 1–3 cm 的话，需要小心调 `v_servo`；伺服在二维码出画面后改用"中位数标签位置"继续控制，不依赖最后一帧。
* 里程计时间戳用树莓派时钟（`use_pi_clock`），不依赖固件的时间同步。

## 6. 2026-11-17 更正：货架坐标（上一版的 1.3 判断错了）

上一版说「示意图与图纸是镜像关系」，据此把字母按镜像配对，得到 A(1.130,0.525)、B(1.830,1.385)、
C(1.320,1.695)、D(1.920,0.385)。**这个配对是错的：那是把图纸的 y 读反了。**

重新量了一遍（`QR Code and Gamefield.pdf` 第 2 页按 420 dpi 出图，先用 3020×2000 场地框和
800×1400 目的区标定，两者都回到 15 mm 以内）：

* 目的区实测 y 300–1700 mm、场地框 3020×2000 mm，说明图纸的 y 就是**从下往上**，不需要镜像；
* 四个货架框实测 140×350 mm，与图纸标注 `140.00`/`350.00` 一致；
* 第 3 页的 Game Field Map 是第 2 页**顺时针旋转 90°**（不是镜像）：map 的上方 = −x，map 的左方 = −y。
  于是 A 在远侧偏左、C 在远侧偏右、D 在起点侧偏左、B 在起点侧偏右。

| 货架 | 旧值（错） | 新值（量测） | 偏差 |
| --- | --- | --- | --- |
| A | (1.130, 0.525) | **(1.334, 0.321)** | +204 / −204 mm |
| B | (1.830, 1.385) | **(1.935, 1.610)** | +105 / +225 mm |
| C | (1.320, 1.695) | **(1.135, 1.460)** | −185 / −235 mm |
| D | (1.920, 0.385) | **(1.835, 0.621)** | −85 / +236 mm |

旧值的每一对都是「真值的 y 镜像 + 字母配对」，所以看起来自洽——**仿真也抓不到**，因为仿真里的
货架和机器人读的是同一张表。真车上的后果：接近位姿整体偏 20–25 cm，`strict_rack_match: true`
下遇到腿挡路或码读不到就直接超时跳过。

顺带两处相关改动：

* **顺序改为 D→B→A→C**（先按 D→B→C→A 排过，实测不是最快，见 §7）。A、D 在 x 上只差
  0.50 m、两个 350 mm 宽的框在 y 上重叠 50 mm；当初把 A 放最后，是因为 0.32 m 的车体方块在
  A 的接近位姿上会压到 D 的近角。**方块换成实测的 0.249×0.214 m 之后这个冲突就消失了，
  24 种顺序全部能送完**，于是顺序按时间选，D→B→A→C 比 D→B→C→A 省 12 s。A 的接近距离也从
  0.25 m 放宽到 0.40 m。
* 新增 `tests/test_field_layout.py`：三张表（`make_game_params.RACK_CENTRES`、`make_field_map.RACKS`、
  `game_params.yaml`）必须逐值一致、每个点在图纸量测值 ±60 mm 内、字母位于示意图规定的象限、
  位姿在场地内。把旧表塞回去会报 8 条错误。

这份坐标仍是从**图纸**量的（标称位）。货架是可移动的，赛前必须用卷尺把四个中心复核一遍，
按实测值改 `tools/make_game_params.py` 的 `RACK_CENTRES` 再重跑生成脚本。

## 7. 2026-11-17 仿真扩容：24 种顺序、失效注入、摆位误差

`tools/order_study.py` 把 24 种取货顺序都跑一遍（真节点、假 ROS，见 `tests/sim_harness.py`）：

| 顺序 | 送达 | 平均用时 | 撞货架 | 备注 |
| --- | --- | --- | --- | --- |
| **D→B→A→C** | 4 | **149.1 s**（5 seed：148.2–149.9） | 0 | 当前采用，比原顺序省 12 s |
| D→C→A→B | 4 | 150.1 s | 3/5 seed 擦到腿 | 时间接近但会扣分 |
| A→C→D→B | 4 | 152.3 s | 0 | |
| D→B→C→A | 4 | 161.1 s | 0 | 上一版采用的顺序 |

结论：footprint 修正之后**没有哪个顺序是"必须的"**，24 种都能 4/4 送达；差别只在时间和
是否擦到货架腿。原来的 A 冲突是 0.32 m 方块带来的假问题。

`tests/test_mission_mc.py` 追加的失效注入（每项都断言，进 CI）：

| 场景 | 结果 |
| --- | --- |
| 名义 ×8 seed | 4/4 送达，平均 160.9 s、最差 162.1 s，**距 180 s 剩 17.9 s** |
| 车速降到 0.8×（0.176 m/s） | 仍 4/4，172.1 s；0.7× 时 180.1 s **超时** |
| Nav2 拒一次目标 | 自动重试，4/4，162.8 s |
| Nav2 连拒两次 | **只重试一次，放弃该货架**：3/4，130.7 s，分数 15 |
| `/qr_detection` 没有位姿（只有文字） | 回退到标称中心，4/4，166.4 s |
| 升降完全不动（舵机/桥断了） | 0 送达，货架位移 0 mm，9 次 `lift_cmd` 全落空，**但状态机报 DONE、不报错** |
| 货架摆位偏 30/60/100 mm | 全部 4/4（视觉伺服把它拉回来） |
| 取货顺序（当前 D,B,A,C） | 4/4，平均 149 s |

两条要动手的：**（1）连续两次 Nav2 失败就丢一个货架（−5 分），3 分钟预算里够再试一轮，
重试上限可以放到 2–3 次；（2）升降失效时没有任何校验就把流程走完——抬起后可以用货架二维码
在 map 里是否跟着车动来判定"真的挂上了"，否则应当报警而不是静默 DONE。**

## 8. 2026-11-17 收掉上面两条

**Nav2 重试**：`nav_retries`（默认 2）取代写死的"只试一次"，接近货架和接近投放点都用它。
仿真复核：连拒一次、连拒两次都 4/4 送达（152.1 s / 152.9 s）；连拒三次刚好丢一个货架
（3/4，分数 15），剩下三个照常送完，不超时。

**升降确认**：`lift_bridge` 收到 `/lift_cmd` 后把同一个词回送到 `/lift_state`；`game_manager`
在 `lift_ack_timeout`（默认 1.0 s）内没看到回送就重发，`lift_retries`（默认 2）次仍无回音则：

1. `LIFT_UP`：发 `ERROR`，进新状态 `BACK_OUT`（`v_exit` 倒车，距离取 `plate_to_center` 与
   `stage_distance/2` 的较大者），倒出来才停机——不能停在货架底下；
2. `LIFT_DOWN`：只报 `ERROR` 并让本轮不计分，因为货架已经在槽位里，没有更好的补救；
3. 结束时把原因发到 `/mission_result`（`lift not acknowledged`），`/game_state` 照旧是 `DONE`。

失效注入复测：`lift_dead=True` 时 17.3 s 处放弃，4 条 `/lift_cmd`（3 次 up + 收尾 down），
`/mission_result = 'lift not acknowledged'`，机器人始终没进投放区，货架位移 0 mm。

**这条 ack 能保证什么、不能保证什么**：舵机是开环的，`/lift_state` 只证明"桥节点收到并下发
了角度"。桥没启动、话题名打错、DDS 掉线都能立刻抓出来；**舵机线松了、机械卡死却仍会回 ack**。
后者只能靠肉眼或加限位开关，赛前那一次试抬必须看货架是否真的离地。

## 9. 2026-11-17 修正：仿真里的 Nav2 是"瞬移"，路径会穿过货架

**问题（有人看视频时指出的）**：录像里机器人（连着抬着的货架）会从别的货架中间穿过去。
原因不是状态机，而是 `tests/sim_harness.py` 里的假 Nav2：它一开始只是"算一个 ETA，到点把车
瞬移到目标位姿"，**路径从未被检查过**。把每次瞬移的直线段按 2 cm 采样后统计，名义场景一次
任务里有 **2 段**穿过货架：

| 时刻 | 状态 | 跳了多远 | 穿过谁 |
| --- | --- | --- | --- |
| 23.3 s | `DOCK_SLOT`（抬着 D 去槽位） | 1.29 m | 货架 A |
| 68.2 s | `DOCK_SLOT`（抬着 B 去槽位） | 1.37 m | 货架 C |

真 Nav2 不可能这么开（0.249×0.214 m 的 footprint 会绕），所以录像里的穿帮是**仿真保真度问题**，
但它同时说明**以前的用时统计偏乐观**：直线距离被当成了实际里程。

**改法**（`tests/sim_harness.py`）：

1. 新增 `plan_route()`：以货架四角外扩 `PATH_INFLATE + 0.05 = 0.16 m` 为候选路点做可见性路由，
   找不到就试两段中转，再不行才退回直线并把 `route_cuts` 加一；
2. 机器人不再瞬移：`_follow_route()` 按 ETA 的比例沿折线推进车体，`check_collisions()` 照旧每步
   跑，所以**路径撞架会真的记成碰撞**；
3. `_seg_clear()` 放过起点 0.30 m 内的采样——那是刚抬完货架从架子里倒出来的位置，本来就该在
   footprint 里。

**结果**：

* 四个场景（名义 / 0.7 倍速 / Nav2 连拒 / 升降失效）里，穿架段数从 2 降到 **0**，`route_cuts` 全 0；
* 用时变长但更真实：名义 8 seed 平均 **153.1 s**（原 149.4 s），p95 154.2 s，最坏 154.3 s，余量 25.7 s；
* 0.7 倍速从 168.2 s 变成 **171.4 s**，离 180 s 只剩 8.6 s——这是这次改动里最该注意的一条；
* `test_mission_mc.py` 新增断言"每个 Nav2 目标都拿到了不穿架的路线"，24/24 通过；
* 录像重渲后机器人是连续行驶的，不再是瞬移。

**还没做**：路由用的是"货架矩形外扩 + 直接连线"，不含动力学、不含未知障碍；真车上仍是 Nav2 的
全局/局部规划器说了算。这条只保证"仿真不再说谎"，不代表实车路径。

---

## 10. 2026-11-17 修正：全向底盘、0.32 m 圆、以及"对接时 Nav2 和节点抢方向盘"

上面的 §9 只让路径不再穿架，但 footprint 还是个半径 0.11 m 的圆，车照样在贴着货架腿的
**角落**上穿过去。这次把三件事一起改了。

### 10.1 实测：贴着腿过去有多近

车体按 yaw=π 轴对齐后是 **0.249 × 0.214 m**（半宽 0.1245 × 0.107）。逐段统计"车体矩形 vs
货架腿"最近距离：

| 位置 | 与最近一条腿的净空 |
| --- | --- |
| D 取完往 A 走那一段（leg t=80.0） | **39.3 mm** |
| A 的前侧接近位姿 (1.928, 0.321) | **18 mm** |
| C 的前侧接近位姿 (1.729, 1.460) | **11 mm** |

用户看到"D 路过 A 时撞到 A"，量级就是这个——不是穿过去，是**擦着腿过**。旧规划器用半径
0.11 m 的圆判定，圆比车窄 1.5 cm，所以它认为没事。

### 10.2 改法

1. `_chassis_hits_rack()` 换成 **SAT**（世界 x/y + 货架两条轴，四条轴分离判定），
   `_blocked()/_seg_clear()` 用它；采样步长 0.01 m，规划留白 0.02 m；
2. 车体按 **矩 0.1245 × 0.107** 建模，`PATH_HX/PATH_HY`；
3. `motion.strafe_cmd()` + `_cmd(v, w, vy)`：**节点现在真的发 `linear.y`**。
   麦轮固件（`motor_control_XYR/mecanum_cmd_vel`）本来就读 `linear.x/y/z` 做逆解，
   之前的节点只发 vx，等于把四个麦轮当普通轮子用；
4. 仿真底盘同样积分 `vy`，`Robot.yaw` 不再因为"要开到目标"被迫旋转；
5. **对接时交接方向盘**：`_hand_over()`（节点）在 `DOCK_RACK/DOCK_SLOT` 开始时
   `cancel_goal_async()`，仿真侧看到 `/game_state` 进 `DOCK_*` 也立刻作废还在跑的 Nav2 腿。
   这一条是这次最大的时间来源：以前 Nav2 的腿和节点的对接指令**同时**在发 `/cmd_vel`，
   车被两边拽，对接要 20 多秒才蹭到位。

### 10.3 结果

| 指标 | 改前 | 改后 |
| --- | --- | --- |
| 名义任务时长（8 seed 均值） | 153.1 s | **124.6 s** |
| 名义场景碰撞 | 0 墙 0 架 | 0 墙 0 架 |
| 场景测试 | 7/7 | **7/7** |
| 蒙特卡洛 | 24/24 | **24/24** |
| 抬着货架的航向 | 会被 Nav2 拽着转 | 保持进架航向，出架后再转 |

**还没做**：从背面举架（`rack_*_side = -1` 时先绕到背面、用 peek 位姿读二维码）只写完了
`game_params` 的字段与几何，节点里的 `_rear_arrival()`／`_qr_centres` 还没落地——那一版改到一半
被回退了，因为它在仿真里把 8 cm 误差场景压到 3/4。要做得先补这一块，再重跑 §10.3 的表。

## §11 2026-11-17 第二次修正：车体全程不转

§10 只把"直线行驶"改成了横移，**对接、找牌、终场这三处仍在用角速度**，所以看视频还能看到
"到终点转一圈""到 B 前面还在转"，而且抬着的货架跟着车一起转，0.35 m 的架扫出 0.19 m 半径，
D 从 A 旁边过、B 从 C 旁边过时就把另一个架子扫到了——旧的仿真既没把"抬着的架"算进路径，
也没算它和别的架相交，所以只报了 0 碰撞。

### 11.1 三处残余的转动

| 现象 | 代码 | 原来 |
| --- | --- | --- |
| 终场转一圈 | `_on_motion_tick` 的 `WAIT_END_QR` 分支 | `end_scan_spin_w = 0.5 rad/s`，原地扫 6.3 rad 找 END 牌 |
| 到货架前左右摆 | `WAIT_RACK_QR` 分支 | `rack_scan_sweep_w = 0.35 rad/s`，±0.5 rad 摇镜头 |
| 对接时转向 | `line_cmd` / `servo_cmd` | 用 `w` 修横向误差（差速车的写法） |

### 11.2 改法

1. `motion.py` 新增 `strafe_line_cmd()`（沿直线走、横向误差用 `vy` 消、`w ≡ 0`）和
   `strafe_servo()`（把二维码横移到相机中线上，不转头）；对接、进架、出槽全走这两个。
2. 终场不再扫视：`end_scan_use_pose` 打开后，机器人先横移到 END 牌正前方
   `destination_x + 0.50` 处（先对 y 再对 x，避开已投放的货架），停在那里等牌进画面。
   `end_scan_spin_w` 默认改成 **0**。
3. 找牌改成"横移搜索"：`rack_scan_strafe = 0.16 m` 的横向正弦摆动（0.5 m 处约 ±18°），
   `rack_scan_sweep_w` 默认 **0**；找不到牌时不再转头。
4. 仿真：删掉 `_spin_yaw()`，`_follow_route()` 不再改航向，到点的航向噪声也去掉了——
   **全程 yaw = π**；`World.turns` 统计 `|w| > 1e-3` 的拍数，测试断言它必须是 0。
5. 抬货的占用矩形：`_carried_frame()` 在抬起时用货架自身的 0.14 × 0.35 m（而不是车体的
   0.249 × 0.214 m）去规划绕行路线；`_sat_rect()` 做"载货 vs 站立货架"的 SAT 相交检测，
   相交记进 `carried_hits` 并计一次碰撞。`sync_rack()` 也改成按抓取时的相对偏移搬运，
   不再假设货架永远在车心。

### 11.3 结果

| 指标 | §10 之后 | §11 |
| --- | --- | --- |
| 车体转动（8 seed 累计拍数） | 每段都转 | **0** |
| 载货扫到别的架 | 未建模 | **0**（检测已打开） |
| 名义任务时长（8 seed 均值） | 124.6 s | **130.8 s**，余量 48.5 s |
| 0.7 倍速 | 144.0 s | **153.8 s**（仍留 26 s） |
| 场景测试 / 蒙特卡洛 | 7/7 / 24 项 | **7/7 / 26 项** |

时间变长的原因：不再用转向抄近路，横移的速度上限（0.10–0.12 m/s）比转向慢；换来的
是视频里能一眼看懂"车不转身、货架不甩"。`swapped C/D` 与 `original config` 两个反例场景
现在会明确报出"载货扫架"（6–7 次），说明这个检测确实在工作。

**还没做**：§10 末尾的背面举架。

## §12 2026-11-17 第三次修正：背面举架（两面二维码，真的是绕过去扫）

**背景**：真实场地的照片显示**每个货架的两端各有一块二维码牌**（正面 +x、背面 −x）。
§10 里那版"背面举架"是拿 `rack_*_side` / `peek` 位姿**推**出来的，不读背面码——这在真车上
等于赌几何，地面摩擦、货架被推歪 50 mm 就作废。

**现在的流程**（新状态 `DRIVE_TO_REAR_PAD` → `SPIN_REAR` → `WAIT_RACK_QR` → `DOCK_RACK`）：

1. 正面接近后 `rack_scan_timeout` 秒读不到该货架的牌（或牌上的字母与预期不符）→ 不放弃，
   改走背面。
2. Nav2 送去**旋转位** `rack_{k}_rear_x/y`——货架背面外 `rear back` 距离处、左右各让开一点，
   保证以底盘中心为圆心、半径 `SPIN_R` 转一整圈时不碰任何货架和墙。
3. `SPIN_REAR`：原地转 180°（`spin_w` 0.9 rad/s）。**这是整场唯一允许的转动**，其它任何
   时刻出现角速度命令都会被仿真判为错误。
4. 转身后相机正对背面二维码，正常 `DOCK_RACK` 走视觉伺服 → 抬架。
5. 背面牌上的字母**必须是这一架**，否则照旧拒绝（`at rack X but scanned Y; ignoring it`）。

**几何约束**（`tools/make_game_params.py`）：

| 常数 | 值 | 含义 |
| --- | --- | --- |
| `SPIN_R` | 0.19 m | 载货旋转半径 = hypot(0.175, 0.07)；空车 0.150 m，取大的 |
| `REAR_PAD_BACK` | 0.474 m | 旋转位离货架中心的距离（0.35/2 + 0.19 + 余量） |
| `rear_pad()` | — | 依次试 y 偏移 0/±0.06…±0.30、back 0.474/0.574/0.674，取第一个离所有货架和墙都 ≥ SPIN_R+0.03 的点 |

生成的四个旋转位（`game_params.yaml` 的 `rack_*_rear_x/y/yaw`）：

| 货架 | 旋转位 (x, y) | 最近障碍净空 |
| --- | --- | --- |
| D | (1.361, 0.741) | 55 mm |
| B | (1.461, 1.610) | 66 mm |
| A | (0.860, 0.321) | 131 mm |
| C | (0.661, 1.460) | 201 mm |

**对接不能用 `strafe_line_cmd`**：它假定"车头 == 行进方向"，背面场景车头转了 180°，
会把车往反方向开走（这次就踩到了：`slot docking timed out` + 一路撞墙）。三处对位统一改
`strafe_cmd(pose, 目标点, pose.yaw, ...)`——**体坐标，和车头朝向无关**，`_dock_target()` 负责
把 `centre / s_goal / heading` 换算成那个点。同理，终场对齐 END 牌、找牌横移扫视也都改成
按 `pose.yaw` 走，否则绕背后车头是 0，`vy` 的符号会反。

**仿真侧新增的三件事**：

1. 每架两个可视面（`front` / `rear`），`blind={('C','front')}` 可单独关掉一面。
2. `SPIN_R_EMPTY` 0.150 / `SPIN_R_LOADED` 0.189：`SPIN_REAR` 期间按扫掠圆查货架与墙，
   记 `spin_sweeps`。
3. `turns` 只在**非旋转状态**下出现角速度**命令**时累加（用命令而不是滞后后的角速度，
   否则每次合法旋转结束后的 0.2 s 衰减都会被误判）。

**结果**（`tests/test_game_manager_sim.py` 新增场景 8：C 的正面牌不可读）：

- 8/8 场景通过；场景 8 四架全送达、`spin ticks 382`（背面 190 + 终点 192）、`illegal turns 0`、
  `spin sweeps` 空，全程 158.6 s，END 牌正常读到。
- 终场还有一个坑：绕背后车头朝 +x，END 牌在相机背后，只能等 20 s 超时收场（分数照算，但
  `mission_result` 是 `END QR not seen in time`）。现在 `WAIT_END_QR` 到达固定终点前 0.5 m 后，
  若车头方向不对就进 `SPIN_END` 原地转回 `_front_yaw + π`——**这里必须用
  `destination_x/destination_y` 这个固定中心，不能用"最后一个投放槽"**，否则终点会被算到
  (0.70, 0.52)，离已投的 A 只 0.15 m，旋转扫掠直接扫到它。
- `tests/test_mission_mc.py` 26/26：8 seed 全 4/4，mean **127.0 s**、p95 128.1、max 128.8、
  余量 **51.2 s**；0.7 倍速 148.0 s；`turns == 0`、载货扫架 0、`route_cuts == 0`。
- 送达时刻（seed 1）：**28.9 / 72.8 / 101.7 / 126.8 s**，全程 128.8 s。

**限制**：旋转位是离线算好的固定点，真货架若横向挪了 100 mm 以上，得重跑
`tools/make_game_params.py`；背面牌的读取距离和正面相同（0.30 m 停），太近会丢视野。

## §13 2026-11-17 第四次修正：无用路径（可见性图最短路 + 换顺序 + 缩短接近距离）

起因是看视频时那句"走了很多无用的路径"。量出来的账很直白：

| 项 | 之前 | 现在 |
| --- | --- | --- |
| 8 段 Nav2 目标的路线总长 | **11.7 m**（直线 9.2 m，比值 1.27） | **9.4 m**（直线 9.0 m，比值 1.05） |
| 最差的那一段（B → 投放槽） | 3.37 m（直线 1.39 m，绕 C 两段折线） | 1.04 m（一段） |
| 取货顺序 | D → B → A → C，161 s 量级 | **D → C → A → B**，109 s 量级 |
| 单次接近的路程 | `0.074 + 0.12 + 0.40 = 0.594 m` | `0.074 + 0.12 + 0.30 = 0.494 m` |

三处浪费，各有各的修法：

1. **绕行折线太长**。`tests/sim_harness.py` 的 `plan_route()` 原来是"试 1 个中转点，不行试 2 个"，
   属于碰运气。改成**可见性图 + Dijkstra**：节点是起点、终点、每个货架四角外扩
   `PATH_HX+0.05 / PATH_HY+0.05`（`0.1745 / 0.157`）后的八个角点、以及场地四角；边用
   `_seg_clear()` 判定，并用 dict 缓存。因为车体全程只有 0° 和 180° 两个朝向，外扩后的障碍
   确实是轴对齐矩形，这些角点就是精确顶点，所以折线就是最短路。
2. **顺序来回跨场**。`tools/order_study.py --seeds 2` 重扫 24 种排列：**DCAB 109.0 s 最快**、
   CDAB 118.6、DBAC 118.9（旧顺序）、…、CABD 130.2（且擦腿）。已把 `ORDER` 改成
   `['D', 'C', 'A', 'B']`。
3. **接近距离过远**。`APPROACH_RANGE` 原来四架都 0.40（= 离牌 0.594 m）。0.30 让每次接近少走
   0.10 m×2（去、回），并顺手解掉两个紧约束：C 的接近位姿原来离 B 的架子只有 11 mm
   （`footprint_clearance` 报 −0.024），A 离 D 只有 18 mm，所以旧顺序被迫"B 必须先于 C、D 必须先于 A"。
   缩到 0.494 m 后四架全为正：D 0.264 / C 0.076 / A 0.161 / B 0.230。

顺带补了两个鲁棒性回退（都是这次调顺序时暴露的）：

- **Nav2 连拒**：`_on_arrival_failed` 在重试用尽后再试一次 **0.30 m 外**的位姿
  （`x - 0.30*cos(yaw)`，**注意接近朝向指向货架，所以"更远"是减号**），因为连续失败通常是
  目标点落进了被挪动的货架里。三连拒现在也能 4/4。
- **到不了正面**：还不行就调 `_go_round_back()` 从背面起（`_rear_tried` 去重），比直接丢架好。
  摆位 σ=100 mm 的用例就是靠这一步从 2/3 变 3/3。

另外补了一个状态 **`SPIN_BACK`**：从背面举完架，车头是 +x，接下来所有正面牌（和终点牌）都在背后；
抬完先横移回背面旋转位，原地转 180° 回 `_front_yaw + π`，再去投放。`spin_states` 现在三项
（`SPIN_REAR` / `SPIN_BACK` / `SPIN_END`），扫掠检查同样覆盖。

**结果**

- `tests/test_game_manager_sim.py` **8/8**：nominal **109.5 s**（原 128.8）、8 cm 114.9、
  docking 117.1、oversized 111.1、nav-fail 113.4、original config 0 送达、swapped 180.1、
  rear dock 141.9（`turns 0`、`spin sweeps` 空）。
- `tests/test_mission_mc.py` **26/26**：8 seed 全 4/4，mean **109.0 s**（原 127.0）、
  0.7 倍速 **127.1 s**（原 148.0）；三连拒也 4/4；σ=100 mm 3/3。
- 送达时刻（seed 1）：**26.2 / 52.3 / 77.9 / 107.3 s**，全程 109.5 s，离 180 s 余 **70 s**。

**限制**：可见性图只是仿真里的假 Nav2，真车仍由 Nav2 的全局/局部规划器决定路线；但它证明了
"外扩矩形之间连线"这种朴素做法已经能把路线压到 1.05 倍直线距离，可以作为真车调参的对照。

## 14. 2026-11-17 实测：背面读码会不会更快？

货架两面各有一块二维码（§12），于是自然会问：**能不能挑近的一面读、少走路？**
做法：`C:\Users\anchmy\AppData\Local\Temp\front_vs_back.py` 抓下每一次 `DRIVE_TO_RACK` 的起点、
当时的货架快照和目标，再用仿真同一套可见性图分别算"到正面接近位姿"与"到背面旋转位"的路线长度，
按 `0.22 m/s` 巡航、`v_line 0.10 m/s` 钻架、背面额外付 `0.474 m` 倒车 + `π / spin_w` 旋转折成秒。

| 次序 | 货架 | 起点 | 正面 m | 正面 s | 背面 m | 背面 s | 结论 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 1 | D | (2.72, 1.00) | 0.54 | 6.2 | 1.44 | 11.3 | 正面 |
| 2 | C | (0.54, 0.52) | 1.46 | 10.4 | 0.95 | 16.0 | 正面 |
| 3 | A | (0.54, 1.48) | 1.75 | 11.7 | 1.20 | 17.2 | 正面 |
| 4 | B | (0.89, 0.52) | 1.91 | 12.4 | 1.23 | 13.8 | 正面（只差 1.4 s） |

**米数上背面确实更近**（C/A/B 的旋转位都靠目的地一侧），但固定开销把它吃掉：倒车 0.474 m
（4.7 s）+ 每次 180° 旋转（0.9 rad/s 时 3.5 s，来回两次 7.0 s），合 8~12 s ≈ 1.8~2.6 m 巡航距离。

改成"整架从背面起"再跑一遍（新开关 `rack_{k}_prefer_back`，默认 false）：

| 配置 | 总时长 | 结果 |
| --- | --- | --- |
| 全正面（现状） | **109.5 s** | 4/4 |
| 只有 A 从背面 | 134.1 s | 4/4 |
| 只有 B 从背面 | 132.9 s | 4/4 |
| 只有 C 从背面 | 131.0 s | 4/4 |
| 只有 D 从背面 | 131.9 s | 4/4 |
| B 从背面 + `spin_w 1.5` | 130.2 s | 4/4 |
| 全正面 + `spin_w 1.5` | 109.5 s | 4/4 |

每一架改走背面都**慢 21~25 s**，比"折成秒"的表更贵——因为背面托举后车头朝 +x，抬着 0.35 m 的
货架倒出来，路线还要绕开剩下的架子。所以结论是：**这块场地上正面永远更快，背面只当兜底**
（正面读不到 / 到不了时才用），这也正是 `rear_dock_enabled` 现在的行为。

开关留着（`rack_{k}_prefer_back`），因为换成"更长的场地、正面被挡"的情形时它会用得上；
真要用，得先把 `spin_w` 调到 1.5、把倒车速度提上去再实测。

### 追加（§14）：你们提的"只转一次 + C、A、B 都从背面"实测

D 走正面，抬完 D 之后转 180° 一次，然后 C、A、B 全部从背面读码托举（中途不再回转，
投放槽的对接本来就是 `strafe_cmd` 体坐标、和朝向无关）。为这条路补了两处代码：

- `_next_rack()` 里如果该架 `prefer_back`，**直接发背面旋转位**（不再先跑正面接近位姿再绕过去，
  原来那版多跑一个来回）。
- `_begin_spin_back()` 里若队首那架也是 `prefer_back`，**跳过回转**（车头已经是 +x，转了是白转）。

| 配置 | 总时长 | 总里程 | 旋转 |
| --- | --- | --- | --- |
| 全正面（现状） | **109.5 s** | 14.71 m | 0 |
| D 正面 + C/A/B 背面（只转一次） | 124.2 s | **13.09 m** | 1 次 |
| 同上 + `spin_w 1.5` | 122.5 s | 13.11 m | 1 次 |

里程确实少 1.6 m，但**时间反而多 14.7 s**。按状态拆开看：

- 去旋转位/去接近位的时间几乎一样（19.0 s vs 19.0 s）——因为投放槽出来以后，
  "绕到架子后面 0.47 m"和"绕到架子前面 0.49 m"走的是同样长的路，目的地一侧并没有更近。
- 多出来的是纯旋转开销 14.0 s：`SPIN_REAR` 3.9 s + 末架 `SPIN_BACK` 10.1 s
  （先以 `v_servo 0.08` 退回旋转位 0.474 m，再转 3.5 s）。

结论：这条路在仿真里是**成立的**（4/4 送达、`turns 0`、旋转扫掠为空），但在这块场地上仍然慢
14.7 s。开关保留、默认关闭；如果以后场地更长、或者正面接近位姿被挡住，这套链式背面流程可以直接打开。

## 15. 2026-11-17 投放槽位改成按距离挑（不是按送达次序）

原来的槽位分配是 `_destination_pose()` 里一句 `index = len(self._delivered) % 4`：
第 1 架进最深的 (0.20, 0.52)、第 2 架进 (0.20, 1.48)、第 3 架进 (0.55, 0.52)、第 4 架进 (0.55, 1.48)。
默认顺序 D→C→A→B 恰好"南边的架走南排、北边的架走北排"，所以看不出问题；
但换成**字母序 A→B→C→D** 就露馅了：A、B 占掉两排的深位之后，C（北侧 1.14, 1.46）
被指派到**南排**浅位 (0.55, 0.52)、D（南侧 1.84, 0.62）被指派到**北排**浅位 (0.55, 1.48)——
两个货架在 0.8×1.4 m 的目的区里各走一条对角线，路径还互相交叉。

改法（`game_manager_node.py` 的 `_choose_slot()`）：

1. 同一 y 的槽位算一排；一排的入口只有 +x 方向，所以**一排里 x 最小的必须先填**，
   否则后面的槽位会被自己挡住（浅位占了，深位就开不进去）。这一步是硬约束。
2. 在还进得去的槽位里，挑"站位 `(x + stage_distance, y)` 离当前位姿最近"的那个。
3. 选中的槽位记进 `_slots_used`，即使这一架最后没送成也不再复用——它物理上已经占住了。

结果（seed 1 / 2，其余配置不变）：

| 顺序 | 旧分配 | 新分配 | 差额 |
| --- | --- | --- | --- |
| D→C→A→B（默认） | 109.5 / 108.5 s | 109.5 / 108.5 s | 0（本来就南架南放、北架北放） |
| A→B→C→D（字母序） | 124.3 / 125.4 s | **115.8 / 117.7 s** | −8.5 s |

24 种顺序重扫（`tools/order_study.py --seeds 1`）之后仍然是 `D→C→A→B` 最快（109.5 s），
`D→C→B→A` 并列，`D→A→C→B` 109.0 s（0.5 s 属噪声），所以顺序不动，只换分配逻辑。

回归：`test_game_manager_sim.py` 8/8、`test_mission_mc.py` 26/26、`test_config_contract.py` ok、
`test_field_layout.py` ok。

## §16 2026-11-17 装机与交件修补（全仓审计后的一批小改）

上一节都是"算法/几何"的事，这一节是把仓库从"能跑仿真"推到"能装到车上、能交件"的修补。
每条都对应审计里发现的具体证据，没有一条改到状态机逻辑。

### 16.1 家目录硬编码（会静默失败的那种）

`start_robot.sh:12-13`、`start_match.sh:97-98` 原来写死 `source /home/rsi-bd-11/…`。换了用户名、
或者别人 clone 到自己机器上，`source` 只是往 stderr 打一行然后继续，于是**没有雷达、没有相机，
但脚本看起来一切正常**。改成循环 `$HOME/...` 并显式 warn：

```bash
for ws in "$HOME/lidar_ros_ws/install/setup.bash" "$HOME/camera_ws/install3/setup.bash"; do
    if [ -f "$ws" ]; then source "$ws"; else echo "warning: $ws not found ..." >&2; fi
done
```

`cartographer_mapping.launch.py:7` 与 `docs/field_day_checklist.md:53` 的 `pbstream` 路径同样改成 `$HOME`。
唯一还留着的 `/home/rsi-bd-11` 在 `docs/rehearsal_logs/*.log` 里——那是当时的原始日志，不该改。

### 16.2 发行版统一到 Jazzy

`docs/setup/rsi-bd-11_ros2_setup.txt` 一直是 Jazzy（Ubuntu 24.04），但 `RUN_GUIDE.md` §7.5、
`docs/ros_graph_check.md`、`docs/hardware.md`、`docs/bringup_checklist.md`、`tools/publish_fake_qr.py`
里散着 Humble。现在统一 `jazzy`；`ros_graph_check.md` 顶部注明"这些命令在 WSL 的 Humble 里验证过，
Pi 上换 jazzy 即可"，micro-ROS agent 镜像改成 `microros/micro-ros-agent:jazzy`。

### 16.3 `oradar_lidar` 必须一起装进工作区

`robot_bringup.launch.py:26-28,110` 会 `IncludeLaunchDescription` 厂商的 `ms200_scan.launch.py`，
而 `RUN_GUIDE.md` 的 `rsync -a pi_stack/src/` 只搬四个包 → 新机器上 `ros2 launch robot_bringup` 直接
`package 'oradar_lidar' not found`。补了一行：

```bash
rsync -a ros2_ws/src/oradar_ros/ ~/lidar_ros_ws/src/   # 包名 oradar_lidar
```

### 16.4 雷达 TF：0.18 → 0.093 m

`base_link → lidar` 这个静态变换由厂商 launch 发（`ros2_ws/src/oradar_ros/launch/ms200_scan.launch.py`），
原来是 `z = 0.18`（TurtleBot 那种高塔的默认值）。我们的 MS200 坐在随机附带的支架上，
按 `MS200_X1_20221110.stp` 量是 **93 mm**，改成 0.093。`bringup_checklist.md` §4 加了
`ros2 run tf2_ros tf2_echo base_link lidar` 这一条——没有这个变换，`/scan` 进不了代价地图，
表现是"雷达有数据但车不动"。

仍未解决（需要决策）：`models/7503car/urdf/7503car.urdf` 只有 `base_link` + 四个轮子共 5 个 link，
没有 `laser` / `camera` / 升降面。要么补 URDF，要么继续只靠 static TF 并在文档里写死。

### 16.5 交件前的数字与文件

- `pi_stack/README.md:199`、`docs/field_day_checklist.md:156` 的"97 秒"改成 **109.5 秒**
  （26 / 52 / 78 / 107 s 送达）。
- `game_params.yaml` 补 `end_scan_standoff: 0.50`、`end_scan_use_pose: true`、`rack_scan_strafe: 0.16`
  （节点里本来有默认值，写出来是为了现场能调）。
- `robot_bringup/package.xml` 补 `ament_index_python`、`std_msgs`；`robot_navigation/package.xml` 补
  `ament_index_python`（`colcon build` 之前是靠环境侥幸过的）。
- `assets/qr_samples/` → **`assets/qr_decode_logs/`**：里面 11 张全是终端截图，不是码牌图案；
  加了 `README.md` 说明两轮编号格式不同（`RACKA_BG82` vs `RACKA_4X6M`），并指出要真码牌图就用
  `tools/publish_fake_qr.py` 生成。
- `docs/setup/rsi-bd-11_ros2_setup.txt` 的 udev 规则改成
  `sudo cp "$(ros2 pkg prefix oradar_lidar)/share/oradar_lidar/oradar.rules" …`，
  不再假定仓库放在 `~/lidar_ros_ws/src/oradar_ros`。

### 16.6 回归

`test_config_contract.py` ok、`test_field_layout.py` ok、`test_game_manager_sim.py` **8/8**
（nominal 109.5 s）、`test_mission_mc.py` **26/26**（8 seed mean 108.6 s）、`tools/preflight.py`
离线 **9 checks 0 failed**。纯文档/脚本改动，仿真时长与顺序都没变。

### 16.7 现场照片核对：码牌不在正中（另有一处误判已更正）

11-17 的现场照片（`RACK B` / `RACK C` 特写）暴露了两处与仿真假设的差别：

1. **码牌挂在顶板上的蓝色支架里，偏在一端，还向后倾 ~20–30°**，不是贴在正面中线。
   倾斜本身不致命——`geometry.py` 用 `SOLVEPNP_IPPE_SQUARE`，倾斜会被解出来（这也是当初
   不用"像素大小测距"的原因）；但**横向偏移**会让节点算出的架中心整体错位，所以新增参数
   `qr_offset_y`（`motion.rack_centre_from_plate()` 多了 `offset_y` 项，沿牌面切向平移）。
   默认 0，现场量完填进 `make_game_params.py` 的 `QR_OFFSET_Y`。
2. ~~每个架子下面垫一块薄板（照片看 ~6 mm），机器人要跨过这个台阶才能进架。~~
   **这条是误判，已由现场确认推翻**：架子底下那块黄色是**地面上的贴纸**（货架定位标记），
   不是板。四条腿直接落在场地胶皮上，所以**没有台阶**，仿真按平地计算是对的，这一项不用量。
   顺带的好处：那块贴纸就是货架的标称位置，量它的中心比量顶板中心更准（见
   `field_measurement_sheet.md` 第 1 行）。

### 16.8 每架一个码牌位置：`rack_<k>_qr_offset_y`

第二张俯视照片里把四个架都拍全了，码牌支架**不是同一位置**：RACK D 差不多在长边正中
（约 47 %），RACK C 明显偏到一端（约 37 %，相当于 −35 mm）。一个全局 `qr_offset_y` 只能
对准其中一个，另外三架的中心就会偏 30–40 mm——而货架两侧的净空本来只有 58 mm。

所以偏移改成两层：

- `qr_offset_y`：全局兜底值（`make_game_params.py` 里的 `QR_OFFSET_Y`）；
- `rack_<k>_qr_offset_y`：逐架覆盖，**非 0 就用它**（节点里 `_qr_offset()` 判断），由
  `QR_OFFSET_PER_RACK` 写出。

四个都是 0 时行为与上一版完全一致（8/8、26/26 复跑通过），量完哪一架就把那一架填上。
`bringup_checklist.md` 第 6 步的"码牌横向偏移"也拆成逐架一行 + 全局一行。

### 16.9 垫板那条结论撤回（11-17 现场口头确认）

`16.7` 第 2 条把架子底下那块黄色当成"~6 mm 垫板、车要跨台阶"，**这条作废**：那是画在
场地胶皮上的**贴纸**，货架四条腿直接落地，进架没有台阶，仿真按平地处理即正确。

- 影响：`v_line` 不用降，剪叉最低位不会刮住，`bringup_checklist.md` 与
  `field_measurement_sheet.md` 里那一项已删，量测表从 11 项回到 10 项。
- 副产品：贴纸本身就是货架的**定位标记**，量它的中心比量顶板中心准（顶板有悬挑、
  还有码牌支架挡视线）。量测表第 1 行改成量贴纸中心。
- 记这一条的用处：**照片能证明"有什么"，不能证明"是什么材料/多厚"**。以后凡是从照片
  估出的尺寸/材质，一律写"待现场确认"，不要直接进量测表当已知项。

## 17. 2026-11-18 用整车 CAD 重算相机与雷达几何

### 17.1 量到了什么

组里把整车 SolidWorks 上传到组仓库（`model-URDF/`，含 URDF + STL/DAE 网格）。把 11 个
link 的网格包围盒搬到 `base_link` 坐标系，得到六个量（完整表见 `docs/hardware.md`
"整车实测"）：

| 量 | 旧假设 | CAD 实测 |
| --- | --- | --- |
| 相机光心 | 0.12, 0, 0.17（离地） | **0.1086, 0, 0.0795（离地 0.132）** |
| 相机俯仰 | +0.10 rad（上仰 5.7°） | **0**（光轴 = `base_link +x`） |
| 雷达扫描面 | 离地 0.093 → TF 也写 0.093 | 相对 base_link **0.0648**（离地 0.117） |
| 外廓 | 229 × 194 | **229 × 189** |
| 最高点 | 未知，"可能超 180" | **175 mm**（只剩 5 mm） |
| 升降托板 | 未知 | **117.5 × 104 mm**，中心 (−0.005, 0) |

### 17.2 为什么这一改就把 8/8 打成了 1/8

`tests/sim_harness.py` 里 `CAM_Z` 从 0.17 改成 0.1317、`PITCH` 从 0.10 改成 0，
货架二维码牌仍按 0.2325 m。牌相对光轴高出 0.10 m，于是：

| 相机到牌的距离 | 牌在画面里的仰角 | 旧模型（170 mm + 上仰 0.10） | 新模型（132 mm 水平） |
| --- | --- | --- | --- |
| 0.30 m | 0.324 rad | 0.105 rad ✓ | **0.324 rad**，贴着闸门 |
| 0.25 m | 0.383 rad | 0.147 rad ✓ | **出画**（闸门 0.35） |

旧模型竖直余量是真实情况的 3 倍，所以 0.30 m 站位从来没被质疑过。换真几何后
7 个场景的"到架就看不见牌"全部爆出来。

### 17.3 改了什么

- `sim_harness.py`：`PLATE_Z, CAM_Z, CAM_FWD, PITCH = 0.2325, 0.1317, 0.1086, 0.0`；
  `CHASSIS_HX/HY` 0.1145/0.097 → **0.1144/0.0945**；`FOOT_*`/`PATH_*` 同步到 0.1244/0.1045；
  竖直视场闸门 0.30 → **0.40 rad**（真实 CM3 竖直半视场 `atan(tan(0.576)·0.75)=0.454`，
  留 12% 余量，并在注释里写明推导）。
- `make_game_params.py`：`CAMERA_FORWARD` 0.12 → **0.1086**；`APPROACH_RANGE` 0.30 →
  **0.35**（四个架一致；C 的站位间隙仍有 0.073 m）；`STOP_RANGE` 保持 0.30。
- `game_manager_node.py`：新增三个参数与"盲区退让"——伺服阶段若 0.8 s 内一块牌几何
  都没收到、且扫码器本身是好的（`_geometry_seen`），就**倒车 0.11 m 再看一次**
  （`dock_backoff_speed` 0.08 m/s × `dock_backoff_time` 1.4 s），仍看不见才放弃这一架。
  扫码器完全没工作时走原来的"按标称中心硬进"，不退让（否则会在原地蹭到别的架子）。
- `oradar_ros/launch/ms200_scan.launch.py`：静态 TF `z` 0.093 → **0.0648**，并写明
  "0.093 是离地高度，TF 是相对 base_link"。

### 17.4 结果

- `test_game_manager_sim.py` **8/8**：nominal **112.2 s**（原 109.5），送达
  **27.0 / 53.3 / 79.8 / 110.0 s**，4/4、得分 20、`turns 0`。
- `test_mission_mc.py` **26/26**（mean 111.7 s）。**注意**：不加退让逻辑时 σ=100 mm 那组
  只有 1/3 全送达 —— 真实相机把"定位误差容忍度"从 ~150 mm 压到了 ~80 mm，这一条值得
  在报告里写清楚。
- `test_config_contract.py`、`test_field_layout.py`、`tools/preflight.py` 全过。

### 17.5 还欠的一步

`174.8 mm` 的最高点只比规则线低 5 mm。模具公差、胶垫、扎带任何一样加 5 mm 就超，
所以 `bringup_checklist.md` 第 6 步量测表里"整车最高点"必须用卷尺复核一次，
超了就把 `lift_reference_link` 对应那层（剪叉顶板下的垫块）降 5 mm。

---

## 18. 2026-11-18 策略穷举：哪种取货顺序/正背面组合最快

问题：把所有试过的策略摆在一起，哪个最快？做法是把 **24 种取货顺序 × 16 种"哪几架从背面取"
（A/B/C/D 四个开关）= 384 组**全跑一遍（`seed 1`，真 `game_manager_node.py` + 假 Nav2/相机/升降），
记录送达数、撞墙、撞架与用时。

### 18.1 结果

- 384 组里 **284 组** 能 4/4 送达且零碰撞。
- **最快的 12 组全部是 `backmask=0000`，也就是"四架都走正面"**。这不是巧合：背面取货每架要
  多一次 180° 转身（`SPIN_R 0.19 m` 扫掠位）或一次倒车入槽，最便宜也要 5 s 量级。
- 全正面里排前几（`seed 1`，s）：

  | 顺序 | 用时 | 8 seed 均值 |
  |---|---|---|
  | D→A→C→B | **111.5** | **110.7**（108.9–112.4） |
  | D→C→B→A | 111.5 | 111.8 |
  | D→C→A→B（当前默认） | 112.2 | 111.8 |
  | A→C→D→B | 112.8 | 114.2 |

- 只要允许背面，最好的一组是 `D→A→C→B` + A/C/B 全背面 = **117.7 s**；最差的是
  `C→D→A→B` + `backmask=0101` = **155.6 s**。也就是说"背面"这条路上的代价区间是
  **+5.5 s 到 +44 s**。

### 18.2 为什么没有把默认改成 D→A→C→B

省 0.7–1.1 s（0.6%），但**配置误差下不稳**：把四个货架中心整体平移 ±8 cm（模拟现场卷尺量偏），

| 顺序 | +8 cm | −8 cm |
|---|---|---|
| D→A→C→B | 4/4，但**撞墙 1 次** | **只送达 2 架**（C 到达不了、B 读不到牌） |
| D→C→A→B（默认） | 4/4，0 碰撞，114.6 s | 4/4，0 碰撞，146.5 s |

原因：D→A→C→B 会把前两架都投进**同一排**（y=0.52 的 0.20 与 0.55），出槽后去北侧取 C 的
走廊被刚放下的两个架子 + `inflation_radius` 夹住，规划器直接 ABORTED（status=6）。
`D→C→A→B` 是"南—北—南—北"交替放，任何时候场地里都有条通路。

### 18.3 结论（写进报告的说法）

1. 取货顺序只在**全正面**这个前提下有意义；顺序之间的差是 0.7–3.5 s。
2. 背面策略的价值不是提速，而是**容错**（正面码被挡/反光时还能拿到那一架），代价至少 5.5 s。
3. ~~默认保留 `D→C→A→B`~~ —— 已作废。

> **作废原因**：字母序是**课程强制**的，不是"我们挑的快慢"。2026-11-20 起默认
> `A→B→C→D`，`make_game_params.py` 与 `test_config_contract.py` 都会拒绝非字母序，见 §19。
> 本节这一段是当时的试探结论，留在这里只说明"顺序对时间有影响、影响有多大"。

## 19. 2026-11-20 取货顺序改成字母序 A→B→C→D

### 19.1 为什么改

规则里没有顺序要求（§18 已经引过原文），但队里确定按字母序跑，所以 `ORDER` 从
`['D','C','A','B']` 改成 `['A','B','C','D']`。代价是 **+8.6 s**（109.5 → 120.8 s 量级），
换来的是"不用解释为什么不是字母序"。

### 19.2 改顺序立刻炸出的两个问题

1. **A 的接近站位贴着 D 的腿**。A(1.334, 0.321) 与 D(1.835, 0.621) 在 x 上错开 0.50 m、
   在 y 上只差 0.30 m；车宽 0.209 m，站位放在 A 轴线上时车北边缘到 D 南腿只有 **20 mm**。
   `D→C→A→B` 时 D 早就被搬走了，所以从没暴露；字母序里 A 是第一架，D 还站着，Nav2 到达误差
   约 50 mm → 台架第一次跑就 `collisions {'wall': 0, 'rack': 1}`（t=7.6 s，车在 (1.87, 0.35)，
   擦 D 的西南角 8 mm）。
   修法：`APPROACH_DY = {'A': -0.10, ...}`，站位从 y 0.321 挪到 **0.221**。
   - 到墙：0.221 − 0.1045 = **0.117 m**，够；
   - 到 D：0.446 − (0.221 + 0.1045) = **0.12 m**，能吃掉 50 mm 到达误差；
   - 代价：入站多走 0.10 m 侧移，三个 seed 实测 117.4–120.8 s，与 0 偏移的 116.6–119.6 s
     在噪声内，**不影响结论**；-0.12 反而会触发"牌不在画面里"的退让，所以停在 −0.10。
2. **`test_mission_mc.py` 第 5 组断言写死了 `robot.x > 1.5`**（当年第一架是 D，x=1.835）。
   字母序第一架是 A（x=1.334），升降失败后背出去也只能到 x≈1.49 → 断言误报。
   改成按 `rack_order` 的第一架算：`w.robot.x > TRUE[first][0] + 0.10`。

### 19.3 新基线（真代码 + 假 ROS/Nav2/相机）

| 指标 | 数值 |
|---|---|
| `test_game_manager_sim.py` | **8/8**（含"配置整体偏 8 cm"场景 123.8 s、4/4、0 碰撞） |
| `test_mission_mc.py` | **26/26**，8 seed 平均 **119.3 s** |
| nominal | **120.8 s**，送达 **27.1 / 64.7 / 89.5 / 118.7 s**，4/4，score 20，0 碰撞 |
| 投放槽位 | A→(0.20,0.52) B→(0.20,1.48) C→(0.55,1.48) D→(0.55,0.52)（同排深位优先，无对角线） |
| `test_config_contract.py` / `test_field_layout.py` / `preflight.py` | 全过（preflight 期望的 `rack_order` 改成 A,B,C,D） |

### 19.4 顺序扫描（今天用同一套相机几何重测，seed 1）

| 顺序 | A 站位在轴线上（y 0.321） | A 站位南移 0.10 m（y 0.221，**现在用的**） |
|---|---|---|
| D→C→A→B | 112.2 s | 115.6 s |
| **A→B→C→D（字母序）** | 119.6 s | **120.8 s** |

这张表**只是参考数字**，`D→C→A→B` 那一行**不能采用**：字母序是课程强制。

1. 字母序比 D→C→A→B 慢 **5.2 s**（120.8 vs 115.6），不是 §18 里的 ~6–9 s——那批数字是
   换相机几何之前的。
2. A 站位南移在字母序上只贵 **1.2 s**（119.6 → 120.8），在 D→C→A→B 上贵 3.4 s（那儿 A 是
   第三架，D 早就搬走了，侧移是纯开销）。为了"字母序不撞 D"，这 1.2 s 必须付。

字母序慢在两头：A、B 先送进两排的**深位**（0.20），之后每一趟都要绕过放在前头的架子。

### 19.5 字母序现在是硬约束

课程要求按字母序取货（队内确认；书面 brief 里没写这句，正因为如此才要写死在代码里）：

- `pi_stack/tools/make_game_params.py` 在 `ORDER` 定义后立刻校验，改成别的顺序会
  `SystemExit: rack_order must be alphabetical A,B,C,D`；
- `pi_stack/tests/test_config_contract.py` 两条断言：`game_params.yaml` 里的 `rack_order`
  必须是 `A,B,C,D`（防手改/防旧 yaml 残留），生成器的 `ORDER` 也必须是 `A,B,C,D`；
- `pi_stack/tools/preflight.py` 上机前再查一次，不符合直接 FAIL。

所以现场**不要**为了省时间改 `rack_order`。真嫌慢就调 `v_line` / `stage_distance`，
那两个不影响合规。

### 19.6 历史

§18 的表（109.5 / 112.2 / 114.6 / 146.5 s）是 2026-11-18 换相机几何**之前**测的，只能看
相对关系，绝对值以本节为准。

## 20. 2026-11-20 第三次全仓审计：URDF 包在 ROS 2 里根本加载不了

### 20.1 事实

团队后来上传了 `model-URDF/`（`CAR_Assembly.SLDASM` + 导出的 URDF 包）。导出质量很好：
11 个 link、10 个 joint、每个 link 带质量与惯量、`camera_link` / `camera_optical` /
`lidar_link` / `laser_frame` / `lift_reference_link` 全都有，数值与我量的一致
（相机光心 (0.10855, 0, 0.0795)、雷达 0.038+0.0268、升降面 z 0.077 + 网格顶 0.04575）。

**但它是 ROS 1 包，而且和旧包重名：**

| 项 | `model-URDF/URDF/7503car` | `models/7503car` |
|---|---|---|
| 格式 | catkin（`buildtool_depend catkin`、`CATKIN_PACKAGE_SHARE_DESTINATION`） | catkin |
| 包名 | `7503car` | `7503car` |
| link 数 | 11（含相机/雷达/升降/树莓派） | 5（车体 + 四轮） |
| launch | `display.launch`、`gazebo.launch` 是 **ROS 1 XML**（`$(find …)`） | 同上 |
| ROS 2 可用性 | **不能**：catkin 包 colcon 不构建；且 ROS 2 包名不允许数字开头 | **不能** |

后果：

1. `pi_stack` 里**没有任何地方发 `robot_description`**，RViz 看不到车；相机/雷达/升降的坐标全靠
   `robot_bringup.launch.py` 与 `ms200_scan.launch.py` 里手写的 static TF。
2. 两个包同名 `7503car`，`package://7503car/meshes/...` 解析到哪个取决于 ament 索引顺序；新包用
   `.dae`、旧包只有 `.stl`，解析到旧包时 RViz 直接报找不到网格。
3. 根 README 原来写"`display.launch` / `gazebo.launch` 可直接看车"——是错的，已改。

### 20.2 修法（按代价从小到大）

1. **最小**：保持现状，文档写清"URDF 只作为设计资料提交，不参与运行"（现在 README 与本节就是这么写的）。
2. **推荐**：把新包转成 ROS 2 ament 包并改名 `car_description`（ROS 2 包名不能数字开头，也不该和
   旧包重名）——`package.xml` 换 format 3、`CMakeLists.txt` 用 `ament_cmake` + `install(DIRECTORY …)`、
   新增 `launch/display.launch.py`（`robot_state_publisher` + `rviz2`），删除两个 ROS 1 launch，
   旧包 `models/7503car` 归档或删除。然后在 `robot_bringup.launch.py` 里用它发 `robot_description`
   并**删掉手写的那两条 static TF**（否则同一变换被广播两次，TF 会抖）。
3. 顺手可做：`measure_cad.py` 的 DAE 解析 bug（把所有 `float_array` 当顶点，得出 2 m 立方体）。

### 20.3 常见误解

- "URDF 里有相机 link，所以 RViz 里应该能看见相机坐标"——只有在 `robot_description` 被
  `robot_state_publisher` 读进去时成立，与文件在不在仓库无关。
- "catkin 包在 ROS 2 里 colcon 也能建，因为都叫 CMake"——不能，`find_package(catkin)` 直接失败。

## 21. 2026-11-20 第一次上真机（Raspberry Pi 5 / ROS 2 Jazzy）暴露的三个问题

环境：`rsi-bd-11`、Ubuntu 24.04 + **Jazzy**、aarch64 4 核、`sudo` 要密码；
`~/camera_ws/install3`（打过补丁的 camera_ros）在、`~/lidar_ros_ws` 是 10-18 复制的旧包。
仓库用 tar 传过去（排除 `.git` 与 `model-URDF/`，6.5 MB），5 个包软链进 `~/lidar_ros_ws/src`，
`colcon build --symlink-install` **20.5 s 全过**；`tools/preflight.py` 离线 9 项全过
（83 参数、`rack_order A,B,C,D`、footprint 249×209、AMCL Omni）。

### 21.1 `ms200_scan.launch.py` 用了 ROS 2 的旧关键字（整个 bringup 起不来）
Foxy 时代的 `node_executable='oradar_scan'` / `node_name='MS200'` 在 Jazzy 直接抛

```
[ERROR] [launch]: Caught exception in launch (see debug for traceback):
Node.__init__() missing 1 required keyword-only argument: 'executable'
```

后果不是"雷达不转"，而是**整个 launch 解析失败**：雷达、相机、QR、`lift_bridge` 一个都没起，
`game_manager` 永远等 Nav2。已改成 `executable=` / `name=`（Galactic 起改名）。

### 21.2 desk 模式没有雷达就永远等 Nav2（`map -> odom` 不存在）
`--desk` 只是 `fake_base` + 关掉 costmap 更新；AMCL 仍然要 `/scan` 才会发 `map -> odom`。
裸 Pi 上没有雷达 → `nav2` 刷 `Timed out waiting for transform from base_link to map`，
主日志停在 `waiting for Nav2 to become active...`。
`navigation.launch.py` 的 desk 分支现在：`amcl.tf_broadcast=False` +
一个 `static_transform_publisher 0 0 0 0 0 0 map odom`。
实测 Nav2 随即 active，`Timed out waiting for transform` 计数从成百上千降到 **0**。

### 21.3 `lift_bridge` 被 `publish_odom_tf` 连坐（**上真车也会静默失效**）
`robot_bringup.launch.py` 里 `lift_bridge` 的加载条件是
`condition=IfCondition(publish_odom_tf)`——那是"要不要发 odom TF"的开关，和舵机毫无关系。
默认 `publish_odom_tf=false`，于是 **默认配置下升降桥根本不起**：

```
[ERROR] lift_bridge never acknowledged "up": the bridge is not running or the
        servo link is dead - backing out and aborting (rack A stays on the floor)
```

在桌面上表现为"每架对接成功后都 abort"，在比赛场上就是**一个货架都送不出去**。
已改为独立参数 `start_lift`（默认 `true`）。

### 21.4 还没解决的（桌面演练观察）
- 桌面**没有相机**时，`game_manager` 的对接分两条路：拿到过 `/qr_detection`
  就只认实时几何（看不到牌就放弃该架），从没拿到过才退回标称中心。
  于是"完全没相机"和"几何过期"两种状态给出的行为不一样，桌面上很容易停在
  `DOCK_RACK` 直到 25 s 超时。
- `tools/mission_supervisor.py` 新增 `--geometry`（或 `SUPERVISOR_GEOMETRY=1`）：
  用 `/odom`（没有 `/amcl_pose` 时）与已知货架中心**伪造** `/qr_detection`，
  让没有相机的桌面演练也能闭环。**默认关闭**：伺服还没有收敛，会一直转微调。
- 桌面演练里第一段 `DRIVE_TO_RACK` 花了 52–60 s（仿真同样距离约 9 s）。
  Nav2 全套（含 collision_monitor、docking_server）在 4 核 Pi 上跑，
  控制频率与 `fake_base` 的积分步长都要现场量，不能沿用仿真时间。

## 22. 2026-11-20 传输方式从 WiFi-UDP 改成串口

- `chassis_firmware/main/main.c`：传输初始化改成 `#if CONFIG_MICRO_ROS_ESP_UART_TRANSPORT`
  分支（`set_microros_serial_transports()`），UDP 分支保持原样，代码里不再有"只有 WiFi"的假设。
- `chassis_firmware/sdkconfig`：`CONFIG_MICRO_ROS_ESP_UART_TRANSPORT=y`、
  `CONFIG_MICRO_ROS_ESP_NETIF_WLAN` 关；**控制台从 UART0 挪到 USB Serial/JTAG**
  （`CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG=y`），否则 115200 的日志会灌进 921600 的 XRCE 流。
- 新增 `chassis_firmware/SERIAL.md`：先 `lsusb` 判断 USB‑C 是原生 USB（`303a:1001`）还是
  CH343/CP210x 桥，再按对应路径接；Pi 侧 agent、权限、验收、排障都在里面。
- 全仓 agent 命令从 `udp4 --port 8090` 改成 `serial --dev /dev/ttyUSB0 -b 921600`
  （`README.md`、`RUN_GUIDE.md`、`pi_stack/docs/{bringup_checklist,hardware,micro_ros_contract}.md`、
  `docs/build_and_run.md`），并说明 `ROS_DOMAIN_ID=20` 仍要一致。
- 未验证部分：本机没有 ESP‑IDF（Pi 上也没有），这次只改了源码与配置，**没有编译过**。
  编译需要 `micro_ros_espidf_component` 放在 `chassis_firmware/` 的上一级 `extra_components/`。

## 23. 2026-11-20 真机第一次跑起来：CRLF 吃掉 lift_bridge（exit 127）

真机第一次把雷达和相机接上后跑 `start_match.sh --desk`，`lift_bridge.py` 立刻死：

```
[ERROR] [lift_bridge.py-2]: process has died [pid 4382, exit code 127, cmd '.../lift_bridge.py']
[lift_bridge.py-2] /usr/bin/env: 'python3\r': No such file or directory
[lift_bridge.py-2] /usr/bin/env: use -[v]S to pass options in shebang lines
```

原因：这个脚本是在 Windows 上编辑、再从**工作副本**打 tar 传到 Pi 的，行尾是 CRLF，
内核把 shebang 读成 `#!/usr/bin/env python3\r`。Committing 进 git 是 LF（`.gitattributes`
里 `*.py text eol=lf` 会规范化），所以从 git 安装的人不会遇到——只有"拷文件夹"的人会。

后果比想象严重：`lift_bridge` 不在，`/lift_state` 永远没有 ack，`game_manager` 在每架对接
成功后报 `lift not acknowledged` 并 abort，场上一架都送不出去。

修法与防复发：

- 5 个带 CRLF 的工作副本文件（`game_manager_node.py`、`lift_bridge.py`、`nav2_params.yaml`、
  `sim_harness.py`、`test_nodes_smoke.py`）已统一成 LF。
- 新增 `pi_stack/tests/test_repo_hygiene.py`：断言所有被跟踪的 `.py/.sh/.yaml/.launch.py`
  没有 CRLF，且 shebang 干净。
- `install.sh` 在装依赖前先跑一遍 `find … | xargs sed -i 's/\r$//'`，
  拷 zip/tar 过来的人也不会踩。

## 23.1 同一次真机会话里确认的健康项

- 雷达：`/dev/oradar -> ttyACM0`（udev 规则 `ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="55d4"`
  命中，MS200 是 CDC-ACM 而不是 ttyUSB），`oradar_scan` 打印
  `lidar device connect succuss` / `get lidar scan data`，`/scan` **9.97 Hz**，
  TF `base_link -> lidar` z=**0.0648**。
- 相机：`imx708 11-001a: camera module ID 0x0301` + `rp1-cfe … Using sensor imx708`，
  `/camera/image_raw` 640×480 有帧；`camera_info` 的 `k[0]/k[4]` 是 0，`qr_node` 因此回退到
  `hfov=1.0 rad`（57°），比 CM3 真实约 66° 偏小——**接下来要标定**。
- `fake_base` 的 `/odom` 31.5 Hz；`START scanned; 4 racks queued: A, B, C, D`；
  第一段 `DRIVE_TO_RACK` 11.9 s（≈1.5 m，含加减速）。
- 桌面没有货架，`RACKA_4X6M` 是 supervisor 发的合成码；真实对接要等架子和码在相机前。
- 4 核 Pi 上跑全套 Nav2 + 相机，load average 到 11；`/camera/image_raw` 被挤到 3–9 Hz。
  真机需要裁剪可选的 Nav2 server，这条还没做。

## 24. 2026-11-20 键盘遥控（web teleop）＋ fake_base 其实是差速模型

用户要"用本电脑键盘控制小车"。笔记本没装 ROS，所以在 Pi 上起一个小网页：
新增 `pi_stack/tools/web_teleop.py`（`ThreadingHTTPServer` + rclpy），
浏览器按键 → `POST /keys` → 20 Hz 发 `/cmd_vel`。死手开关 0.5 s、`--vmax` 钳制、
`--dry-run` 不发布。文档见 `RUN_GUIDE.md` §6.5。

顺带发现 `pi_stack/src/robot_navigation/scripts/fake_base.py` 是**差速**积分：

```python
self._x += self._vx * math.cos(self._yaw) * dt
self._y += self._vx * math.sin(self._yaw) * dt     # linear.y 被整条丢掉
```

也就是说桌面排练里 `game_manager` 发的所有横向指令（终场横移到 END 牌、
`_scan_strafe` 找码横扫）在 `--desk` 下**一动都不动**，而 odom 看起来完全正常。
这是仿真看不出来、只有真机会暴露的一类偏差。已改成麦轮全向积分：

```python
c, s = math.cos(self._yaw), math.sin(self._yaw)
self._x += (self._vx * c - self._vy * s) * dt
self._y += (self._vx * s + self._vy * c) * dt
```

并把 `odom.twist.twist.linear.y` 填上。实测（Pi，`--desk`）：`vy=+0.14` 连续 2 s，
世界系 y 由 1.00 → 0.93（车头朝 −x，body +y 对应 world −y，符号正确）。

## 25. 2026-11-20 自建串口固件跑通：编码器缺上拉、Pi 侧 serial_base

### 25.1 编码器为什么一直是 0（根因不是接线）
`Encoder_Init()` 用 `pcnt_new_unit()` + 双 PCNT 通道做四倍频，写法没问题；
问题在**引脚没有内部上拉**：`pcnt_new_channel()` 只把 GPIO 配成输入，这块板的编码器
输出是弱驱动/开漏，PCNT 一个边沿都收不到。用 `C` 命令扫描 22 个候选脚（轮子 15% 占空比
慢转、每脚忙采样 30 ms 数跳变）证到跳变正好落在 `encoder.h` 那 8 个脚上（1/2、6/7、
11/12、47/48，600–1100 Hz），说明引脚与信号都是对的。

修法：`Motor_Init()` 之后对 8 个脚 `gpio_config(.pull_up_en = GPIO_PULLUP_ENABLE,
.intr_type = GPIO_INTR_ANYEDGE)`。补上拉后 PCNT 立即开始计数：

```
命令 V 0.05 0 0 两秒   E 412 403 462 451   O +0.0540 -0.0049 +0.0304
```

（`O` 的 vx 与命令一致 → 闭环符号正确、PID 不再饱和；vy/wz 的偏差来自四轮计数差
10–15%，是下一步要按轮标定的东西。）

### 25.2 调试工具自己把计数器弄死过一次
第一版 `scout_pins()` 对每个候选脚调 `gpio_reset_pin()`，其中包含 8 个编码器脚，
把 PCNT 与 GPIO 中断配置整个复位 —— 扫描一次之后 `E` 就永久冻结在那一刻的值。
现在扫描跳过这 8 个脚、也不再 `gpio_reset_pin`。

### 25.3 Pi 侧 `serial_base.py`（新的底盘驱动）
`pi_stack/src/robot_bringup/scripts/serial_base.py`，只依赖标准库（termios 开 tty）：

| 方向 | 话题 / 串口 | 说明 |
| --- | --- | --- |
| `/cmd_vel` → `V <vx> <vy> <wz>` | 20 Hz，`cmd_timeout 0.30` 后自动发全 0 | |
| `O <vx> <vy> <wz>` → `/odom_raw` | `nav_msgs/Odometry`，帧 `odom → base_footprint` | 位姿用机体系速度积分 |
| `/lift_cmd` → `S <angle>` + `/lift_state` | `up/down` 映射 `s1_up 90` / `s1_down 50` | 取代 `lift_bridge` |

仍然复用 `odom_to_tf.py`（`/odom_raw → /odom` + `odom → base_link` TF），所以 Nav2 看到的
话题与 micro-ROS 时代完全一致。启动方式：

```bash
ros2 launch robot_bringup robot_bringup.launch.py serial_port:=/dev/esp32
```

`serial_port` 为空时行为不变（micro-ROS 板）；非空时自动启动 `serial_base.py`
并让 `lift_bridge.py` 让位。

### 25.4 实测（Pi + 真板）
```
/odom_raw 24.8 Hz   /odom 25.7 Hz   TF odom->base_link 正常
命令 vx 0.05：/odom_raw twist.linear.x = 0.0589 / 0.0344 → 车真的在动
```

### 25.5 还没做的
- 四轮不平衡（412/403 vs 462/451）造成 `vy ≈ −0.02`、`wz ≈ +0.03` 的假速度，
  直行会缓慢跑偏；下一步按轮标定 `car_motion` 的速度目标（不是改 odom，odom 必须反映真实运动）。
- `tar` 从 Windows 打包会丢执行位：到 Pi 上要 `find . -name "*.py" -o -name "*.sh" | xargs chmod +x`，
  否则 `ros2 run` 报 `No executable found`。

## 26. 2026-11-20 四轮不一致的真相：不是机械，是测速量化

### 26.1 数据
同一总线速度下四轮计数（`V 0.05 0 0` 两秒）原来是 `412 / 403 / 462 / 451`，
折算成速度差 **10–15%**，于是直行时 `O` 报出 `vy −0.02 / wz +0.03` 的假运动。

根因在 `Motor_PID_Ctrl()` 的测速窗口：一个 10 ms 周期的编码器脉冲，折算速度是
`0.19635 m/计数 ÷ 0.010 s = 0.1963 m/s`；而我们比赛用的 0.05 m/s 只有 **2.5 个计数**，
轮子在 2 和 3 之间跳，误差信号一下就是 40%。PID 追的是这个抖动量。

### 26.2 试过但更糟的做法
把 PID 改成每 5 拍 / 每 10 拍才 `pid_compute` 一次（100 ms 窗口）：
计数器一致了，但增量式 PID 的 dt 假设被打乱，实际变成"5–10 倍慢的控制器"，
实测 0.05 m/s 时四轮 `3 / 3 / 1 / 191`（几乎不动），已回退。

### 26.3 采用的做法
保持 10 ms 的控制周期与原有 PID 增益不变，只把**误差信号**换成指数平滑值：
`real_pulse += 0.2 * (instant − real_pulse)`（时间常数 ~50 ms，`MOTOR_SPEED_ALPHA`）。
`read_speed[]` 也用平滑后的值，所以 `/odom` 跟着变干净。

### 26.4 结果（同一台车、同一地面）
| 命令 vx | 四轮计数比（相对均值） | 实测 `O` |
| --- | --- | --- |
| 0.05 | 0.914 / 1.004 / 1.038 / 1.044（±9%，量化极限） | 0.0603 |
| 0.08 | 1.010 / 1.009 / 0.987 / 0.994（**±1.2%**） | 0.0813 |
| 0.10 | 0.995 / 0.993 / 1.008 / 1.004（**±0.9%**） | 0.0976 |
| 0.12 | 0.993 / 0.993 / 1.010 / 1.004（**±0.9%**） | 0.1171 |

结论：**四轮机械/编码器没有系统偏差，不需要按轮 trim**；只要速度 ≥0.08 m/s，
轮速一致性就到 1%。0.05 m/s 以下是量化极限（±9%），那里直行会轻微摆，但对
Nav2 影响有限（`v_line 0.10`，只有入槽最后 0.3 m 用低速）。

### 26.5 顺带加的调试命令
`serial_firmware` 新增 `W <motor 1..4> <speed>`：单独驱动一个轮子（标定/Y 型台架用）。
注意**四轮落地时相互拖拽**（单独驱动 M2，M1 也会被带着转 375 计数），
所以按轮标定必须把车架空；架空前先用整机直行数据判断，本轮就是这么定案的。

## 27. 2026-11-20 相机标定工具（`camera_calibrate.py`）＋ 棋盘格图

### 27.1 为什么必须标
`camera_ros` 没有人给它 `camera_info` 时发全 0 的 K，`qr_scanner/qr_node.py`
的 `_on_info()` 于是走 `hfov` 回退（默认 1.0 rad ≈ 57°），真机 CM3 是 ~66°（1.15 rad）。
qrcode 的 `fwd` 是由"牌在画面里的像素宽 × 标称边长"这类几何反推的，
内参错 9–15 % 就是距离错 9–15 % —— 而对接控制器 servo 的正是 `fwd`。
面板上表现为"对接总是差 5–8 cm，怎么看都不准"。

### 27.2 交付了什么
- `assets/calibration/chessboard_9x6_25mm_A4.png`：9×6 内角、25.0 mm 方格、300 dpi、
  A4（3507×2480 px），图上有 `PRINT AT 100%` 与实测提示。
- `pi_stack/tools/camera_calibrate.py`：
  - `--capture N`：订阅 `/camera/image_raw`，`findChessboardCorners(9, 6)`
    + `cornerSubPix`，只存"棋盘占画面 > 2 %"的帧到 `~/dase7503/calib/frame_XXX.png`；
  - `--calibrate`：`cv2.calibrateCamera(..., flags=CALIB_FIX_K3)`，打印
    `fx, fy, cx, cy`、畸变、HFOV/VFOV、RMS，写 `~/.ros/camera_info/camera.yaml`
    （CameraInfoManager 格式，含 `projection_matrix`）。
  - 只用 OpenCV + numpy，不引入 scipy；`camera_info_url` 的默认值就是这个路径，
    所以**不需要改 launch**，重启 `camera_node` 即可生效。

### 27.3 工具本身怎么验的（没占用真机时间）
在 Pi 上做合成自检：从棋盘格 PNG 出发，用 `cv2.projectPoints` 造 12 个带真实透视的
视角（真值 `fx = 1500`、`cx, cy = 640, 360`、1280×720），写下 PNG，再用
`--calibrate` 反解：

```
views      : 5
fx, fy     : 1500.17, 1500.58
cx, cy     : 643.87, 361.25
RMS        : 0.201 px
```

误差 0.01 %，说明拟合、角点顺序、YAML 写盘这条链是对的。
自检期间踩的两个坑（都在临时脚本里，不在仓库里）：
① 只做缩放＋平面旋转时焦距**不可观**（反解出 fx = 49511 且 RMS 0.155，看着很好但毫无意义）——
必须有真实透视；
② 边界裁剪判断把 `max(w, h)` 同时用在 x、y 上，导致"棋盘出画"的帧被判为合格。

### 27.4 现场怎么用
```bash
python3 pi_stack/tools/camera_calibrate.py --capture 40     # 晃 30–60 秒
python3 pi_stack/tools/camera_calibrate.py --calibrate      # RMS < 0.6 px 才算过
```
判读：`fx, fy` 相差 < 1 %；`RMS > 0.6 px` 就重拍（多半是运动模糊或角度不够）；
方格打出来是 24 mm 就加 `--square-mm 24`。

## 28. 2026-11-20 Pi 5 在桌面标定时反复断电：是供电，不是"晃棋盘"

### 28.1 现场现象
用户举着棋盘格在相机前晃动时，Pi 整机掉线；两次都发生在我把
**相机节点 + 网页直播 + 标定采集**同时拉起来之后约 1–2 分钟。

### 28.2 抓到的证据（决定性）
```
$ journalctl -b -1 -n 6
Nov 20 18:12:50 rsi-bd-11 bluetoothd[998]: Endpoint unregistered: ...
Nov 20 18:14:24 rsi-bd-11 kernel: hwmon hwmon3: Undervoltage detected!   <- 日志到此为止

$ vcgencmd pmic_read_adc | grep EXT5V
     EXT5V_V volt(24)=4.90976000V      <- 空载就 4.91 V（正常应 5.05–5.15 V）
```
即：**上一次开机是被欠压终止的**，而不是 sd 卡、不是过热、也不是软件崩溃
（`get_throttled` 在重启后被 PMIC 清零，所以只能从上一轮 `journalctl` 里看）。

### 28.3 结论
- 抖棋盘**不是原因**。真正的时间相关量是"相机 + JPEG 编码 + 角点检测"这三件事把电流
  推过了阈值；18:07 那次也是同一批进程起来后掉电。
- 根因是**供电余量太小**：空载 4.91 V，Pi 5 的欠压阈值约 4.63 V，只剩 6 % 的余量。
  电池电量低、T 型插头接触电阻、细线、或 HAT 的 5.1 V/5 A 输出被舵机/电机共用，
  任何一项都会把这点余量吃掉。

### 28.4 处理
1. **桌面作业改官方 5.1 V/5 A USB-C 电源**（机器人总开关关掉，避免两路电源对打）。
   桌面标定、改代码、跑仿真都不需要电池。
2. 上电池时要查三件事：电池电压（7.4 V 组满电 8.4 V）、T 型插头插紧并用扎带固定、
   舵机与 Pi 不要共用同一条细线。
3. 同时把负载降下来（已改）：
   - `camera_calibrate.py --downscale N`：在 1/N 缩略图上找棋盘角点，再用全分辨率
     `cornerSubPix` 精修 —— 实测 `downscale 1/2/3` 反解结果完全一致
     （`fx 1501.82/1501.88`，RMS 0.112 px），但检测耗时从 3 ms 降到 1 ms；
   - `camera_webview.py --max-fps`（默认 5）：直播最多编 5 fps，不再跟着相机跑满 30 fps。

## 29. 2026-11-20 真机相机实测：视场只有 36°×27.5°，不是 66°

### 29.1 用屏幕棋盘格标出来的内参（640×480, 40 views, RMS 0.16 px）
```
fx, fy  : 990.29, 982.50
cx, cy  : 408.20, 199.72
dist    : [0.0208, 0.2284, -0.0056, -0.0058, 0]
HFOV    : 35.8 deg      VFOV : 27.5 deg
```
棋盘是 `assets/calibration/chessboard_8x6_screen.png`（7×5 内角），用户用尺量得
**方格 28.9 mm**。

### 29.2 为什么这件事很重要
`qr_node`、`sim_harness.py` 和所有文档此前都按 "Camera Module 3 ≈ 66°(H) / 52°(V)"
建模。实测这个 640×480 流只有 **35.8° × 27.5°** —— `camera_ros` 在这个分辨率下是
**中心裁切**，不是整幅缩放。（顺带：这也解释了为什么现场画面总像"只有半个人"。）

直接把 `HFOV` 改成 0.625 / `VFOV_HALF` 改成 0.240 之后，**仿真立刻从 8/8 掉到 2/8**：
相机装在 z = 0.1317 m 且完全水平，而货架码牌中心在 z = 0.2325 m，仰角
`atan(0.1008/d)` 在 d = 0.35 m 时是 16°、0.25 m 时是 22°，全部超出 ±13.7° 的竖直半视场
→ **一到架就看不见牌**，7 个场景连锁失败。这不是仿真假象：真机上是同一个几何。

### 29.3 处理：把相机往上抬 17°
竖直半视场 0.240 rad，工作距离 0.25–0.45 m 对应的仰角区间是 0.220–0.384 rad，
取中点 **pitch = 0.30 rad（17.2°）**，两端各留 0.08 rad 余量：
- 0.25 m：仰角 0.384 − 0.300 = 0.084 ✓
- 0.45 m：仰角 0.220 − 0.300 = −0.080 ✓
- 0.90 m 以外（行驶中找牌）：−0.19 ✓ 仍在视场内

落地：
- `make_game_params.py` 新增 `CAMERA_PITCH = 0.30`，写进 `game_params.yaml` 的
  `camera_pitch`；`sim_harness.run_game()` 用 `PITCH = params['camera_pitch']`。
- `qr_node` 的 `--pitch-up` 默认值 0.10 → **0.30**，`--hfov` 默认 1.0 → **0.625**。
- 机械上要在相机支架与车体之间垫一个 **17° 的斜垫**（3D 打印或斜切垫片）。

### 29.4 结果（pitch = 0.30 之后）
- `test_game_manager_sim.py` **8/8**；nominal **137.0 s**（原来 120.8 s —— 视场变窄后
  要更靠近才看得见牌，这是真实代价，仍在 180 s 限内）。
- `test_mission_mc.py` **26/26**，3 seeds 137.0 / 138.9 / 135.8 s，mean 137.2 s，
  零碰撞。
- `test_config_contract.py` OK。

### 29.5 还没做的
- `cx = 408`（正常应 ≈320）：40 帧里 40% 落在左半幅、中心 x 从 227 到 480，仍偏右。
  主点偏 88 px ≈ 5°，可能是裁切窗口本身偏心（`camera_ros` 的 Scalercrop），也可能是
  我的视角分布还不够。**下一步做物理验收**：把码牌放在 300 mm 处，用标定值跑
  `solvePnP`，读数与卷尺比，误差 < 5 % 才认。

## 29. Camera field of view measured on the bench (2026-11-20)

`cv2.calibrateCamera` on 40 views of the 7x5 board (29.1 mm squares, RMS 0.162 px):

```
fx, fy : 990.29, 982.50      cx, cy : 408.20, 199.72
HFOV 35.8 deg   VFOV 27.5 deg
```

That is **half** the 66 deg in the camera datasheet: `camera_ros` at 640x480 uses a
centre crop of the IMX708, so the number that matters for the mission is 35.8 deg,
not the datasheet's diagonal.  fx does not depend on the square size we declare
(x = fx*X/Z), so this result is independent of the "29.1 mm" assumption.

### What it broke, and the fix that does not tilt the camera

The camera sits at z = 0.1317 m and looks horizontally.  A rack plate is at
z = 0.2325 m, so the plate rides **atan(0.1008 / d)** above the optical axis:
16 deg at 0.35 m, 22 deg at 0.25 m.  With a half field of 13.7 deg the plate leaves
the frame exactly when the robot gets close - which is when it needs it.

Tilting the camera 17 deg fixes this (8/8, nominal 137.0 s) but the camera bracket
cannot tilt, so the geometry was changed instead:

| parameter | old | new | why |
|---|---|---|---|
| `APPROACH_RANGE` | 0.30 / 0.35 | 0.50 (A: 0.62) | read the plate from far enough out |
| `STOP_RANGE` | 0.30 | 0.44 | stop servoing at 0.44 m, where the plate is still 13.5 deg up |
| `REAR_PAD_BACK` | 0.474 | 0.474 (unchanged) | moving it out collides B's pad with rack C |
| `rear_backoff_time` | 1.4 s (0.11 m) | 2.5 s (0.20 m) | on the rear pad the plate is 0.29 m away = 19 deg up; back off until it is in frame |
| `sim_harness.HFOV` | 1.0 rad | 0.625 rad | 35.8 deg |
| `sim_harness.VFOV_HALF` | 0.40 rad | 0.240 rad | 13.7 deg |

Result: the last ~0.33 m of every dock is driven blind on odometry + the plate
servo, which is what `stop_range` is for.  Full run: **8/8 scenarios, 26/26
Monte-Carlo checks, nominal 126.9 s** (was 120.8 s with the old, wrong FOV).

### Still open

`cx = 408` where 320 is expected on a 640-wide image, `cy = 200` where 240 is
expected.  A principal point that far off usually means the 40 views were all
skewed to one side of the frame (they were: 40 % of the corners sat left of
centre).  Check it physically: put the plate at 300 mm straight ahead and compare
`solvePnP`'s `left` with a ruler.  A constant offset is harmless (the node centres
on fwd/left), a scale error is not.

## 30. 2026-11-20 整机 bench（真轮子 + 真舵机）

目标：不看二维码、不上场地，也要把"取货—抬升—运送—下降—投放"整条链在真硬件上跑一遍。

**第一版设计错了**：`--bench` 一开始让真里程直接给 Nav2 用（`serial_publish_odom:=true`），
再加一个 `map->odom = (2.72, 1.00, π)` 的静态变换把 odom 原点搬到起点。结果第一个货架
送得干干净净，之后三个全部 `navigation failed (status=6)`——因为轮子在桌上真的滚，
`/odom` 一路累积（跑到 `y = -0.58`），虚拟机器人走出场地边界，规划器报
`Start Coordinates ... was outside bounds`。

**现行设计**：`fake_base` 提供完美里程供 Nav2 消费，`serial_base` 只把 `/cmd_vel` 转发给
轮子、`/lift_cmd` 转发给舵机（`serial_publish_odom:=false`、`publish_odom_tf:=false`）。
即"决策靠假里程，执行在真硬件"。

另外三个坑：

1. **supervisor 170 s 硬超时**：`start_match.sh` 里 `--timeout 170`，到点 supervisor 退出，
   主脚本按"任一组件退出即收工"把整栈关掉（日志末尾 `stopping... stopped.`，看起来像
   "Nav2 自己崩了"）。bench 改为 600 s，且 `mission_timeout:=600`。
2. **DWB `Failed to make progress`**：默认 `required_movement_radius: 0.30` / `10 s`，
   4 核 Pi 上控制环只有 8 Hz、末段又爬行，于是反复 abort（`/cmd_vel_nav` 稳发 10 Hz
   但速度全 0）。desk/bench 分支放宽为 `0.08 m / 30 s`、`xy_goal_tolerance 0.20`、
   `yaw_goal_tolerance 0.35`；裁判场仍用原值。
3. **bench 没有货架也就没有二维码**：`WAIT_RACK_QR` 15 s 超时后转背面、再超时、跳架。
   给 supervisor 加 `--geometry`（`start_match.sh` 在 `BENCH=1` 时自动加），用
   `rack_<k>_cx/cy` + `plate_to_center` + `camera_forward` 反算 `fwd/left/bearing` 发到
   `/qr_detection`。

**实测（2026-11-20 19:59 起，Pi 4 核）**：

```
base: fake_base odometry + real wheels/servo over /dev/esp32
DRIVE_TO_RACK -> WAIT_RACK_QR -> DOCK_RACK -> LIFT_UP    (lift up: S1=90 deg)
  -> DRIVE_TO_DEST -> DOCK_SLOT -> LIFT_DOWN             (lift down: S1=50 deg)
  -> EXIT_SLOT -> shipment delivered (n total, score 5n)
280.1 s: mission finished: END QR scanned; 4 shipments, score 20
bringup.log: lift up x4, lift down x5
```

## 31. 2026-11-20 离场建图：用假里程 + 合成雷达扫出一张带货架的 field 图

课程要求的地图是 `maps/field.pgm`，那是照着任务书图纸合成的：只有四面墙。真跑起来
货架不在代价地图里，路径只能靠 `game_params.yaml` 的已知坐标绕，**货架一偏就得靠二维码硬纠**。
想换成真图，但人不在场地、雷达看到的是实验室。于是把"建图"拆成两半：
**里程用 `fake_base`（完美），雷达用 `fake_lidar`（按已知场地几何做光线投射）**，
剩下的事全交给真的 `slam_toolbox`。

### 31.1 新增工具（`pi_stack/tools/`）
| 文件 | 作用 |
| --- | --- |
| `fake_lidar.py` | 720 线、±180°、8 m 的合成 `/scan`；把射线打到四面墙 + 四个货架的 16 条边上；顺带发 `base_link→lidar`（z 0.0648） |
| `scout_scan.py` | 走一条"外圈 + y=1.05 横穿"的覆盖路径（避开货架脚印），把世界坐标误差旋到机体系再发 `vx/vy` |
| `scan_map.sh` | 一键：清场 → fake_base → fake_lidar → slam_toolbox → scout → 记录 `map→odom` → `map_saver_cli` → 校正 |
| `tf_probe.py` | 打印一次 `map→odom` 的 `x y yaw`，给校正用 |
| `fix_scanned_map.py` | 把 slam 的 map 帧重采样回 odom（= 场地）帧，并把墙外标成障碍 |

### 31.2 踩到的四个坑（都已修）
1. **`set -u` 会杀死 ROS 的 setup.bash**：`/opt/ros/jazzy/setup.bash: line 8: AMENT_TRACE_SETUP_FILES: unbound variable`。
   脚本改成 `set -eo pipefail`，在 `source` 前后 `set +u`。
2. **`game_params.yaml` 是 ROS 参数文件**，顶层是 `game_manager: ros__parameters:`；直接 `yaml.safe_load` 拿不到
   `rack_a_cx`，`fake_lidar` 只画出四面墙（日志 `4 segments` 而非 `20 segments`）。
3. **`slam_toolbox` 默认 `base_frame: base_footprint`**，本车只有 `base_link`，于是刷屏
   `Failed to compute odom pose`、`/map` 永不出现。必须传仓库里的
   `config/slam_toolbox.yaml`（其中 `base_frame: base_link`）。
4. **`game_manager` 的 180 s 任务超时**会把排练截断成"mission timeout; 1 shipments"，
   而 `desk`/`bench` 都比仿真慢得多。`start_match.sh` 现在对 `--desk`/`--bench` 都传
   `mission_timeout:=600.0`，supervisor 的 `--timeout` 同样 600。

### 31.3 扫出来的图
```
$ bash pi_stack/tools/scan_map.sh
   map->odom = -0.0038 0.0161 -0.0105
[INFO] [map_saver]: Map saved successfully
wrote field_scanned_aligned.pgm (75x54 @ 0.05 m, 435 occupied cells)
```
- 四个货架在图上成环状（射线只打到箱子边，内部仍是未知）——中心和真值对照：
  C (1.20,1.47) vs 真值 (1.135,1.46)、B (2.00,1.59) vs (1.935,1.61)、
  D (1.90,0.66) vs (1.835,0.62)、A (1.35,0.36) vs (1.334,0.321)；
  系统性偏 +0.05 m 是重采样取格心的半格误差，不影响代价地图。
- 这张图已装成 `maps/field.pgm`，原来的图纸图留作 `maps/field_drawing.pgm`。

### 31.4 用这张图跑导航（部分验证）
- 第一次：`--desk` + 扫描图，第一段 `DRIVE_TO_RACK` 花 136 s（仿真 9 s），A 送完后再也走不动。
- 根因之一是 **`inflation_radius 0.30`**：A 的接近位 (1.867,0.221) 离墙只有 0.22 m，
  整个接近位落在膨胀层里；货架进了地图以后，A 与墙之间 0.15 m 的缝也被完全堵死。
  改成 **`inflation_radius 0.15` + `cost_scaling_factor 4.0`**，第一段降到 **42 s**，
  A 完整送达（`shipment delivered (1 total, score 5)`）。
- 仍未通过：送到第 2 架时 `Failed to make progress` —— 车停在 B 的接近位 0.19 m 处
  （(2.329,1.742) vs (2.468,1.610)），DWB 输出零速、反复 abort。
  这是"真实代价地图 + 真实地图"暴露的新问题，和仿真里"假 Nav2 忽略代价地图"完全不同：
  **接近位的最后 20 cm 在膨胀层边缘，DWB 找不到可行轨迹**。
  下一步：把接近位再往外挪 0.10~0.15 m，或给 `FollowPath` 换 `RPP`/放宽 `xy_goal_tolerance`。

### 31.5 怎么切回 / 怎么重扫
```bash
# 用图纸图（旧行为）
cp pi_stack/src/robot_navigation/maps/field_drawing.pgm \
   pi_stack/src/robot_navigation/maps/field.pgm
# 重扫（约 2 分钟，不需要人）
bash pi_stack/tools/scan_map.sh
```

## 32. 全链排练跑满 4/4：货架在静态图里不能是"致命障碍"（2026-11-20）

用扫描图（§31）在真 Pi 上跑完整流程时，第 1 架送达后就再没送出过任何一架。
`game_manager` 只有 `navigation failed (status=6)`，`nav2.log` 里真正的原因是：

```
[planner_server]: GridBased plugin failed to plan from (1.94, 1.60) to (0.55, 1.48):
  "Failed to create plan with tolerance of: 0.200000"
```

起点 (1.94, 1.60) 正是货架 B 的中心 —— 机器人举着 B 站在 B 的格子里，
规划器看到"起点在致命格"，任何目标都规划不出来。

修法（`pi_stack/tools/mark_racks_traversable.py`）：

* 扫描图里的四个货架簇重涂成 **cost 100**（可通行但昂贵），墙仍是致命；
* `field.yaml` 的 `mode: trinary` → **`mode: scale`**（trinary 会把 100 判成 unknown，
  scale 才能把灰度值线性映射成代价值）。

顺手修的两处：

* `nav2_params.yaml` 的 `inflation_radius` 0.15 → **0.10**：A 的接近位离墙 0.22 m，
  0.15 的膨胀把整条通道吃满，第一段 `DRIVE_TO_RACK` 要跑 136 s 甚至规划失败。
* `game_manager_node.py` 的失败日志补上 Nav2 的 `result.error_msg` 与出事的那条 goal，
  否则只剩一个 `status=6`，事后无法定位（这次就是靠新日志才认出"起点在货架里"）。

结果（`start_match.sh --bench --supervisor`，相机 9.3 Hz + 雷达 10.0 Hz + 真轮子 + 真舵机）：

```
START scanned; 4 racks queued: A, B, C, D
shipment delivered (1 total, score 5)
shipment delivered (2 total, score 10)
shipment delivered (3 total, score 15)
shipment delivered (4 total, score 20)
mission finished: END QR scanned; 4 shipments, score 20
bringup.log: lift up x4, lift down x5
```

START 扫描 → END 扫描 **422 s**（仿真 127 s；4 核 Pi 上 Nav2 只有 8–9 Hz，
且相机/雷达/编码器全在同一颗 CPU 上）。三轮排练的失败次数从 12 → 1 → 1。

## 33. 全链排练从 422 s 压到 179.5 s：真瓶颈是 qr_scanner（2026-11-20）

`--bench` 跑满 4/4（§32）但用了 422 s。先量 CPU 再动手，`ps -eo pcpu,args --sort=-pcpu`：

```
79.5 %  qr_scanner/qr_node --rate 3.0
27.7 %  game_manager
18.9 %  bt_navigator
18.4 %  controller_server
17.8 %  lifecycle_manager_navigation
13.7 %  fake_base
11.2 %  camera_node
```

`qr_scanner` 一个人吃掉近一个核。原因不是频率（已经限到 3 Hz），而是**像素**：
`cv2.QRCodeDetector` 在 640 px 上实测 `detectAndDecode` 110 ms + `detectAndDecodeMulti` 41 ms，
一帧就是 150 ms；限到 3 Hz 仍然 45 %，加上节点开销就是 80 %。实测 320 px 只要 20 + 19 ms。

改法：`camera_qr.launch.py` 新增 `max_width` 参数（默认 **320**）并透传给 `qr_node --max-width`。
50 mm 的牌在 0.5 m 处、320 px 宽下仍有约 50 px，解码绰绰有余。

结果（同一台 Pi、同一张扫描图）：

| | 改前 | 改后 |
| --- | --- | --- |
| load average（跑任务时） | 8.10 | 5.20 → 启动瞬间 10.99 后回落 |
| qr_scanner | 79.5 % | 47.3 % |
| 导航失败次数 | 1（三次重试） | **0** |
| START → END | 422 s | **179.5 s** |
| 送达 | 4/4 | 4/4 |

### 试过但必须回退：杀掉未用的 Nav2 节点

`route_server`、`smoother_server`、`waypoint_follower`、`opennav_docking` 不在这条 BT 上，
理论上杀掉能省 30 % 的核。实测**不行**：

```
[lifecycle_manager_navigation] Deactivating behavior_server
[lifecycle_manager_navigation] ERROR: Failed to change state for node: route_server.
                                    change_state service is not available!
[lifecycle_manager_navigation] Failed to re-establish connection from a server crash
                                    after maximum timeout.
```

`lifecycle_manager_navigation` 与它启动的每个 server 都建了 bond；杀掉其中一个，管理器
把整套导航栈拆掉，之后每个目标都被 `navigation goal rejected`。**要省这部分 CPU，只能不去
launch 它们，不能事后 kill。** `start_match.sh` 里 `TRIM_NAV2` 开关保留但默认 0，注释写明原因。

### 另外

新增 `pi_stack/tools/pi_teardown.sh`：按 `/opt/ros/jazzy/lib/nav2_`、`lidar_ros_ws/install`、
`camera_ws/install3`、`mission_supervisor` 等模式硬清场，并报告剩余进程数。
起因是 `pi_kill_all.sh` 漏掉了几个 `ros2 launch` 的孤儿进程，导致下一轮报
`Nav2 is already running; stop it first` 然后自己退出。

## 34. 真车首轮 bring-up：六项轮子方向全 PASS（2026-11-20）

新增 `pi_stack/tools/base_check.py`：发 `/cmd_vel`、读 `/odom_raw`，把"看起来在动"变成六个可
判定的数。真车实测六项全 PASS（前后、左右横移、正反自转），死区 `0.02/0.03/0.05` 与指令
一致，说明 **M1..M4 接线、编码器 A/B 极性、麦轮横移符号都无需翻转**。

同时补了 `pi_stack/tools/pi_teardown.sh`：按路径模式（`/opt/ros/jazzy/lib/nav2_`、
`lidar_ros_ws/install`、`camera_ws/install3`、`mission_supervisor` …）硬清场并回报剩余数。
`pi_kill_all.sh` 会漏掉 `ros2 launch` 的孤儿进程，下一轮就报 `Nav2 is already running`。

细节与待量项见 `pi_stack/docs/bringup_record_2026-11-20.md`。

## 35. 供电预算：整机满载把 5 V 拉到 4.72 V，Pi 直接重启（2026-11-22）

### 症状
跑全链（相机 + 雷达 + Nav2 + 真轮子 + 真舵机 + 看板）时，Pi 会在 1–2 分钟后**整机掉电重启**，
不是任务逻辑崩：`ping` 返回 `Destination host unreachable`、`arp -a` 里 Pi 的条目消失、网关还在。

### 实测（`pi_stack/tools/pwr_probe.py`、`power_watch.py`）
| 场景 | EXT5V min | median |
| --- | --- | --- |
| 空载 | 4.918 | 4.933–4.954 |
| 四轮 `V 0.12 0 0` 6 s | 4.918 | 4.957 |
| 四轮 + 舵机 `S 90/50` 交替 12 s | 4.903 | 4.951 |

→ 电机与舵机本身压不垮（全程没有一次低于 4.80 V）。真正压垮的是 **CPU 满载**：

```
t,ext5v,core_a,core_v,load1,throttled
121.6,4.722,3.367,0.892,8.98,0x50000
121.8,4.786,3.063,0.893,8.98,0x50000
122.1,4.777,4.063,0.892,8.90,0x50000     <- 之后 Pi 重启
```

核心 3.1–4.1 A（5 V 侧 ≈ 20–25 W）、load average 8.9，5 V 轨掉到 **4.72 V**，
越过 PMIC 的欠压阈值（≈4.63 V）就重启。`vcgencmd get_throttled` 长期为
`0x50000`（bit16 欠压 + bit18 降频，开机以来粘滞），空载 4.92–4.95 V 已经比标称低 50–80 mV。
`usb_max_current_enable` 本来就是 1，所以**不是 3 A 限流**。

### 结论
这是**硬件供电预算**问题，软件只能减小峰值、无法根治：
- 官方 5.1 V/5 A 电源直接喂 Pi 时一次都没掉过；
- 电池走板上 5 V 级时，只要 CPU 满载就掉。

### 已做的软件侧缓解
- `start_match.sh --low-power`：`width:=320 height:=240 decode_rate:=2.0 max_width:=320`，
  把相机与解码的 CPU 砍一半以上（`robot_bringup.launch.py` 补了 `max_width` 透传）。
- 跑任务时**不要再开** `live_view.py`（看板本身 +2 个图像订阅），需要看就单独跑。
- `pi_stack/tools/power_watch.py`：5 Hz 记录 `~/dase7503/logs/power.csv`，掉电后能回看最后的电压/电流。

### 现场该怎么接（按优先级）
1. **Pi 单独用官方 5.1 V/5 A 电源或独立 5 V/5 A buck**，电机与舵机走电池——这一条最稳。
2. 只能一块电池时：电池 → 独立 5 V/5 A buck（≥5 A 连续、带 1000 µF）→ Pi；不要再串板上那一级。
3. 线：短、粗、带 emark 的 USB-C 线；接头不要走 T 型转接。
4. 软件：`--low-power`，任务期间关看板。

## 36. 掉线不是掉电：是 WiFi 链路断（2026-11-22 更正）

§35 把"跑着跑着就连不上"判成欠压重启，**判错了**：用户确认每次断电都是他自己拔插的。
真实现象是 **Pi 一直在跑，但网络没了**（`ping` 是 `Destination host unreachable`、`arp -a` 里
Pi 的条目消失、网关还在）——这是 WiFi 链路掉，不是主机重启。

两个诱因（都能解释"只在满载时掉"）：
1. 链路跑在 **USB 网卡**上（`wlx107c612c3b3f`，`rtw88_8822bu`，`lsusb` 里 `0b05:184c`）。
   满载时 5 V 轨确实掉到 4.72 V（§35 有数据），USB 口供电跟着掉 → 网卡复位/掉线；
2. **WiFi 省电**：CPU 满载时省电模式会把射频挂起，表现就是 SSH 卡死。

处置（`pi_stack/tools/`）：
- `net_harden.sh`：关掉功率节省（`iw dev <if> set power_save off`）并写
  `/etc/NetworkManager/conf.d/99-wifi-powersave-off.conf`（`wifi.powersave = 2`），
  同时打印当前用的是板载还是 USB 网卡；
- `net_watch.sh`：每 2 s 记一次 `operstate / IP / iw link / dmesg` 到
  `~/dase7503/logs/net.log`，下次掉线能直接看到是"射频断开"还是"USB 复位"；
- 长期方案：**用板载 WiFi 或网线**，别让 USB 网卡和相机抢同一路 USB 供电。

`--low-power`（§35）仍然保留：它压的是 CPU 峰值，对"省电导致掉线"和"轨压跌落"都有帮助，
只是不再是掉线的**根因**。

### 36.1 更正（同日，用户澄清）

"WiFi 没了"是因为 **Pi 关机了**，用户看到的就是黑机、之后自己拔插才恢复 —— 所以 §36 的
"只是链路断"也是错的，**§35 的方向（供电）是对的**，需要补的是机制：

Pi 5 的 bootloader 默认 **`POWER_OFF_ON_UNDER_VOLTAGE=1`**：5 V 轨跌破阈值时它**直接断电**，
而不是像 Pi 4 那样只降频。这正好解释我们看到的全部现象：
`power.csv` 停在 4.72 V / core 4.06 A（≈25 W）→ 文件不再增长（机器停了，不是网络黑洞）→
`vcgencmd get_throttled` 回来是 `0x50000`（欠压 + 降频的粘滞位）→ 用户拔插后 `uptime` 归零。

处置分两层：
1. **根治**：Pi 用官方 5.1 V/5 A 或独立 5 V/5 A buck，电机/舵机走电池（用户已实测"Pi 直接接电源不会掉"）。
2. **临时兜底**：`pi_stack/tools/power_policy.sh off` 把 `POWER_OFF_ON_UNDER_VOLTAGE` 置 0，
   掉压时保持运行（代价是硬复位可能损坏 SD 卡，只在比赛中途用）。
   `power_policy.sh show` 会打印当前策略 + 本次开机的 `get_throttled` 与实时 5 V。

`net_harden.sh` / `net_watch.sh` 仍然有用（USB 网卡 + 省电确实会额外掉线），但它们不是这次的原因。

### 36.2 根因确认：Pi 的 5 V 来自 ESP32 板的 5 V 引脚（2026-11-22）

实测接法 = `7.4 V 电池 → 扩展板 → 板载 5 V 输出 → Pi`。这块板子的 5 V 级本来是给 Pi 5
"5.1 V / 5 A" 设计的，但实际：
- 空载只有 **4.92–4.96 V**（标称 5.0，已经低 1%）；
- 满载（core 3.9–4.1 A，整机约 20–25 W）掉到 **4.72–4.80 V**；
- 0.1 inch 排针单针额定约 3 A，5 A 从一两个针脚过去本身就是超额使用，接触电阻再叠一层压降。

Pi 5 的稳定工作下限约 4.85 V，跌破 ≈4.63 V 就记 `throttled` 并（默认）**断电**。
所以"时不时断电"不是 Pi 的问题，是**电源这一级带不动**：小马拉大车。

正确接法（二选一）：
1. `电池 → 独立 5 V/5 A buck（≥5 A 连续，加 1000 µF）→ Pi USB-C`；扩展板只带电机与舵机；
2. 桌面/排练阶段 `官方 5.1 V/5 A 电源 → Pi`，电机舵机走电池。

两条都必须共地，且不要在 Pi 的 USB-C 和 GPIO 5 V 上同时供电。

### 36.3 CPU 压测判定：这一级 5 V 连 Pi 单独都带不动（2026-11-22）

`pi_stack/tools/cpu_load_probe.sh 20`（四核满载 20 s、**电机完全不动**、0.5 s 采样）：

```
空载 4.867 V  ->  满载 min 4.698 V / median 4.715 V / max 4.772 V
verdict: 5 V stage cannot carry the Pi on its own
```

同一块电池、同一根线、`throttled=0x50000` 在开机 1 分钟内就出现。两个结论：
1. **不是电机/舵机干扰**，是这一级 5 V 的负载调整率不够（4.7 V × 约 4.5 A ≈ 21 W 已经到顶）；
2. 空载从早前的 4.92–4.96 V 掉到 4.87 V，说明余量还在变小（电池电量或板子温度），
   **不要在这个供电下跑正式任务**，必断。

→ 比赛必须换独立 5 V/5 A（buck 或 PD 充电宝），见 `hardware.md`「比赛供电方案」。

## 37. bench 用 `direct_drive` 走直线的移速路径（2026-11-22）

### 37.1 问题
用户对照 `alphabetical.mp4`（仿真）说"真机运行的不对劲"：仿真里机器人沿路线**纯平移**
（`tests/sim_harness.py` 的 `_follow_route()` 注释写着 "heading is never touched"），
而 bench 走 Nav2 + DWB，会绕开膨胀层画弧、到点还要转个圈，肉眼完全不像同一条路线。

### 37.2 改法
`pi_stack/src/game_manager/game_manager/motion.py` 新增三个纯几何函数：

| 函数 | 作用 |
| --- | --- |
| `_rect_hits(...)` | SAT 判矩形重叠 |
| `seg_clear(a, b, racks, hx, hy, ...)` | 一条线段是否避得开所有货架（`grace` 米内免检＝刚抬起、还压在架子上的那一段） |
| `plan_route(x0, y0, x1, y1, racks, hx, hy, ...)` | 直线可走就用直线，否则按"货架外扩 `hx+0.05` 的四个角 + 场地四角"建可见性图跑 Dijkstra |

`game_manager_node.py`：
- 新参数 `direct_drive`（默认 false）、`direct_speed`（默认 0.18）；
- `_navigate_to()` 在 `direct_drive` 为真时改成 `_start_route()`，日志 `direct drive: N legs, X.XX m`；
- `_follow_route()` 用 `strafe_cmd(pose, waypoint, pose.yaw, ...)`：**航向锁死当前朝向**，
  所以 `wz` 恒为 0（监控 `monitor.csv` 实测 `max|wz_cmd| = 0.000`）；
- 载货时车体框放大成 0.1745 m 半宽（货架 350 mm 长边跟着走）。

`start_match.sh` 只在 `--bench` 时加 `direct_drive:=true direct_speed:=0.18`；
比赛（`--field`）仍旧走 Nav2，一行都不改。

### 37.3 结果（真 Pi、真轮子、真舵机、真相机、真雷达）
```
START scanned; 4 racks queued: A, B, C, D
direct drive: 1 legs, 0.97 m     <- 起点 -> A 面
...
shipment delivered (4 total, score 20)
mission finished: END QR scanned; 4 shipments, score 20
```
- **4/4、score 20、130.6 s**（仿真同名场景 115.7 s，差 13%）；
- `max|wz_cmd| = 0.000`、`max|vy_cmd| = 0.120`（横移代替转向）；
- 轨迹 15.78 m，全部是直线段，形状与 `alphabetical.mp4` 一致；
- 证据：`docs/trails/bench_2026-11-22_direct_{trail.png,pose.csv,monitor.csv,game_manager.log}`、`docs/trails/bench_replay_direct.mp4`。

### 37.4 两个踩过的坑
- `self._direct` 等字段一开始插在 `self._last_goal = None` 之后，而那一行在 `__init__` 里
  根本不存在（只在 `_navigate_to` 里）→ `AttributeError: 'GameManager' object has no attribute '_direct'`。
  改成按行号插在 `self._retry_goal_at = None` 之后。
- `_racks_for_route()` 写成 `self._params.get(...)`，节点上没有 `_params` →
  `AttributeError ... Did you mean: '_param'?`，节点 exit 1。改成 `self._param(f'rack_{key}_cx')`。

## 38. 举起的货架必须当车的一部分来避让（2026-11-22）

### 38.1 用户报的现象
"车返回时撞到了 B，当车举起 B 时向前走撞到了 C，返回时又撞到了 D" —— 三条都对，而且是同一个原因。

### 38.2 三个真 bug
1. **`_rect_hits()` 的 SAT 写反了**（`motion.py`）：循环里遇到一条分离轴就
   `return True`，正好相反——应当 `return False`（分开了），四条轴都分不开才
   `return True`。后果：几乎任何位置都判成"撞"，可见性图找不到任何通路，
   `plan_route()` 静默回退成直线，于是**每段都是 `1 legs`**、直接穿过货架。
2. **举起的货架没有参与避让**：原来只是把车体框放成 0.1745 m 的方框。货架实际是
   0.14(前后) × 0.35(左右)、中心在 base_link 前方 0.074 m —— 方框前方少算 8.5 cm、
   后方多算 6 cm。改成"车体框 + 一个跟着车走的货架框"（`seg_clear(..., extra=)`）。
3. **已投放的货架不在障碍表里**：`_racks_for_route()` 只返回四个货架的**标称**位置，
   投放完的货架已经搬到目的地却仍按原位算、目的地那边完全不设防 —— 这就是
   "返回时撞到 B / D"。

### 38.3 改法
- `motion.py`：`_rect_hits()` 修正 SAT；`seg_clear()` 增加 `extra=(ox, oy, hx, hy)`
  参数（跟着车走的世界系方框），并逐采样点同时检查车体与货架；`plan_route()` 增加
  `extra`、`pad`；可见性图节点外扩量按"车体 ∪ 货架"的最大半径算。
- `game_manager_node.py`：
  - `_racks_for_route()` 改成"**站立货架（去掉正在举的那架）+ 已投放货架**（按
    `_destination_points` 里已填的槽位）"；
  - `_start_route()` 载货时传 `extra=((plate·cosθ, plate·sinθ, 0.075, 0.180),)`，
    且 `pad=0.09`（空车 0.06）；
  - `_follow_route()` 的 `tol` 0.035 → **0.020**（跟得更准，少给拐角留偏差）。

### 38.4 效果（第 4 轮 bench）
- 4/4、score 20；`direct drive: 3 legs, 3.13 m` 出现（B→2 号槽绕开 C）。
- `clearance.csv` 1382 个采样：**最小间隙 +0.008 m（C）**、第二 +0.014 m（B）、
  **负间隙 0 个**（上一轮同一位置是 0.000 m、再上一轮是 −0.001 m）。
- 继续加余量（车体 0.10 / 载货 0.13）会让 D→3 号槽变成"无可行路径"，说明这个场地
  的货架间距（0.36 m）对 0.35 m 的托板本来就只有一条缝；现行 0.06/0.09 是实测下
  既能走通又不再相碰的折中。


## 39. 2026-11-22 绕行必须避开四面墙；回放不再画"影子货架"

**现象**：用户截出三张回放图——举着 B 时"撞到 B"、返程"撞到 D"、以及绕行段**贴着北墙走**（y≈1.95，车身半宽 0.1245 + pad 0.09 已经越界）。

**三个原因**

1. `plan_route()` 的障碍表里**只有货架，没有墙**；场地四角节点写死 `(0.15, 0.15)`，而车体半宽 0.1245 加跟踪余量 0.09 需要 0.215 m，节点本身就在禁区里。
2. 回放把"站立货架"永远画在原位：货架被举起来之后还画在架位上，看起来像"车撞进架子"，其实是 DOCK_RACK 的正常钻进。
3. 上一轮修好的 SAT 判定让规划器能算出绕行，但绕行路径又踩了第 1 条。

**改法**

- `seg_clear(..., bounds=None)`：每个采样点要求 `max(hx,hy)+pad` 落在 `bounds` 内，越界即判"不通"；`plan_route()` 传 `bounds=(0,0,3.02,2.00)`，四角节点改成 `wall = max(ex_x, ex_y) + pad + 0.02`（载货时 0.29 m）。
- `replay_real.py` 新增 `rack_timeline()` + `draw_racks()`：按日志的 `rack QR confirmed` 与 `drop slot N at (x, y)` 维护"站立 / 在托板上 / 已落位"三态——被取走的架子不再画在原位，落位后画成绿色。

**实测（run6，4/4、score 20）**

```
worst wall clearance: +0.087 m on x wall at t=44.98 s
chassis overlap hits: 0   worst gap +0.019 m (B @ t=55.98 s)   <- DOCK_RACK 钻进架子，正常
plate   overlap hits: 0   worst gap +0.094 m (A @ t=137.48 s)
行驶段(|DRIVE_*|) 离墙最小 +0.175 m，<0.10 m 的采样 0/107
```

**教训**：规划器的"静默回退直线"必须显式告警（本次已加 `warn('no collision-free route; falling back to a straight line')` 的等价日志），否则几何 bug 会以"看起来改了其实没改"的形式藏一整轮。

## 40. 2026-11-26 现场：雷达接管 map->odom，货架前静置 + 原地转头读码

**背景**：11-26 白天已经把四个接近点和 0.37 m 站位调好，但整场仍然 0/4，
失败信息是 `docking with rack A failed on its front face`。

**40.1 站位少了 0.135 m（算术，不是传感器）**
`rack_*_x` 是**车心**接近点，而二维码贴在架子中心往外 0.07 m 的那一面。
旧的 `rack_a_x 1.5236` 只让车心离牌 0.335 m ⇒ **相机离牌 0.235 m**，
比 `stop_range 0.37` 还近，牌一进画面就出画；伺服要攒 3 条中值才动作，
于是一次都不动，静等 25 s 超时。改成 `牌 x + 0.48`：
`rack_a_x 1.6690 / b 2.3670 / c 1.8640 / d 2.4720`，仿真立刻 4/4（124.4 s、0 碰撞）。

**40.2 `dock_timeout` 被搜索流程吃光**
真机第一场：A 站住 2.5 s + 转头搜索 17.4 s + 居中 2.9 s = 23.8 s，
剩下 7.5 s 推 0.553 m，然后 `docking failed`。新增 `rack_dock_timeout: 48.0`
（`dock_timeout: 25.0` 仍给投放槽位），并把超时与几何失败分开打日志
（`ran out of time (phase push)` vs `failed on its front face`）。

**40.3 DOCK_RACK 期间位姿被冻结，推进距离恒 0**
为了让对接不被雷达修正打断，门控在 `DOCK_RACK` 时只重发冻结位姿；
而推进距离是用地图位姿算的 `moved = hypot(pose - from)`，于是恒为 0、`left_to_go`
一直是 0.553。改成用 `odom` 帧算（`_get_odom_xy()` 查 `odom -> base_link`），
拿不到 TF 时自动退回地图位姿，所以仿真不受影响。

**40.4 读码策略按现场要求重写**
到位静置 2.5 s（`rack_hold`）→ 看不到牌就原地小幅慢转
`[+15, -15, +30, -30, +0]` 度（0.16 rad/s，每步停 0.9 s，最后回原航向）→
每次读数都要 3 条中值一致才动。删除左右横移扫掠（`rack_scan_strafe 0`，
横移会把车体挤进货架腿），删除"绕到背面读码"（`_go_round_back` 直接 `return False`，
四个调用口全部落到"跳过这个架"）。代价：读不到就少送一个架。

**40.5 C→D 撞 START 立牌**
`START` 柱在 (2.48, 0.66)，D 的停靠点 (2.472, 0.368) 几乎同一列；C→D 那段实际是倒车，
车尾右角扫过柱子西南角 28×27 mm。柱子与 D 架之间只有 0.16 m 净缝（车体 0.23 m），
柱子东界与东墙之间只有 0.13 m ⇒ 车心只能走 x = 2.78。加两跳：
`rack_d_via = (2.78, 1.00, -90°)`、`rack_d_via2 = (2.78, 0.368, 180°)`，
`rack_d_y` 0.368 → 0.348（否则投放时蹭 slot 3 里的 A）。
`probe_post.py` 量到 START 间隙从 **−0.024 m 变成 +0.081 m**，整场 131.0 s、4/4、0 碰撞。

**40.6 雷达侧的三处判据修正**
* `LINE_MIN_PTS` 原来是固定 24 点，而 450 束的头在 3 m 处束距 9 cm，1.1 m 的远墙只有二十几点，
  被系统性丢掉；改成按线长放宽（每 10 cm 至少一点），同一帧从 1 条线变 5 条。
* 平行面对塌陷：南北两面法向一个 +90° 一个 −90°，原来按法向角最近分配会让两条线都塞给同一面墙；
  改成"这面墙会把车放在哪儿、离先验多近"来破平局。
* `PRIOR_GATE 0.60` + `SUPPORT_MIN 0.40`：离先验超过 0.6 m 的"墙"是货架面或地面木轨
  （11-26 04:03 两条 0.38/0.33 m 的货架面被当成西墙和南墙，位姿塌到 (0.4,0.4)），
  不再参与投票；一个轴支撑不足 0.40 m 就不发布。

**40.7 页面（`real_feed.py`）**
`/map.png` 把 `/scan` 按安装角 90° + 倒装 y 翻转转进场地；云点裁剪原来卡在 `0..FIELD_W`，
而挡板就立在边界上、回波落在线外 2–5 cm，于是墙上一个点都画不出来 —— 放宽到 ±0.30 m。
横幅区分 `weak`（只有 1 面墙）/ `no fix`（求解器在跑但拒答）/ `solver stopped`（进程没了）。

**40.8 已知未修**
车停在垫子正中时求解器读 **(2.82, 1.04)**，比 (2.72, 1.00) 偏 +0.10 / +0.04 m，四次测量一致。
判为"挡板立在评分区印刷线外、模型按印刷线算"；试过把 `--y0` 推到 −0.04，x 完全跑偏
（解出 (0.97, 1.05)），所以保持现状 —— 偏差是常数，四架二维码会重锚，mission 不受影响。

**40.9 操作侧**
`preflight.sh` 修掉一个"假绿"：它读 `/tmp/tb_pose.log`，而 Pi 重启后该文件不存在、
watcher 也没起，"没有位姿"与"位姿很好"在脚本里长得一样。现在文件缺失或 15 s 未更新就改读求解器日志，
一条位姿都读不到时直接 `bad`。
`mission_supervisor.py` 原来把 `/odom` 直接当场地坐标，雷达接管 `map->odom` 后会喊假警报
（`pose (0.265, 0.087)`、`START plate not in view`），因此**误停过一场正常在跑的 mission**；
现在用 TF 把 `/odom` 组合进 map 帧。

现场跑法与参数表见 `docs/FIELD_RUNBOOK.md`，仓库总览见仓库根 `docs/REPO_MAP.md`。
