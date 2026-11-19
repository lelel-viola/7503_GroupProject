# 现场量测表（打印这一页，带卷尺、卡尺、记号笔）

> 版本：2026-11-17（含现场照片核对后的 11 项）。量完把"填哪里"那一列改掉，跑一遍
> `python3 pi_stack/tools/make_game_params.py && python3 pi_stack/tests/test_game_manager_sim.py`（应仍 8/8）。
> 卷尺精度按 ±5 mm 记，够用；小于 5 mm 的差别不要手调。

## 一、底盘（4 个）

| 量什么 | 怎么量 | 现在用的是 | 填哪里 |
| --- | --- | --- | --- |
| 轮径 | 卡尺量麦轮外径（含滚子）；或贴胶带在地上推 10 圈量总距离 ÷10π | **65.0 mm（已知）** | `chassis_firmware/components/motor/motor.h` 的 `MOTOR_WHEEL_DIA` / `MOTOR_WHEEL_CIRCLE` |
| 轮距 Lx、轴距 Ly | 左右轮心距、前后轮心距，各取一半 | **0.0795 / 0.082（URDF 已知）** | `car_motion.h` 的 `ROBOT_APB = Lx + Ly`（现 0.1615）、`ROBOT_WIDTH/LENGTH` |
| 整车外廓 | 最长处、最宽处（含轮子、含线束） | **229 × 189 mm（CAR CAD）** | `make_game_params.py` 的 `FOOT_HX, FOOT_HY`（现 0.1244 / 0.1045） |
| 最高点 | 卷尺，地到最高处（升降收到底） | **174.8 mm（CAR CAD）**，规则限 180 → 只剩 5 mm | 真要加东西就先量这一项 |
| 编码器每转脉冲 | 手转轮子 10 圈，看 `/rpms` 累计或固件计数 ÷10 | **1040（厂商值，待确认）** | `motor.h` 的 `MOTOR_ENCODER_CIRCLE` |

## 二、货架与二维码（每个架各量一次，4 × 7 项）

| 量什么 | 怎么量 | 现在用的是 | 填哪里 |
| --- | --- | --- | --- |
| 货架中心 x / y | **量地上那块黄色贴纸的中心**（贴纸就是货架的定位标记，比量顶板准）：从目的区内壁往起点方向量 x，从左墙往上量 y | A 1.334/0.321、B 1.935/1.610、C 1.135/1.460、D 1.835/0.621（图纸 ±25 mm） | `make_game_params.py` 的 `RACK_CENTRES` |
| 码牌横向偏移（逐架） | 牌面中心到架子长轴中线的距离，沿 +y 为正、−y 为负 | 0（照片看 C 约 −40 mm、D 约 −10 mm） | `QR_OFFSET_PER_RACK` → `rack_<k>_qr_offset_y` |
| 码牌中心离地高 | 卷尺，地到码牌中心 | 0.2325 m（照片估 0.17–0.20） | `qr_node` 的 `--qr-side` 之外，主要影响相机 `pitch_up` |
| 二维码边长 | 只量黑白方块部分，不含白边 | 0.050 m（假设） | `camera_qr.launch.py` 的 `qr_side` |
| 货架腿内净宽 | 两个**前腿内侧**之间（别量顶板） | 0.310 m（= 350 − 2×20） | 仿真 `sim_harness.py` 的 `LEG`、`RACK_DY` |
| （已删除）垫板台阶 | ~~架子底下那块黄板~~ **是地面贴纸，不是板**（11-17 现场确认），架子直接落地，没有台阶 | 0（仿真按平地，无需改） | — |
| 架内净高 | 垫板面到顶板下沿 | 未知 | 剪叉行程够不够抬离地 20 mm |

## 三、相机与升降（各一组）

| 量什么 | 怎么量 | 现在用的是 | 填哪里 |
| --- | --- | --- | --- |
| 相机安装偏移 | 相机光心到 base_link 原点：往前 x、往上 z | **前 0.1086 / 高 0.1317（CAR CAD）**，只在改装相机座时才需重量 | `game_params.yaml` 的 `camera_forward`、`camera_qr.launch.py` |
| 相机俯仰 | 镜头轴线相对水平，抬头为正 | **0（水平，CAR CAD）** | `pitch_up` |
| 升降行程与中心 | 抬到顶时货架腿离地多少；升降面在 base_link 前方多远 | `plate_to_center` 0.074、`lift_offset` 0.0 | `game_params.yaml` |

## 四、场地与官方码牌（各一次）

| 量什么 | 怎么量 | 现在用的是 |
| --- | --- | --- |
| 内框 | 3020 × 2000 mm | 图纸 |
| 墙到最近货架的净空 | 每架前缘到墙 | 用于核 `inflation_radius 0.30` |
| 锥桶位置 | 若比赛时还在，量中心 x/y 与直径 | 不在模型里 |
| **START 码牌位置 + 高度** | 牌面中心 x/y（同上一套量法）、地到牌心高 | 仿真 (2.30, 1.00)、高 0.15 m（`sim_harness.py` 的 `START_PLATE`） |
| **END 码牌位置 + 高度** | 同上；在墙上还是立在地上要写清 | 仿真 (0.10, 1.00)、高 0.15 m（`END_PLATE`） |

> START / END 两块牌是主办方的，不归我们布置。它们决定两件事：
> **任务从哪一刻开始计时**（读到 START 才动）与 **最后停在哪能看到 END**
> （`end_scan_standoff = 0.50` 让车停在目的地 +x 侧 0.50 m）。牌位若与仿真差 0.3 m 以上，
> 把 `game_params.yaml` 的 `destination_x/y` 与 `sim_harness.py` 的两个常量一起改。

## 填完自检

```bash
python3 pi_stack/tools/make_game_params.py          # 应打印 layout OK
python3 pi_stack/tests/test_config_contract.py      # ok
python3 pi_stack/tests/test_field_layout.py         # rack layout OK
python3 pi_stack/tests/test_game_manager_sim.py     # SUMMARY: 8/8
python3 pi_stack/tools/preflight.py                 # 9 checks: 0 failed
```
