# 带载余量（carry pad）：0.02 → 0.05 之后到底变了什么

一句话：**把 `pad` 从 0.02 提到 0.05 并没有让托板离货架更远，真正决定那 4.4 cm 的是图节点生长量。**
所以这次改的是两处 —— `CARRY_PAD = 0.05` 和 `NODE_MARGIN = 0.005`，缺一个都不成立。

## 1. 现场那个 4.4 cm 是什么

`audit_plate_gap.py` 对 run11 日志复算：带载时托板（0.15 × 0.36，比货架的 0.14 × 0.35 每边大 5 mm）
离货架最近 **+0.044 m @ rack C**，`chassis` 唯一一次重叠就发生在 `DOCK_RACK`（设计行为，哨兵值）。

它是**图几何**，不是跟踪误差：路线穿过的是"货架角点 + 5 cm 生长"的节点，托板每边比货架大 5 mm，
所以量出来正好是 0.05 − 0.005 = 0.045 m。旧 `plan_route` 的节点生长写死成 `hx + 0.05`，
`pad` 只决定"这条边允不允许走"，不改路线形状 —— 于是 pad 提到 0.05，画面还是 4.5 cm。

## 2. 改了什么

| 位置 | 改动 |
| --- | --- |
| `pi_stack/src/game_manager/game_manager/motion.py` | 新增 `CARRY_PAD = 0.05`、`NODE_MARGIN = 0.005`；`plan_route(..., pad=CARRY_PAD)`；节点生长 `hx + pad + NODE_MARGIN` |
| `pi_stack/src/game_manager/game_manager/game_manager_node.py` | `pad=CARRY_PAD if carrying else 0.06`（原 `0.02 if carrying else 0.06`） |
| `pi_stack/tests/sim_harness.py` | `PATH_PAD = 0.05` / `PATH_PAD_EMPTY = 0.06`；`_blocked` 补上墙检查；带载时把托板上的货架从障碍里剔除；节点生长按载重箱 + `pad + NODE_MARGIN` |
| `pi_stack/routes/abcd.json` | 用新参数重录的 8 段路线（10.49 m、126.7 s） |

`sim_harness` 那三处是同步问题，不修就测不出真相：

* **墙**：sim 的 `_blocked` 从来不检查场地边界（`motion.plan_route` 一直检查）。pad 0.02 时没人踩到，
  提到 0.05 后唯一不穿货架的绕行路线跑到 y = 1.94，载荷角点从 y = 2.00 的墙里穿出 1 mm —— 真机会拒绝的路线，仿真会走。
* **托板上的货架**：`self.racks` 带载时仍含跟随托板的那个架子，等于让它挡住自己的退出口。
  真机 `_racks_for_route()` 会把它排除，仿真也必须排除，否则 pad 一过 0.03 就假报无解。
* **节点生长**：带载时用空载车体足迹生长，节点会落在载荷自身禁行带内 4 cm 处。

## 3. 改完的数字（seed 1，A→slot1 B→slot2 C→slot4 D→slot3，与 run11 一致）

| pad | 结果 | 用时 | 碰撞 | 带载板-架最小间隙 |
| --- | --- | --- | --- | --- |
| 0.02（改前） | 4/4 | 124.8 s | 0 / 0 | +0.045 m @ C |
| 0.05（改后） | 4/4 | 124.8 s | 0 / 0 | **+0.050 m @ C** |
| 0.06 | 4/4 | 127.8 s | 0 / 0 | +0.060 m |

`tests/test_game_manager_sim.py` 8/8 scenarios、`tests/test_mission_mc.py` 26/26 checks 通过
（σ 30 / 60 / 100 mm 的摆位扰动都是 3/3 全 4 架送达，124–129 s）。

## 4. 0.05 就是这块场地的天花板

`B → slot2` 必须从 C、D 两条禁行带之间穿过。货架半宽 0.175 + pad，两条带在 pad ≈ 0.06 处相接，
所以 0.06 是可行上界（二分最大可行值 0.0598）。想要更宽只能换槽位：

* 搬 B → slot3 staging (0.90, 0.52)：间隙 **+0.091 m**，代价 1.50 m 路程（比 slot2 少 0.29 m，还更近）
* 搬 D → slot2：1.55 m；搬 C → slot3：0.94 m

即"看起来更宽"最省的做法不是继续加 pad（已经顶格），而是把 B 送 slot3。

## 5. 重新测量

```bash
python tools/dump_sim_route.py --order A,B,C,D --out routes/abcd.json   # 重录路线
python tests/test_game_manager_sim.py                                   # 8 个场景
python tests/test_mission_mc.py                                         # 26 项判据
python tools/audit_plate_gap.py <pose.csv> <game_manager.log>           # 真机日志复算间隙
```
