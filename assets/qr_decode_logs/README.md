# 二维码识别日志截图（不是码牌照片）

这里放的是**第一轮、第二轮比赛现场跑 `qr_scanner` 时的终端截图**，用来回溯"那一轮当时认出了什么、
多久认出来的"。它们不是二维码图案本身，不能拿来当识别测试的输入。

| 目录 | 张数 | 内容 |
| --- | --- | --- |
| `first_round/` | 5 | `RACKA`..`RACKD`、`START`，当时的编号格式是 `RACKA_BG82` 这一类（4 位字母+2 位数字） |
| `second_round/` | 6 | `rackA`..`rackD`、`start`、`end`，编号已改成 6 位内容码，例如 `RACKA_4X6M` |

## 两个可以直接看出来的事实

1. **同一张牌要连拍好几帧才认出来**：截图里大量 `未识别到二维码或图片中无二维码`，
   中间夹一两帧 `二维码扫描结果：RACKA_BG82`。这对应节点里的 5 Hz 解码节流与
   `rack_scan_timeout 15 s` 的重试窗口，也解释了为什么找牌阶段要横移扫视。
2. **编号格式换过一次**：第一轮是 `RACKx_BGxx`，第二轮起是 `RACKx_XXXX`。现在的
   `pi_stack/src/qr_scanner/qr_scanner/decoder.py` 只按"首字符 + 长度"宽松解析，
   两种都能读；但写报告时不要把两种格式混着引用。

## 想要真正的码牌图

用仓库里的工具现场生成，而不是从这里截图：

```bash
ros2 run qr_scanner qr_node            # 终端 1
python3 pi_stack/tools/publish_fake_qr.py --text RACKA_4X6M --plate-px 60 --offset-px -30   # 终端 2
```

`publish_fake_qr.py --help` 可以改码宽、码牌边长、横向偏移；它合成的是标准 QR（4x6 模块矩阵），
与课程发的牌同构，适合写进报告当插图。
