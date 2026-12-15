# -*- coding: utf-8 -*-
"""
生成「图1 系统功能模块划分图」（中期检查用）

用途：把系统按功能划分为六个模块，画成一张框图，供中期检查与论文第3章使用。
画法沿用 draw_figs.py 的 Canvas（PIL + 黑体），保证与图2~图6 风格一致。

输出：fig_modules_division.png（与本脚本同目录）

六个模块（与中期检查正文一致）：
  1 传感器采集与滤波模块   2 姿态估计模块   3 串级PID控制模块
  4 混控与安全保护模块     5 通信与调试模块 6 参数存储模块
模块1—4 构成 1 kHz 控制主链，模块5、模块6 为支撑模块。
"""
import os

from draw_figs import Canvas

OUT = os.path.dirname(os.path.abspath(__file__))
FILE_NAME = "fig_modules_division.png"

# 配色：与 draw_figs.py 保持一致
BLUE = ("#EAF2FB", "#2F5597")     # 主链模块
GREEN = ("#E2EFDA", "#375623")    # 输出 / 执行器
PINK = ("#FBE5F0", "#A6336B")     # 外部输入
ORANGE = ("#FFF2E0", "#C55A11")   # 支撑模块
RED = "#C00000"                   # 标注文字


def draw():
    # 画布 1400×760，五个主链框等宽排布
    c = Canvas(1400, 760)
    W = 215          # 主链框宽度
    GAP = 45         # 框间距
    X0 = 72          # 左边距
    Y_MAIN = 330     # 主链所在行
    Y_IN = 120       # 输入所在行
    Y_BUS = 450      # 支撑总线
    Y_SUP = 570      # 支撑模块所在行

    def cx(i):
        """第 i 个主链框的中心横坐标（i 从 0 开始）"""
        return X0 + W / 2 + i * (W + GAP)

    # ---------------- 主链：模块1—4 + 输出 ----------------
    m1 = c.box(cx(0), Y_MAIN, ["传感器采集与滤波模块", "IMU SPI 读取", "四级滤波链 · 零偏门控"],
               16, fill=BLUE[0], outline=BLUE[1], minw=W)
    m2 = c.box(cx(1), Y_MAIN, ["姿态估计模块", "四元数增量旋转", "重力修正 · 垂直速度"],
               16, fill=BLUE[0], outline=BLUE[1], minw=W)
    m3 = c.box(cx(2), Y_MAIN, ["串级PID控制模块", "姿态外环 P", "角速率内环 PID"],
               16, fill=BLUE[0], outline=BLUE[1], minw=W)
    m4 = c.box(cx(3), Y_MAIN, ["混控与安全保护模块", "X 型混控 · 差动限幅", "失控保护 · 飞行模式"],
               16, fill=BLUE[0], outline=BLUE[1], minw=W)
    out = c.box(cx(4), Y_MAIN, ["四路电机", "PWM 25 kHz", "GPIO12 / 13 / 15 / 14"],
                16, fill=GREEN[0], outline=GREEN[1], minw=W)

    # 主链数据流箭头
    for a, b in [(m1, m2), (m2, m3), (m3, m4), (m4, out)]:
        c.arrow((a[2], Y_MAIN), (b[0], Y_MAIN))

    # ---------------- 外部输入 ----------------
    imu = c.box(cx(0), Y_IN, ["IMU 惯性测量单元", "陀螺 + 加速度计"], 16,
                fill=PINK[0], outline=PINK[1], minw=W)
    rc = c.box(cx(2), Y_IN, ["遥控器 + SBUS 接收机", "姿态目标 / 油门 / 模式"], 16,
               fill=PINK[0], outline=PINK[1], minw=W)
    c.arrow((cx(0), imu[3]), (cx(0), m1[1]))
    c.text((cx(0) + 12, Y_IN + 78), "SPI 10 MHz", 15)
    c.arrow((cx(2), rc[3]), (cx(2), m3[1]))
    c.text((cx(2) + 12, Y_IN + 78), "SBUS GPIO4", 15)

    # ---------------- 支撑模块：通信与调试、参数存储 ----------------
    # 总线：把模块1—4 的底部连到一条横线，再由两个支撑模块接入
    # 横线右端要延伸到参数存储模块的接入点（x=1020），否则那根箭头会悬空
    X_SUP5, X_SUP6 = 400, 1020
    c.d.line([(cx(0), Y_BUS), (X_SUP6, Y_BUS)], fill="#2F5597", width=3)
    for i in range(4):
        c.arrow((cx(i), Y_BUS), (cx(i), [m1, m2, m3, m4][i][3]))

    sup5 = c.box(X_SUP5, Y_SUP, ["通信与调试模块",
                                 "MAVLink 遥测 · 串口 CLI",
                                 "WiFi 网页遥控 · 日志导出"], 16,
                 fill=ORANGE[0], outline=ORANGE[1], minw=640)
    sup6 = c.box(X_SUP6, Y_SUP, ["参数存储模块",
                                 "NVS 参数读写 · 在线整定",
                                 "掉电保存"], 16,
                 fill=ORANGE[0], outline=ORANGE[1], minw=520)
    c.arrow((X_SUP5, sup5[1]), (X_SUP5, Y_BUS))
    c.arrow((X_SUP6, sup6[1]), (X_SUP6, Y_BUS))
    c.text((560, Y_BUS + 14), "参数下发 / 遥测与日志回传", 15, RED)

    # ---------------- 底部说明 ----------------
    c.text((40, 680), ["注：模块1—4 构成 1 kHz 控制主链，按 传感器 → 姿态 → 控制 → 混控 顺序单向流动；",
                       "模块5、模块6 为支撑模块，不参与控制解算，参数写入 Flash 等慢操作放在后台任务。"],
           16, "#7F7F7F")
    c.save(FILE_NAME)
    print(os.path.join(OUT, FILE_NAME))


if __name__ == "__main__":
    draw()
