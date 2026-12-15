# -*- coding: utf-8 -*-
"""生成综合实验报告所需框图（PIL，画布宽约 1250px，保证插图后字号可读）"""
import math
import os
from PIL import Image, ImageDraw, ImageFont

OUT = os.path.dirname(os.path.abspath(__file__))
FONT = "C:/Windows/Fonts/simhei.ttf"


def F(sz):
    return ImageFont.truetype(FONT, sz)


class Canvas:
    def __init__(self, w, h):
        self.img = Image.new("RGB", (w, h), "white")
        self.d = ImageDraw.Draw(self.img)

    def box(self, cx, cy, lines, fs=21, fill="#EAF2FB", outline="#2F5597", pad=22, minw=0):
        if isinstance(lines, str):
            lines = lines.split("\n")
        f = F(fs)
        lh = int(fs * 1.5)
        tw = max(self.d.textlength(s, font=f) for s in lines)
        w = max(tw + pad * 2, minw)
        h = lh * len(lines) + pad
        b = [cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2]
        self.d.rounded_rectangle(b, radius=10, fill=fill, outline=outline, width=2)
        total = lh * len(lines)
        for i, s in enumerate(lines):
            sy = cy - total / 2 + i * lh + (lh - fs) / 2
            sx = cx - self.d.textlength(s, font=f) / 2
            self.d.text((sx, sy), s, font=f, fill="#111111")
        return b

    def arrow(self, p0, p1, color="#2F5597", width=3, head=10, double=False):
        self.d.line([p0, p1], fill=color, width=width)
        ang = math.atan2(p1[1] - p0[1], p1[0] - p0[0])
        ends = [(p1, ang)] + ([(p0, ang + math.pi)] if double else [])
        for (x, y), a in ends:
            self.d.polygon([(x, y),
                            (x - head * math.cos(a - 0.42), y - head * math.sin(a - 0.42)),
                            (x - head * math.cos(a + 0.42), y - head * math.sin(a + 0.42))], fill=color)

    def path(self, pts, color="#2F5597", width=3):
        for i in range(len(pts) - 2):
            self.d.line([pts[i], pts[i + 1]], fill=color, width=width)
        self.arrow(pts[-2], pts[-1], color=color, width=width)

    def text(self, xy, s, fs=18, color="#C00000", anchor="la"):
        if isinstance(s, (list, tuple)):
            s = "\n".join(s)
        self.d.multiline_text(xy, s, font=F(fs), fill=color, anchor=anchor, spacing=6)

    def save(self, name):
        self.img.save(os.path.join(OUT, name))


# ------------------------------------------------- 图1 总体方案
def fig1():
    c = Canvas(1280, 920)
    rc = c.box(175, 105, "遥控器 + SBUS 接收机\n（2.4 GHz）", 20)
    bat = c.box(175, 340, "锂电池 1S\n（3.7－4.2 V）", 20, fill="#FFF2E0", outline="#C55A11")
    div = c.box(175, 560, "分压电路 2:1\n（100 k + 100 k）", 20, fill="#FFF2E0", outline="#C55A11")
    esp = c.box(620, 370, ["ESP32 飞控主控", "双核 LX6 @160 MHz", "",
                           "controlTask 1 kHz", "姿态估计 + 串级 PID", "四路 PWM 混控"], 20,
                fill="#E2EFDA", outline="#375623")
    mpu = c.box(1105, 290, "IMU\n陀螺 + 加速度计", 20, fill="#FBE5F0", outline="#A6336B")
    web = c.box(1105, 105, "手机 / PC 浏览器\n（WiFi 网页遥控）", 20)
    drv = c.box(620, 590, "E1 Mini 载板\n4 路 MOSFET 电机驱动", 20, fill="#FFF2E0", outline="#C55A11")
    mot = c.box(620, 760, "4 × 8520 空心杯电机\nX 型四轴机架", 20, fill="#FFF2E0", outline="#C55A11")

    c.path([(rc[2], 105), (400, 105), (400, 290), (esp[0], 290)])
    c.text((410, 78), "SBUS 100 kbaud 8E2", 17)
    c.arrow((bat[2], 340), (esp[0], 340))
    c.text((272, 312), "5 V / 3.3 V", 17)
    c.path([(div[2], 560), (400, 560), (400, 450), (esp[0], 450)])
    c.text((410, 532), "ADC1_CH0", 17)
    c.path([(web[0], 105), (620, 105), (620, esp[1])])
    c.text((660, 78), "WiFi / HTTP", 17)
    c.arrow((mpu[0], 290), (esp[2], 290), double=True)
    c.text((790, 262), "SPI 10 MHz", 17)
    c.arrow((620, esp[3]), (620, drv[1]))
    c.text((632, 500), "4 路 PWM 25 kHz", 17)
    c.arrow((620, drv[3]), (620, mot[1]))
    c.text((40, 870), "注：遥控接收机由机上 5 V 供电；两路遥控同时在线时以物理遥控为主控。", 16, "#7F7F7F")
    c.save("fig1_overall.png")


# ------------------------------------------------- 图2 硬件框图
def fig2():
    c = Canvas(1300, 830)
    bat = c.box(150, 400, "电池 1S\n3.7－4.2 V", 19, fill="#FFF2E0", outline="#C55A11")
    div = c.box(390, 200, ["分压电路 2:1", "100 k + 100 k"], 18, fill="#FFF2E0", outline="#C55A11")
    ldo = c.box(390, 580, ["ME6118A33PG", "3.3 V LDO"], 18, fill="#FFF2E0", outline="#C55A11")
    esp = c.box(720, 400, ["ESP32 模组", "E1 Mini V1.3Y", "", "双核 160 MHz", "4 MB Flash"], 19,
                fill="#E2EFDA", outline="#375623")
    mpu = c.box(1150, 160, ["IMU", "SCK18 MISO19", "MOSI23  CS5"], 17, fill="#FBE5F0", outline="#A6336B")
    sbus = c.box(1150, 340, ["SBUS 接收机", "UART2 RX=GPIO4"], 17)
    led = c.box(1150, 510, ["LED 指示", "GPIO2"], 17)

    c.arrow((bat[2], 365), (div[0], 200))
    c.arrow((bat[2], 435), (ldo[0], 580))
    c.arrow((div[2], 200), (esp[0], esp[1] + 40))
    c.text((500, 172), "ADC1_CH0", 16)
    c.arrow((ldo[2], 580), (esp[0], esp[3] - 40))
    c.text((500, 552), "3.3 V", 16)
    c.arrow((esp[2], 300), (mpu[0], 175), double=True)
    c.text((930, 215), "SPI", 16)
    c.arrow((esp[2], 400), (sbus[0], 355), double=True)
    c.text((950, 372), "UART2", 16)
    c.arrow((esp[2], 480), (led[0], 505))
    c.text((950, 512), "GPIO2", 16)

    xs = [440, 640, 840, 1040]
    c.path([(720, esp[3]), (720, 640), (xs[0], 640)])
    c.d.line([(xs[0], 640), (xs[3], 640)], fill="#2F5597", width=3)
    for i, x in enumerate(xs):
        mb = c.box(x, 730, [f"电机 M{i}", "MOSFET"], 18, fill="#FFF2E0", outline="#C55A11")
        c.arrow((x, 640), (x, mb[1]))
    c.text((110, 668), "PWM：GPIO12 / 13 / 15 / 14", 16)
    c.text((35, 40), "注：GPIO12（MTDI）、GPIO15（MTDO）、GPIO2 为 strapping 引脚，上电电平影响启动与烧录。",
           16, "#7F7F7F")
    c.save("fig2_hardware.png")


# ------------------------------------------------- 图3 软件流程
def fig3():
    c = Canvas(1100, 1280)
    cx = 420
    ys = [40, 140, 240, 350, 470, 580, 710, 810, 910, 1010, 1110]
    bs = []
    bs.append(c.box(cx, ys[0], "上电复位  →  app_main()", 21))
    bs.append(c.box(cx, ys[1], "nvs_flash_init()  参数分区初始化", 21))
    bs.append(c.box(cx, ys[2], "initConsoleUART()  UART0 115200 8N1", 21))
    bs.append(c.box(cx, ys[3], ["setup()：参数 → LED → 电机 → WiFi → IMU → 遥控",
                                "（顺序固定；IMU 失败则禁止解锁）"], 20,
                    fill="#E2EFDA", outline="#375623"))
    bs.append(c.box(cx, ys[4], "freertos_demo()  创建 start_task", 21, fill="#E2EFDA", outline="#375623"))
    bs.append(c.box(cx, ys[5], ["start_task 创建 control / comm /",
                                "housekeeping 三任务后删除自身"], 20, fill="#E2EFDA", outline="#375623"))
    bs.append(c.box(cx, ys[6], "readIMU()  读取 IMU，去零偏", 21))
    bs.append(c.box(cx, ys[7], "step()  推进时间基准 t / dt", 21))
    bs.append(c.box(cx, ys[8], "estimate()  姿态四元数与垂直速度", 21))
    bs.append(c.box(cx, ys[9], ["control()  模式解析 → 失控保护",
                                "→ 姿态环 → 角速率环 → 混控"], 20, fill="#FBE5F0", outline="#A6336B"))
    bs.append(c.box(cx, ys[10], "sendMotors()  四路占空比下发", 21))

    for i in range(10):
        c.arrow((cx, bs[i][3]), (cx, bs[i + 1][1]))
    c.path([(bs[10][2], ys[10]), (890, ys[10]), (890, ys[6]), (bs[6][2], ys[6])])
    c.text((905, 880), ["vTaskDelayUntil", "1 ms / 1 kHz"], 18, "#375623")
    c.save("fig3_flow.png")


# ------------------------------------------------- 图4 分层架构
def fig4():
    c = Canvas(1280, 900)
    layers = [
        ("User 层", "main.cpp：全局量、app_main()、setup()", "#E2EFDA", "#375623"),
        ("application 应用层", "control / estimate / motors / safety / parameters", "#EAF2FB", "#2F5597"),
        ("Drivers 驱动层", "imu（MPU9250/6500 兼容驱动）/ rc / battery", "#EAF2FB", "#2F5597"),
        ("Bsp 板级支持层", "board_config / wifi / web_rc", "#EAF2FB", "#2F5597"),
        ("Middlewares 中间件层", "pid / lpf / quaternion / vector / cli / log / mavlink", "#FFF2E0", "#C55A11"),
    ]
    yy = 85
    for title, content, fl, ol in layers:
        c.box(390, yy, [title, content], 18, fill=fl, outline=ol, minw=700)
        yy += 155
    for y in (155, 310, 465, 620):
        c.arrow((390, y), (390, y + 45))
    c.text((40, 862), "单向依赖：上层可调用下层，下层不感知上层；各层经 EXTRA_COMPONENT_DIRS 注册为组件。",
           16, "#375623")

    c.text((990, 42), "FreeRTOS 任务划分", 19, "#A6336B", anchor="ma")
    c.box(990, 130, ["controlTask", "优先级 10 · 核 1", "栈 8 KB · 1 kHz"], 17, fill="#FBE5F0", outline="#A6336B")
    c.box(990, 275, ["commTask", "优先级 5 · 核 0", "栈 8 KB · 1 kHz 轮询"], 17, fill="#FBE5F0", outline="#A6336B")
    c.box(990, 420, ["housekeepingTask", "优先级 2 · 核 0", "栈 4 KB · 200 Hz"], 17, fill="#FBE5F0", outline="#A6336B")
    c.box(990, 590, ["targetMutex 互斥量", "controlPaused 暂停控制环"], 16, fill="#F2F2F2", outline="#7F7F7F")
    c.save("fig4_arch.png")


# ------------------------------------------------- 图5 串级 PID
def fig5():
    c = Canvas(1300, 540)

    # 主链各框从左到右顺序排布，框间留 gap，保证误差标注能落在对应箭头正上方
    def seq(x, lines, fs, **kw):
        if isinstance(lines, str):
            lines = lines.split("\n")
        f = F(fs)
        tw = max(c.d.textlength(s, font=f) for s in lines)
        w = tw + 44
        return c.box(x + w / 2, 260, lines, fs, **kw), x + w

    gap = 60
    x = 20
    joy, x = seq(x, "遥控杆量\n[-1,1]", 18); x += gap
    tgt, x = seq(x, ["姿态目标", "四元数", "倾角 ≤ 30°"], 18); x += gap
    att, x = seq(x, ["姿态环 PID", "外环 P = 6.0"], 18, fill="#FFF2E0", outline="#C55A11"); x += gap
    rat, x = seq(x, ["角速率环", "P=0.06 I=0.1", "D 经低通"], 17, fill="#FFF2E0", outline="#C55A11"); x += gap
    mix, x = seq(x, ["X 型混控", "饱和 / 差动限幅"], 17, fill="#E2EFDA", outline="#375623"); x += gap
    pwm, x = seq(x, ["四路 PWM", "25 kHz"], 17, fill="#E2EFDA", outline="#375623")

    for a, b in [(joy, tgt), (tgt, att), (att, rat), (rat, mix), (mix, pwm)]:
        c.arrow((a[2], 260), (b[0], 260))

    # 姿态误差 = 姿态目标 − 姿态反馈，标在「姿态目标 → 姿态环 PID」箭头上方
    c.text(((tgt[2] + att[0]) / 2, 150), ["姿态误差", "目标 - 反馈"], 17, "#C00000", anchor="ma")
    # 速率误差 = ratesTarget − rates，标在「姿态环 PID → 角速率环」箭头上方
    c.text(((att[2] + rat[0]) / 2, 150), ["速率误差", "ratesTarget - rates"], 17, "#C00000", anchor="ma")

    rat_cx, tgt_cx = (rat[0] + rat[2]) / 2, (tgt[0] + tgt[2]) / 2
    pwm_cx = (pwm[0] + pwm[2]) / 2
    sen = c.box(rat_cx, 450, ["IMU 陀螺 + 加速度计", "互补滤波 → attitude / rates"], 17,
                fill="#FBE5F0", outline="#A6336B")
    xo = rat_cx + 165
    c.path([(pwm_cx, pwm[3]), (pwm_cx, 370), (xo, 370), (xo, sen[1])])
    c.text((xo + 30, 342), "机体真实运动", 16, "#375623")
    c.arrow((rat_cx, sen[1]), (rat_cx, rat[3]))
    c.text((rat_cx + 12, 350), "角速率反馈", 16, "#375623")
    c.path([(sen[0], 450), (tgt_cx, 450), (tgt_cx, tgt[3])])
    c.text((tgt_cx + 55, 468), "姿态反馈", 16, "#375623")
    c.save("fig5_cascade.png")


# ------------------------------------------------- 图6 姿态解算
def fig6():
    c = Canvas(960, 600)
    mpu = c.box(85, 240, ["IMU", "SPI 原始读数"], 17, fill="#FBE5F0", outline="#A6336B")
    gyr = c.box(300, 120, ["陀螺通道", "gyro - 零偏 - 微调"], 17)
    acc = c.box(300, 370, ["加速度通道", "acc - 零偏 × 比例"], 17)
    lpf = c.box(565, 120, "一阶低通 α = 0.2", 17)
    itg = c.box(565, 370, ["四元数增量旋转", "q ← q × Δq(ω·dt)"], 17, fill="#E2EFDA", outline="#375623")
    att = c.box(845, 240, ["姿态四元数", "attitude"], 18, fill="#E2EFDA", outline="#375623")
    cor = c.box(700, 520, ["重力修正（仅抑制慢漂）", "权重 0.0005（飞行）/ 0.003（落地）"], 14,
                fill="#FFF2E0", outline="#C55A11")

    c.arrow((mpu[2], 215), (gyr[0], 135))
    c.arrow((mpu[2], 265), (acc[0], 355))
    c.arrow((gyr[2], 120), (lpf[0], 120))
    c.arrow((565, lpf[3]), (565, itg[1]))
    c.arrow((itg[2], 370), (att[0], 275))
    c.path([(300, acc[3]), (300, 520), (585, 520)])
    c.arrow((760, cor[1]), (830, att[3]))
    c.text((25, 470), ["陀螺积分是姿态解算主体；", "加速度计只做长时间慢漂修正。"], 15, "#7F7F7F")
    c.save("fig6_estimate.png")


if __name__ == "__main__":
    fig1(); fig2(); fig3(); fig4(); fig5(); fig6()
    print("ok")
