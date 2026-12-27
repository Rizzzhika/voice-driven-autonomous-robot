"""Fig. 2: circuit / wiring diagram (pins from stm32_firmware config.h, motor.c and README section 2)."""
import sys
from PIL import Image, ImageDraw, ImageFont

OUT = sys.argv[1]
W, H = 2400, 1500
im = Image.new("RGB", (W, H), "white")
d = ImageDraw.Draw(im)
F = "/usr/share/fonts/truetype/liberation/LiberationSans-"
f_t = ImageFont.truetype(F + "Bold.ttf", 36)
f_b = ImageFont.truetype(F + "Bold.ttf", 28)
f_r = ImageFont.truetype(F + "Regular.ttf", 27)
f_s = ImageFont.truetype(F + "Regular.ttf", 28)

C = dict(pwr="#c62828", gnd="#222222", sig="#1565c0", pwm="#e65100", usb="#6a1b9a", i2c="#2e7d32", wifi="#757575")
BOX = "#f3f6fa"


def box(x0, y0, x1, y1, title, sub=None, fill=BOX):
    d.rounded_rectangle((x0, y0, x1, y1), 14, fill=fill, outline="#37474f", width=4)
    d.text(((x0 + x1) / 2, y0 + 12), title, font=f_t, fill="#102027", anchor="ma")
    if sub:
        for i, s in enumerate(sub if isinstance(sub, list) else [sub]):
            d.text(((x0 + x1) / 2, y0 + 56 + 32 * i), s, font=f_s, fill="#37474f", anchor="ma")


def wire(pts, col, w=5, dash=False):
    for a, b in zip(pts, pts[1:]):
        if dash:
            import math
            L = math.dist(a, b); n = int(L // 22)
            for k in range(0, n, 2):
                p = (a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n)
                q = (a[0] + (b[0] - a[0]) * (k + 1) / n, a[1] + (b[1] - a[1]) * (k + 1) / n)
                d.line((p, q), fill=col, width=w)
        else:
            d.line((a, b), fill=col, width=w)
    for p in (pts[0], pts[-1]):
        d.ellipse((p[0] - 7, p[1] - 7, p[0] + 7, p[1] + 7), fill=col)


def lab(x, y, s, col="#102027", font=None, anchor="ls"):
    font = font or f_r
    bb = d.textbbox((x, y), s, font=font, anchor=anchor)
    d.rectangle((bb[0] - 4, bb[1] - 2, bb[2] + 4, bb[3] + 2), fill="white")
    d.text((x, y), s, font=font, fill=col, anchor=anchor)


# ---------------- Laptop, power bank, Raspberry Pi ----------------
box(40, 30, 480, 170, "Laptop", ["Dashboard, voice (Vosk + NN)"])
box(40, 330, 520, 1020, "Raspberry Pi 4", ["ROS 2 Humble, SLAM, Nav2"])
box(40, 1250, 480, 1390, "USB power bank", ["5 V, 3 A"])
wire([(260, 170), (260, 330)], C["wifi"], dash=True)
lab(280, 262, "Wi-Fi (WebSocket, video)", C["wifi"], f_s)
wire([(260, 1250), (260, 1020)], C["pwr"])
lab(280, 1150, "USB-C 5 V", C["pwr"], f_s)

# Pi side ports (right edge)
pi_ports = {
    "lidar": (520, 450, "USB"),
    "cam": (520, 560, "CSI"),
    "p1": (520, 730, "pin 1  3.3 V"),
    "p7": (520, 775, "pin 7  SDA"),
    "p29": (520, 820, "pin 29 SCL"),
    "p9": (520, 865, "pin 9  GND"),
    "nuc": (520, 975, "USB"),
}
for k, (x, y, s) in pi_ports.items():
    d.text((x - 16, y), s, font=f_s, fill="#37474f", anchor="rm")

# Pi peripherals
box(640, 395, 960, 505, "RPLIDAR A2M12", None)
d.text((800, 470), "via USB adapter", font=f_s, fill="#37474f", anchor="mm")
wire([(520, 450), (640, 450)], C["usb"])
box(640, 525, 960, 600, "Pi Camera v1", None)
wire([(520, 560), (640, 560)], C["usb"])
box(640, 612, 1000, 900, "MPU-6050 IMU", ["GY-521, I2C bus 3, 0x68"])
for (k, col), yy in zip((("p1", C["pwr"]), ("p7", C["i2c"]), ("p29", C["i2c"]), ("p9", C["gnd"])), (730, 775, 820, 865)):
    wire([(520, yy), (640, yy)], col)
for s, yy in zip(("VCC", "SDA", "SCL", "GND"), (730, 775, 820, 865)):
    d.text((652, yy), s, font=f_s, fill="#37474f", anchor="lm")

# ---------------- NUCLEO ----------------
NX0, NY0, NX1, NY1 = 1120, 150, 1560, 1450
box(NX0, NY0, NX1, NY1, "STM32 NUCLEO-F303RE", ["firmware 1.5, 100 Hz loop"], fill="#e8f1fb")
d.text(((NX0 + NX1) / 2, NY0 + 100), "Blue button B1 (PC13) = E-stop", font=f_s, fill="#1565c0", anchor="ma")
# USB from Pi
wire([(520, 975), (1040, 975), (1040, 300), (NX0, 300)], C["usb"])
d.text((NX0 + 14, 300), "USB (ST-LINK)", font=f_s, fill=C["usb"], anchor="lm")
lab(560, 960, "USB serial 115200 baud, CRC-8", C["usb"], f_s, "ls")

# left-edge pins: sensors
left = [  # y, pin text, peripheral key, colour
    (1060, "5 V  CN7-18", "us_v", C["pwr"]),
    (1100, "PB7  CN7-21", "us_t", C["sig"]),
    (1140, "PB6  CN10-17", "us_e", C["sig"]),
    (1180, "GND  CN10-20", "us_g", C["gnd"]),
]
for y, s, _, _ in left:
    d.text((NX0 + 14, y), s, font=f_s, fill="#102027", anchor="lm")
box(640, 1010, 960, 1230, "HC-SR04", None)
d.text((660, 1110), "ultrasonic,", font=f_s, fill="#37474f", anchor="lm")
d.text((660, 1145), "front", font=f_s, fill="#37474f", anchor="lm")
for (y, _, _, col), s, yy in zip(left, ("VCC", "Trig", "Echo", "GND"), (1060, 1100, 1140, 1180)):
    wire([(960, yy), (NX0, y)], col)
    d.text((948, yy), s, font=f_s, fill="#37474f", anchor="rm")

sp = [(1318, "3.3 V CN7-16", C["pwr"]), (1352, "PA0  CN7-28", C["sig"]),
      (1386, "PA6  CN10-13", C["sig"]), (1420, "GND  CN7-19/22", C["gnd"])]
for y, s, _ in sp:
    d.text((NX0 + 14, y), s, font=f_s, fill="#102027", anchor="lm")
box(640, 1250, 960, 1450, "Speed sensors", None)
d.text((660, 1352), "2 slotted", font=f_s, fill="#37474f", anchor="lm")
d.text((660, 1386), "optical", font=f_s, fill="#37474f", anchor="lm")
for (y, _, col), s in zip(sp, ("VCC", "D0 L", "D0 R", "GND")):
    wire([(960, y), (NX0, y)], col)
    d.text((948, y), s, font=f_s, fill="#37474f", anchor="rm")

# E-stop on top-left of nucleo
es = [(420, "PC10 CN7-1", C["sig"]), (460, "GND  CN7-8", C["gnd"])]
for y, s, _ in es:
    d.text((NX0 + 14, y), s, font=f_s, fill="#102027", anchor="lm")
box(640, 60, 960, 220, "Red E-stop", ["push button (N.O.)"])
wire([(960, 120), (1000, 120), (1000, 420), (NX0, 420)], C["sig"])
wire([(960, 180), (980, 180), (980, 460), (NX0, 460)], C["gnd"])

# right-edge pins: L298N
LX0, LY0, LX1, LY1 = 1720, 300, 2000, 900
right = [(380, "CN10-23  PA8", "ENA (PWM 1 kHz)", C["pwm"]),
         (440, "CN7-34   PB0", "IN1", C["sig"]),
         (500, "CN10-24  PB1", "IN2", C["sig"]),
         (560, "CN7-38   PC0", "IN3", C["sig"]),
         (620, "CN7-36   PC1", "IN4", C["sig"]),
         (680, "CN10-21  PA9", "ENB (PWM 1 kHz)", C["pwm"]),
         (760, "CN7-20   GND", "GND", C["gnd"])]
box(LX0, LY0 - 80, LX1, 960, "L298N", None, fill="#fff4e5")
d.text(((LX0 + LX1) / 2, LY0 + 4), "ENA/ENB jumpers off", font=ImageFont.truetype(F + "Regular.ttf", 25), fill="#e65100", anchor="ma")
for y, s, t, col in right:
    d.text((NX1 - 14, y), s, font=f_s, fill="#102027", anchor="rm")
    wire([(NX1, y), (LX0, y)], col)
    d.text((LX0 + 12, y), t.split(" ")[0], font=f_s, fill="#37474f", anchor="lm")
d.text(((LX0 + LX1) / 2, LY0 - 26), "dual H-bridge", font=f_s, fill="#37474f", anchor="ma")
d.text((1800, 945), "12 V", font=f_s, fill="#37474f", anchor="ms")
d.text((1920, 945), "GND", font=f_s, fill="#37474f", anchor="ms")

# Motors
box(2100, 230, 2370, 470, "Left motors", ["2 TT gear motors", "in parallel"])
box(2100, 560, 2370, 800, "Right motors", ["2 TT gear motors", "in parallel"])
for y in (330, 380):
    wire([(LX1, y), (2100, y)], C["pwr"] if y == 330 else C["gnd"], 4)
for y in (660, 710):
    wire([(LX1, y), (2100, y)], C["pwr"] if y == 660 else C["gnd"], 4)
d.text((LX1 - 10, 355), "OUT1/2", font=f_s, fill="#37474f", anchor="rm")
d.text((LX1 - 10, 685), "OUT3/4", font=f_s, fill="#37474f", anchor="rm")

# Battery
box(1700, 1150, 2370, 1300, "12 V battery", ["4000 mAh, motors only"], fill="#fdecea")
wire([(1800, 960), (1800, 1150)], C["pwr"])
wire([(1920, 960), (1920, 1150)], C["gnd"])
d.text((1810, 1060), "+", font=f_t, fill=C["pwr"], anchor="lm")
d.text((1932, 1060), "−", font=f_t, fill=C["gnd"], anchor="lm")
lab(1640, 745, "shared GND", C["gnd"], f_s, "ms")

# legend
lx, ly = 40, 1470
items = [("Power", C["pwr"]), ("Ground", C["gnd"]), ("Signal", C["sig"]), ("PWM", C["pwm"]),
         ("USB / CSI", C["usb"]), ("I2C", C["i2c"])]
x = 40
for s, col in items:
    d.line((x, ly, x + 50, ly), fill=col, width=6)
    d.text((x + 60, ly), s, font=f_s, fill="#102027", anchor="lm")
    x += 60 + d.textlength(s, font=f_s) + 40
im.save(OUT, dpi=(300, 300))
print("saved", OUT)
