"""Fig. 1: three-tier system architecture (column width)."""
import sys
from PIL import Image, ImageDraw, ImageFont

OUT = sys.argv[1]
W, H = 1200, 1240
im = Image.new("RGB", (W, H), "white")
d = ImageDraw.Draw(im)
F = "/usr/share/fonts/truetype/liberation/LiberationSans-"
f_t = ImageFont.truetype(F + "Bold.ttf", 36)
f_b = ImageFont.truetype(F + "Bold.ttf", 27)
f_r = ImageFont.truetype(F + "Regular.ttf", 27)
f_s = ImageFont.truetype(F + "Regular.ttf", 25)


def tier(y0, y1, title, sub, fill, edge):
    d.rounded_rectangle((20, y0, W - 20, y1), 18, fill=fill, outline=edge, width=4)
    d.text((44, y0 + 14), title, font=f_t, fill=edge)
    d.text((W - 44, y0 + 22), sub, font=f_s, fill="#455a64", anchor="ra")


def node(x0, y0, x1, y1, s, edge):
    d.rounded_rectangle((x0, y0, x1, y1), 10, fill="white", outline=edge, width=3)
    lines = s.split("|")
    cy = (y0 + y1) / 2 - (len(lines) - 1) * 16
    for i, t in enumerate(lines):
        d.text(((x0 + x1) / 2, cy + 32 * i), t, font=f_r if i else f_b, fill="#102027", anchor="mm")


def arrow(a, b, col="#37474f", w=4):
    import math
    d.line((a, b), fill=col, width=w)
    ang = math.atan2(b[1] - a[1], b[0] - a[0])
    L = 18
    p1 = (b[0] - L * math.cos(ang - 0.45), b[1] - L * math.sin(ang - 0.45))
    p2 = (b[0] - L * math.cos(ang + 0.45), b[1] - L * math.sin(ang + 0.45))
    d.polygon([b, p1, p2], fill=col)


# Laptop
B1, E1 = "#e3f2fd", "#1565c0"
tier(20, 300, "Laptop", "operator side", B1, E1)
node(50, 90, 330, 280, "Microphone|push-to-talk", E1)
node(370, 90, 830, 280, "Vosk speech-to-text|place name → <place>|NumPy intent network|parser + validation", E1)
node(870, 90, 1150, 280, "Web dashboard|map, video, E-STOP|arrow-key mapping", E1)
arrow((330, 185), (370, 185)); arrow((830, 185), (870, 185))

# link 1
arrow((560, 300), (560, 380), "#757575"); arrow((660, 380), (660, 300), "#757575")
d.text((540, 340), "commands (WebSocket)", font=f_s, fill="#455a64", anchor="rm")
d.text((680, 340), "live video, map, status", font=f_s, fill="#455a64", anchor="lm")

# Pi
B2, E2 = "#e8f5e9", "#2e7d32"
tier(380, 880, "Raspberry Pi 4", "ROS 2 Humble", B2, E2)
node(50, 450, 400, 570, "robot_gateway|task manager", E2)
node(440, 450, 790, 570, "Nav2 + AMCL|planner, controller", E2)
node(830, 450, 1150, 570, "slam_toolbox|map building", E2)
node(50, 610, 400, 730, "camera + AprilTag|named places", E2)
node(440, 610, 790, 730, "safety supervisor|latching E-stop", E2)
node(830, 610, 1150, 730, "RPLIDAR, IMU|sensor drivers", E2)
node(440, 760, 790, 860, "stm32_bridge|odometry, commands", E2)
arrow((400, 510), (440, 510)); arrow((615, 570), (615, 610)); arrow((615, 730), (615, 760))
arrow((990, 610), (990, 570)); arrow((830, 510), (790, 510))

# link 2
arrow((560, 880), (560, 960), "#757575"); arrow((660, 960), (660, 880), "#757575")
d.text((540, 920), "wheel commands, reset", font=f_s, fill="#455a64", anchor="rm")
d.text((680, 920), "state 50 Hz, E-stop", font=f_s, fill="#455a64", anchor="lm")
d.text((600, 985), "USB serial, CRC-8 frames", font=f_s, fill="#455a64", anchor="mm") if False else None

# STM32
B3, E3 = "#fff3e0", "#e65100"
tier(960, 1220, "STM32 NUCLEO-F303RE", "hard real time", B3, E3)
node(50, 1030, 590, 1200, "100 Hz control loop|E-stop latch (<1 ms), 300 ms timeout|20 cm forward block, 60 % cap", E3)
node(630, 1030, 1150, 1200, "L298N → 4 motors|1 kHz PWM|ultrasonic, speed sensors", E3)
arrow((590, 1115), (630, 1115))
im.save(OUT, dpi=(300, 300))
print("saved", OUT)
