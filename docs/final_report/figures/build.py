"""Build the Group 16 final report as Flat ODT; LibreOffice converts it to .docx and .pdf."""
import base64
import sys
from html import escape
from PIL import Image

R = sys.argv[1]
OUT = sys.argv[2]
FIG = R + "/fig/"


def e(s):
    return escape(s, quote=False)


def rich(s):
    """**bold** and _italic_ inline markup -> spans."""
    out, i = [], 0
    import re
    for m in re.finditer(r"\*\*(.+?)\*\*|__(.+?)__", s):
        out.append(e(s[i:m.start()]))
        if m.group(1) is not None:
            out.append(f'<text:span text:style-name="B">{e(m.group(1))}</text:span>')
        else:
            out.append(f'<text:span text:style-name="I">{e(m.group(2))}</text:span>')
        i = m.end()
    out.append(e(s[i:]))
    return "".join(out)


def P(s, style="Body"):
    return f'<text:p text:style-name="{style}">{rich(s)}</text:p>'


def H(s):
    return f'<text:h text:style-name="H1" text:outline-level="1">{e(s)}</text:h>'


def img(name, width_cm, caption, style="Fig"):
    path = FIG + name
    w, h = Image.open(path).size
    hc = width_cm * h / w
    data = base64.b64encode(open(path, "rb").read()).decode()
    return (f'<text:p text:style-name="{style}"><draw:frame draw:style-name="fr" draw:name="{name}" '
            f'text:anchor-type="as-char" svg:width="{width_cm:.2f}cm" svg:height="{hc:.2f}cm" draw:z-index="0">'
            f'<draw:image><office:binary-data>{data}</office:binary-data></draw:image>'
            f'<svg:desc>{e(caption)}</svg:desc></draw:frame><text:line-break/>'
            f'<text:span text:style-name="CapS">{e(caption)}</text:span></text:p>')


def table(name, widths_cm, rows, caption, head=True, keep=False):
    cols = "".join(f'<table:table-column table:style-name="{name}.c{i}"/>' for i in range(len(widths_cm)))
    auto = "".join(f'<style:style style:name="{name}.c{i}" style:family="table-column">'
                   f'<style:table-column-properties style:column-width="{w}cm"/></style:style>'
                   for i, w in enumerate(widths_cm))
    tw = sum(widths_cm)
    auto += (f'<style:style style:name="{name}" style:family="table"><style:table-properties style:width="{tw}cm" '
             f'table:align="center" fo:margin-top="0.05cm" fo:margin-bottom="0.05cm"' + (' style:may-break-between-rows="false"' if keep else '') + f'/></style:style>')
    body = []
    for r, row in enumerate(rows):
        cells = []
        for c in row:
            st = "TH" if (head and r == 0) else "TD"
            ps = "TabH" if (head and r == 0) else "Tab"
            cells.append(f'<table:table-cell table:style-name="{st}" office:value-type="string">'
                         f'<text:p text:style-name="{ps}">{rich(c)}</text:p></table:table-cell>')
        tag = "table:table-header-rows" if (head and r == 0) else None
        rowx = f'<table:table-row table:style-name="RowK">{"".join(cells)}</table:table-row>'
        body.append(f"<{tag}>{rowx}</{tag}>" if tag else rowx)
    return auto, (P(caption, "TCap") + f'<table:table table:name="{name}" table:style-name="{name}">{cols}{"".join(body)}</table:table>')


AUTO = []
BODY = []


def add_table(*a, **k):
    auto, x = table(*a, **k)
    AUTO.append(auto)
    BODY.append(x)


# ------------------------------------------------------------------ content
BODY.append(P("Voice-Driven Autonomous Inspection Robot", "Title"))
BODY.append(P("Mobile Robotics Project · Final Report · Group 16", "Sub"))
BODY.append(P("Rishika Gupta   ·   Kashish", "Authors"))
BODY.append(P("**Abstract.** We designed and built a small wheeled robot that is meant to drive by itself to named "
              "stations in a laboratory when an operator speaks a command, avoid obstacles on the way, and stream live "
              "video back to a laptop. The work is split across three computers: a laptop for speech and the dashboard, "
              "a Raspberry Pi 4 running ROS 2 Humble for mapping and navigation, and an STM32 NUCLEO-F303RE for motor "
              "control and safety. The drive system, the layered emergency stop, both obstacle sensors, live video and "
              "voice understanding work and were tested on the robot. A clean LiDAR map, and therefore autonomous voice "
              "navigation, has not been achieved yet; we report what we tried, what we learned and what we plan next.",
              "Abstract"))

S1 = []  # first two-column section
S1.append(H("1. Problem Addressed"))
S1.append(P("Routine inspection of lab equipment (PLC panels, PID controllers, a cobot cell and workstations) needs a "
            "person to walk to each station and look. We set out to build a low-cost robot that an operator can send to a "
            "station by voice instead. We fixed four requirements: **(R1)** understand spoken commands such as “go to "
            "PLC 1 and start inspection”; **(R2)** drive to the named place on a map while avoiding obstacles; **(R3)** "
            "show live video to the operator; and **(R4)** stop safely at any moment, even if software fails."))
S1.append(H("2. Solution Strategy"))
S1.append(img("arch.png", 8.2, "Fig. 1. System architecture: what runs on each computer and what flows between them."))
S1.append(P("**Three-tier architecture.** Each computer does the job it suits best (Fig. 1). The STM32 [4] handles hard "
            "real-time work: a 100 Hz motor loop and an emergency stop that does not depend on Linux. The Raspberry Pi "
            "runs the ROS 2 robotics stack. The laptop does heavy but non-safety-critical work (speech, the neural "
            "network and the user interface), which keeps the Pi’s CPU free for navigation. The laptop and Pi talk over "
            "Wi-Fi (WebSocket for commands, WebRTC for video); the Pi and STM32 talk over USB serial with framed "
            "messages protected by a CRC-8 check."))
S1.append(P("**Map once, then navigate.** The robot is first driven round the room with the dashboard arrow keys while "
            "slam_toolbox [2] builds a 2-D occupancy map from the LiDAR. A keyboard guard blocks driving into anything closer "
            "than 25 cm (LiDAR) or 20 cm (ultrasonic). In later runs AMCL localises the robot on the saved map and Nav2 [1] "
            "plans and follows a path."))
S1.append(P("**Named places with AprilTags.** Twelve 40 mm tag36h11 AprilTags [3] (IDs 0–11: PLC 1–3, PID 1–3, Cobot, "
            "Station 1–4, Home) mark the stations. The camera estimates each tag’s pose, and a place is saved as a goal "
            "0.6 m in front of its tag only after five consistent sightings within 1.5 m, to reject false detections."))
S1.append(P("**Voice to command.** Vosk [5] converts speech to text offline, restricted to a grammar of command and place "
            "words for accuracy. The place name is replaced by a <place> token, and a small NumPy multilayer perceptron "
            "(bag of words and bigrams → 32 hidden units → 5 intents: navigate, inspect, patrol, return, unknown) "
            "classifies the sentence. Because the network learns sentence patterns rather than names, places can be "
            "renamed without retraining. A parser rejects low-confidence or incomplete commands; stopping by voice is "
            "deliberately not offered, because a button is faster and more reliable."))
S1.append(P("**Two obstacle sensors.** The LiDAR scans a plane 13.5 cm above the floor all round; the ultrasonic, "
            "mounted lower at 7.2 cm, sees low objects and glass that the LiDAR misses. Both feed Nav2’s local costmap, "
            "and the STM32 itself refuses forward motion below 20 cm even if the Pi stops working."))
S1.append(P("**Layered safety (R4).** From fastest to slowest: a red push button and the board’s blue button, latched "
            "by an interrupt in under 1 ms; a 300 ms command timeout; the 20 cm forward block; a hardware watchdog; a "
            "60 % motor-power cap; and a dashboard E-STOP with a heartbeat check on the Pi. Driving resumes only after "
            "the button is released and a reset is confirmed by the STM32."))
BODY.append(('<text:section text:style-name="Sect2" text:name="S1">', S1))

add_table_rows = [
    ["Component", "Qty", "Purpose"],
    ["Raspberry Pi 4 (Ubuntu 22.04, ROS 2 Humble)", "1", "SLAM, navigation, camera, gateway"],
    ["STM32 NUCLEO-F303RE (Cortex-M4, 72 MHz)", "1", "motor control, safety, sensors"],
    ["L298N dual H-bridge", "1", "drives left and right motor pairs"],
    ["TT gear motors with 65 mm wheels", "4", "skid-steer drive, two per side"],
    ["Slamtec RPLIDAR A2M12", "1", "360° scan for mapping"],
    ["Raspberry Pi Camera v1 (OV5647)", "1", "live video, AprilTags"],
    ["HC-SR04 ultrasonic sensor", "1", "low obstacles in front"],
    ["MPU-6050 IMU (GY-521)*", "1", "gyro for turn rate"],
    ["Slotted optical speed sensors*", "2", "wheel distance (20-slot discs)"],
    ["Red push button (normally open)", "1", "hardware E-stop"],
    ["12 V, 4000 mAh battery", "1", "motor power only"],
    ["USB power bank (5 V, 3 A)", "1", "Pi, LiDAR and STM32"],
    ["Laptop", "1", "dashboard, speech, neural network"],
]


def section(sid, parts):
    return f'<text:section text:style-name="Sect2" text:name="{sid}">{"".join(parts)}</text:section>'


auto, t1 = table("T1", [4.3, 0.7, 3.2], add_table_rows, "Table 2. Components used.")
AUTO.append(auto)

BODY_FINAL = [BODY[0], BODY[1], BODY[2], BODY[3], section("S1", S1)]

# ---- full-width circuit + pin table
FW = []
FW.append(f'<text:h text:style-name="H1P" text:outline-level="1">3. Circuit Diagram, Pin Configuration and Components</text:h>')
FW.append(img("circuit.png", 17.0, "Fig. 2. Circuit diagram. Pin labels give the STM32 pin and its Nucleo header "
              "position (CN7/CN10); Raspberry Pi pins are physical header numbers."))
pins = [
    ["Device pin", "STM32 pin (header)", "Function", "Device pin", "Connected to", "Function"],
    ["L298N ENA", "PA8 (CN10-23)", "left PWM, TIM1 CH1, 1 kHz", "HC-SR04 Trig", "PB7 (CN7-21)", "15 µs pulse every 60 ms"],
    ["L298N IN1 / IN2", "PB0 (CN7-34) / PB1 (CN10-24)", "left direction", "HC-SR04 Echo", "PB6 (CN10-17)", "TIM4 capture, 5 V tolerant"],
    ["L298N IN3 / IN4", "PC0 (CN7-38) / PC1 (CN7-36)", "right direction", "HC-SR04 VCC / GND", "5 V (CN7-18) / CN10-20", "sensor supply"],
    ["L298N ENB", "PA9 (CN10-21)", "right PWM, TIM1 CH2", "Speed sensor D0 L / R", "PA0 (CN7-28) / PA6 (CN10-13)", "TIM2 / TIM3 counters, 3.3 V"],
    ["L298N GND", "GND (CN7-20)", "shared with battery −", "Red E-stop", "PC10 (CN7-1) to GND (CN7-8)", "interrupt, latching"],
    ["USB (ST-LINK)", "USART2, 115200 baud", "link to Pi; powers board", "MPU-6050 VCC / SDA / SCL / GND", "Pi pins 1 / 7 / 29 / 9", "I2C bus 3 (GPIO4/5), 0x68"],
]
auto, t2 = table("T2", [2.5, 3.4, 2.75, 2.85, 3.0, 2.7], pins, "Table 1. Pin configuration (STM32 NUCLEO-F303RE and Raspberry Pi 4).", keep=True)
AUTO.append(auto)
FW.append(t2)
BODY_FINAL.append("".join(FW))

S2 = []
S2.append(P("**Design notes.** Power is split: the 12 V battery feeds only the L298N, while the Pi (and, through its USB "
            "ports, the LiDAR and the Nucleo) runs from a power bank; the two sides share only a ground. The L298N’s "
            "ENA/ENB jumpers are removed so that the STM32 controls speed by PWM. The HC-SR04 Echo line is at 5 V, so it "
            "goes to PB6, a 5 V-tolerant pin, with the internal pull resistor disabled. The speed sensors run at 3.3 V "
            "because PA0 and PA6 are not 5 V tolerant. The firmware sets all motor pins low first at power-up, so the "
            "wheels cannot twitch while the board starts."))
S2.append(t1)
S2.append(P("*Fitted and reading data; their accuracy is not yet verified (Section 5).", "Note"))
S2.append(H("4. Results"))
res = [
    ["Function", "Status", "Evidence"],
    ["Motor drive", "Works", "both directions, speed control at 1 kHz"],
    ["Emergency stop", "Works", "latch and reset 4/4; reset ≈ 0.15 s"],
    ["Ultrasonic block", "Works", "tracked 7–36 cm; forward blocked, reverse allowed"],
    ["Live video", "Works", "640 × 480 at 30 fps on the dashboard"],
    ["LiDAR", "Works", "10–11 Hz; front direction confirmed"],
    ["Voice understanding", "Partly", "99 % validation; 80/80 test sentences (text input)"],
    ["AprilTag places", "Partly", "11 of 12 saved; positions not reliable"],
    ["LiDAR map", "Not yet", "map is scattered (Fig. 3)"],
    ["Autonomous driving", "Not yet", "needs a clean map first"],
    ["Software tests", "Works", "62 automated tests pass"],
]
auto, t3 = table("T3", [2.5, 1.35, 4.35], res, "Table 3. What works today, and the evidence.")
AUTO.append(auto)
S2.append(t3)
S2.append(P("We have kept the claims in Table 3 to what we measured. Voice commands are recognised correctly, but we "
            "have not yet shown the robot driving to a place by voice, because that step needs a reliable map."))
S2.append(H("5. Challenges and Mitigation"))
ch = [
    ("Motors did not turn under PWM.", "Testing one change at a time (jumpers on, plain on/off, 1 kHz, 20 kHz) showed "
     "the L298N’s slow bipolar transistors cannot follow 20 kHz. We moved to 1 kHz PWM, prescaling the 16-bit timer."),
    ("Motors too weak through a 5 V buck converter.", "After the L298N’s ≈2 V drop and the power cap, about 1 V reached "
     "the motors. The L298N is now fed straight from the 12 V battery."),
    ("One supply was not enough.", "The LiDAR and Pi need steady power, so the Pi now runs from its own power bank and "
     "the battery feeds only the motors, with a shared ground."),
    ("False emergency stops while driving.", "Motor noise put short spikes on the button wires. A 200 µs input filter "
     "removed them (no false stop in a 9 s run) while a real press still stops the motors in under 1 ms."),
    ("E-stop reset about 3 s late.", "The bridge on the busy Pi processed every message and fell behind. It now acts on "
     "the newest STM32 state only; resets confirmed 4/4 in about 0.15 s. A related start-up race was fixed by sending "
     "nothing until the safety state is known (3/3 clean start-ups)."),
    ("Video froze after a few frames.", "The camera pipeline’s pixel format held the driver’s buffers. Requesting I420 "
     "gave a steady 30 fps."),
    ("Pi CPU near 98 %.", "We lowered the tag-detection, IMU and odometry rates; the LiDAR rate rose from 6.7 to 11.5 Hz."),
    ("Arrow-key curves became spins.", "Our own minimum turning power was applied to every turn. It now applies only "
     "to spins on the spot; this is unit-tested, but not yet checked on the robot."),
    ("Scattered map (open).", "Suspected causes, none yet confirmed: vibration of the first LiDAR mount, the LiDAR’s "
     "mounting angle, uncalibrated wheel odometry, and CPU load. We rebuilt the mount lower and firmer; a box test "
     "confirmed the front direction, while the side check is still open; and we now map with Nav2 switched off."),
]
for i, (a, b) in enumerate(ch, 1):
    S2.append(P(f"**{i}. {a}** {b}", "List"))
S2.append(img("map.png", 5.0, "Fig. 3. Map from our 28 November run: walls appear several times at different angles."))
S2.append(H("6. Conclusion"))
S2.append(P("We built and integrated a three-tier inspection robot whose hardware, safety chain, sensors, live video "
            "and voice understanding each work and were tested on the real robot, meeting R3 and R4. The main open "
            "problem is a clean LiDAR map; until it is solved, voice-driven navigation (R1–R2) remains unproven, and we "
            "have reported it that way. Two lessons stand out: changing one thing at a time found faults faster than "
            "guessing, and keeping safety on the microcontroller made every later test safer."))
S2.append(H("7. Future Perspectives"))
fut = [
    "Finish the LiDAR direction check, then map in small stages (straight line, one turn, a small loop) to find where the map breaks.",
    "Calibrate odometry with a 360° IMU turn and a 1 m distance test, or fit quadrature encoders that also sense direction.",
    "Build one clean map and demonstrate voice navigation to one place and back home.",
    "Calibrate the camera so tag positions, and therefore places, are more accurate.",
    "Improve safety hardware: a normally-closed mushroom E-stop that also detects a broken wire, and a fuse and switch on the battery.",
    "Move busy ROS nodes to C++, or use a Raspberry Pi 5, to free CPU for navigation.",
]
for i, s in enumerate(fut, 1):
    S2.append(P(f"**({i})** {s}", "List"))
S2.append(H("References"))
refs = [
    "S. Macenski et al., “The Marathon 2: A Navigation System,” IEEE/RSJ IROS, 2020 (Nav2).",
    "S. Macenski and I. Jambrecic, “SLAM Toolbox: SLAM for the dynamic world,” J. Open Source Software, 6(61), 2021.",
    "E. Olson, “AprilTag: A robust and flexible visual fiducial system,” IEEE ICRA, 2011.",
    "STMicroelectronics, UM1724: STM32 Nucleo-64 boards user manual; RM0316: STM32F303 reference manual.",
    "Alpha Cephei, Vosk offline speech recognition toolkit; Open Robotics, ROS 2 Humble documentation.",
]
for i, s in enumerate(refs, 1):
    S2.append(P(f"[{i}] {s}", "Ref"))
BODY_FINAL.append(section("S2", S2))

# ------------------------------------------------------------------ document
STYLES = """
<office:font-face-decls>
 <style:font-face style:name="Times New Roman" svg:font-family="'Times New Roman'" style:font-family-generic="roman"/>
 <style:font-face style:name="Arial" svg:font-family="Arial" style:font-family-generic="swiss"/>
</office:font-face-decls>
<office:styles>
 <style:default-style style:family="paragraph">
  <style:paragraph-properties fo:hyphenation-ladder-count="no-limit" style:writing-mode="lr-tb"/>
  <style:text-properties style:font-name="Times New Roman" fo:font-size="10pt" fo:language="en" fo:country="GB" fo:hyphenate="false"/>
 </style:default-style>
 <style:style style:name="Standard" style:family="paragraph"/>
 <style:style style:name="Body" style:family="paragraph">
  <style:paragraph-properties fo:text-align="justify" fo:margin-top="0cm" fo:margin-bottom="0.12cm" fo:line-height="108%"/>
  <style:text-properties style:font-name="Times New Roman" fo:font-size="11pt"/>
 </style:style>
 <style:style style:name="List" style:family="paragraph" style:parent-style-name="Body">
  <style:paragraph-properties fo:margin-bottom="0.09cm"/>
 </style:style>
 <style:style style:name="Abstract" style:family="paragraph" style:parent-style-name="Body">
  <style:paragraph-properties fo:margin-left="0.6cm" fo:margin-right="0.6cm" fo:margin-bottom="0.3cm"/>
  <style:text-properties fo:font-style="italic"/>
 </style:style>
 <style:style style:name="Title" style:family="paragraph">
  <style:paragraph-properties fo:text-align="center" fo:margin-bottom="0.1cm"/>
  <style:text-properties style:font-name="Arial" fo:font-size="18pt" fo:font-weight="bold" fo:color="#0d3b66"/>
 </style:style>
 <style:style style:name="Sub" style:family="paragraph">
  <style:paragraph-properties fo:text-align="center" fo:margin-bottom="0.08cm"/>
  <style:text-properties style:font-name="Arial" fo:font-size="10.5pt" fo:color="#455a64"/>
 </style:style>
 <style:style style:name="Authors" style:family="paragraph">
  <style:paragraph-properties fo:text-align="center" fo:margin-bottom="0.3cm"/>
  <style:text-properties style:font-name="Arial" fo:font-size="11pt" fo:font-weight="bold"/>
 </style:style>
 <style:style style:name="H1" style:family="paragraph" style:default-outline-level="1">
  <style:paragraph-properties fo:margin-top="0.22cm" fo:margin-bottom="0.1cm" fo:keep-with-next="always"/>
  <style:text-properties style:font-name="Arial" fo:font-size="11pt" fo:font-weight="bold" fo:color="#0d3b66"/>
 </style:style>
 <style:style style:name="H1P" style:family="paragraph" style:parent-style-name="H1">
  <style:paragraph-properties fo:margin-top="0.3cm"/>
 </style:style>
 <style:style style:name="Fig" style:family="paragraph">
  <style:paragraph-properties fo:text-align="center" fo:margin-top="0.1cm" fo:margin-bottom="0.2cm" fo:line-height="100%" fo:keep-together="always"/>
 </style:style>
 <style:style style:name="Cap" style:family="paragraph">
  <style:paragraph-properties fo:text-align="center" fo:margin-bottom="0.2cm"/>
  <style:text-properties style:font-name="Times New Roman" fo:font-size="9pt" fo:font-style="italic"/>
 </style:style>
 <style:style style:name="TCap" style:family="paragraph" style:parent-style-name="Cap">
  <style:paragraph-properties fo:margin-top="0.1cm" fo:margin-bottom="0.08cm" fo:keep-with-next="always"/>
 </style:style>
 <style:style style:name="Note" style:family="paragraph">
  <style:paragraph-properties fo:margin-top="0.05cm" fo:margin-bottom="0.15cm"/>
  <style:text-properties style:font-name="Times New Roman" fo:font-size="9pt" fo:font-style="italic"/>
 </style:style>
 <style:style style:name="Tab" style:family="paragraph">
  <style:paragraph-properties fo:margin="0cm"/>
  <style:text-properties style:font-name="Arial" fo:font-size="9pt"/>
 </style:style>
 <style:style style:name="TabH" style:family="paragraph" style:parent-style-name="Tab">
  <style:text-properties fo:font-weight="bold" fo:color="#ffffff"/>
 </style:style>
 <style:style style:name="Ref" style:family="paragraph">
  <style:paragraph-properties fo:margin-bottom="0.06cm" fo:margin-left="0.45cm" fo:text-indent="-0.45cm"/>
  <style:text-properties style:font-name="Times New Roman" fo:font-size="9pt"/>
 </style:style>
 <style:style style:name="Footer" style:family="paragraph">
  <style:paragraph-properties fo:text-align="center"/>
  <style:text-properties style:font-name="Arial" fo:font-size="8.5pt" fo:color="#607d8b"/>
 </style:style>
</office:styles>
"""

AUTO_STYLES = f"""
<office:automatic-styles>
 <style:style style:name="B" style:family="text"><style:text-properties fo:font-weight="bold"/></style:style>
 <style:style style:name="I" style:family="text"><style:text-properties fo:font-style="italic"/></style:style>
 <style:style style:name="CapS" style:family="text"><style:text-properties style:font-name="Times New Roman" fo:font-size="9pt" fo:font-style="italic"/></style:style>
 <style:style style:name="Sect2" style:family="section">
  <style:section-properties text:dont-balance-text-columns="false">
   <style:columns fo:column-count="2" fo:column-gap="0.6cm"/>
  </style:section-properties>
 </style:style>
 <style:style style:name="TH" style:family="table-cell">
  <style:table-cell-properties fo:background-color="#0d3b66" fo:padding="0.05cm" fo:border="0.5pt solid #90a4ae"/>
 </style:style>
 <style:style style:name="RowK" style:family="table-row">
  <style:table-row-properties fo:keep-together="always"/>
 </style:style>
 <style:style style:name="TD" style:family="table-cell">
  <style:table-cell-properties fo:padding="0.05cm" fo:border="0.5pt solid #90a4ae"/>
 </style:style>
 <style:style style:name="fr" style:family="graphic">
  <style:graphic-properties style:vertical-pos="top" style:vertical-rel="baseline" fo:border="none"/>
 </style:style>
 {"".join(AUTO)}
 <style:page-layout style:name="pm1">
  <style:page-layout-properties fo:page-width="21cm" fo:page-height="29.7cm" fo:margin-top="1.6cm"
     fo:margin-bottom="1.2cm" fo:margin-left="1.9cm" fo:margin-right="1.9cm" style:print-orientation="portrait"/>
  <style:footer-style><style:header-footer-properties fo:min-height="0.4cm" fo:margin-top="0.25cm"/></style:footer-style>
 </style:page-layout>
</office:automatic-styles>
<office:master-styles>
 <style:master-page style:name="Standard" style:page-layout-name="pm1">
  <style:footer><text:p text:style-name="Footer">Group 16 · Voice-Driven Autonomous Inspection Robot · page <text:page-number text:select-page="current">1</text:page-number> of <text:page-count>4</text:page-count></text:p></style:footer>
 </style:master-page>
</office:master-styles>
"""

doc = f"""<?xml version="1.0" encoding="UTF-8"?>
<office:document xmlns:office="urn:oasis:names:tc:opendocument:xmlns:office:1.0"
 xmlns:style="urn:oasis:names:tc:opendocument:xmlns:style:1.0"
 xmlns:text="urn:oasis:names:tc:opendocument:xmlns:text:1.0"
 xmlns:table="urn:oasis:names:tc:opendocument:xmlns:table:1.0"
 xmlns:draw="urn:oasis:names:tc:opendocument:xmlns:drawing:1.0"
 xmlns:fo="urn:oasis:names:tc:opendocument:xmlns:xsl-fo-compatible:1.0"
 xmlns:xlink="http://www.w3.org/1999/xlink"
 xmlns:svg="urn:oasis:names:tc:opendocument:xmlns:svg-compatible:1.0"
 xmlns:meta="urn:oasis:names:tc:opendocument:xmlns:meta:1.0"
 xmlns:dc="http://purl.org/dc/elements/1.1/"
 office:version="1.3" office:mimetype="application/vnd.oasis.opendocument.text">
<office:meta><dc:title>Voice-Driven Autonomous Inspection Robot: Final Report (Group 16)</dc:title>
<dc:creator>Rishika Gupta, Kashish</dc:creator></office:meta>
{STYLES}{AUTO_STYLES}
<office:body><office:text>
{"".join(BODY_FINAL)}
</office:text></office:body></office:document>
"""
open(OUT, "w", encoding="utf-8").write(doc)
print("wrote", OUT, len(doc) // 1024, "KB")
