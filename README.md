<div align="center">

# LeBoron

**An indoor food-delivery robot that finds its way down a corridor with one 2D LiDAR and almost no odometry.**

It drives to two drop-off points, waits for each pickup, goes round obstacles, stops for people walking towards it, turns round and drives home.

![Raspberry Pi 5](https://img.shields.io/badge/Raspberry%20Pi%205-Ubuntu%2024.04-c51a4a?style=flat-square)
![LiDAR](https://img.shields.io/badge/sensor-2D%20LiDAR%2010%20Hz-6b7280?style=flat-square)
![Python](https://img.shields.io/badge/Python-3-3776ab?style=flat-square)
![Status](https://img.shields.io/badge/status-tested%20on%20the%20real%20robot-2ea44f?style=flat-square)

<img src="docs/ui-driving.jpg" width="46%" alt="Live view: corridor walls, an obstacle 1.5 m ahead, route bar">&nbsp;&nbsp;<img src="docs/ui-detour.jpg" width="46%" alt="Live view during a detour: the car icon turned left, sideways to the obstacle">

<sub>The live view on a phone. Left: driving to stop A with an obstacle 1.5 m ahead. Right: moving sideways round it. These two frames were captured from the simulator, which uses the same page.</sub>

</div>

> Source code is in a private repository. This page describes what the robot does, how it works, and how well it works.

---

## Contents
- [What it does](#what-it-does)
- [The hardware, and the constraints it set](#the-hardware-and-the-constraints-it-set)
- [System overview](#system-overview)
- [How it works](#how-it-works)
- [The live view](#the-live-view)
- [Safety](#safety)
- [Results on the real robot](#results-on-the-real-robot)
- [How it was built](#how-it-was-built)
- [Limitations and next steps](#limitations-and-next-steps)

---

## What it does

```mermaid
flowchart LR
    L([Loading]) -->|Depart| A[Drive to A]
    A --> PA{{Wait at A<br/>for pickup}}
    PA -->|Picked up| B[Drive to B]
    B --> PB{{Wait at B<br/>for pickup}}
    PB -->|Picked up| T1[Turn round]
    T1 --> R[Drive back,<br/>passing A]
    R --> T2[Turn round]
    T2 --> L
```

| | |
|---|---|
| **Deliver** | Stops A and B are entered as distances along the corridor. The robot slows down 0.5 m before each one and waits there until the order is taken. |
| **Avoid** | When a still obstacle blocks the way, the robot measures it, moves sideways just far enough to pass it, drives past and rejoins its line. Up to 5 times per trip. |
| **Yield** | When something is moving towards it, the robot slows down and stops, then carries on once the way is clear. If the object stays still for 2 s, the robot treats it as an obstacle and goes round it. |
| **Return** | After the last pickup it turns round in place, drives home without stopping at A, turns round again and waits for the next order. |
| **Control** | A phone web page shows what the LiDAR sees and only the button that makes sense at that moment: *Depart*, *Pause*, *Picked up*. |

---

## The hardware, and the constraints it set

| Part | What it is |
|---|---|
| Computer | Raspberry Pi 5 |
| Motor board | ATmega328PB with a dual H-bridge, talked to over USB serial (9600 baud) |
| Sensor | 2D LiDAR, 360°, about 10 scans a second, mounted on the wheel axle |
| Base | Differential drive, 65 mm wheels, 37 cm track, two casters; body 40 × 36 cm |

Three things about the hardware shaped the whole design:

1. **The right wheel encoder is broken.** Wheel odometry, the usual way to know how far and how straight you have gone, was not available. **Heading comes from the LiDAR**, and distance comes from the speed command, corrected on the real robot.
2. **The LiDAR is mounted on the wheel axle, turned 90°.** Rotation is handled in software. Because it sits on the axle, turning in place simply rotates the scan, and this is what makes LiDAR-only heading tracking work.
3. **Opening the serial port resets the motor board,** so the first command is lost. The program repeats `STOP` until the board answers, and checks that every later command is acknowledged.

---

## System overview

```mermaid
flowchart TB
    subgraph Sensors
        LIDAR[2D LiDAR<br/>~10 scans/s]
    end
    subgraph Pi[Raspberry Pi 5]
        RX[Scan thread<br/>decode · rotate 90° · nearest point ahead]
        MOT[Motion detector<br/>closing speed, own motion removed]
        POSE[Pose estimate<br/>heading: scan matching + wall check<br/>sideways: wall distance]
        FSM[Mission state machine<br/>drive · detour · yield · station · turn round]
        WEB[Web server<br/>/state for the picture · /command for buttons]
    end
    MCU[Motor board<br/>DRIVE · STOP · ACK]
    PHONE[Phone browser]

    LIDAR --> RX --> MOT --> FSM
    RX --> POSE --> FSM
    FSM -->|DRIVE left right, every ~80 ms| MCU
    MCU -->|ACK| FSM
    RX --> WEB
    FSM --> WEB
    WEB <--> PHONE
```

The page is display-only. A crash or a slow network on that side can never stop the driving loop.

---

## How it works

### 1. Heading from the LiDAR alone
With no usable wheel odometry, the robot works out how far it has turned by comparing scans.
- Each new scan is matched against a reference scan. The robot's own movement is taken out first, then the scan is rotated in half-degree steps to find the angle with the smallest mismatch, refined to a fraction of a step.
- The reference scan is replaced after 25 cm of travel or 20° of turn, so errors do not pile up over the run.
- **Wall check:** whenever the robot is parked, it builds a histogram of the directions of straight surfaces and compares it with the one taken at the start. Corridor walls do not move, so this resets any heading drift.

Result: over 10 m of straight driving the heading error was **0.1°**, and 90° turns land within **1–2°**.

### 2. Where am I across the corridor? Wall distance
Heading alone is not enough: a 2° error over 10 m is already 35 cm to the side.
- While parked at the start, the robot finds each wall: a straight surface **at least 1 m long**, found with a small Hough-style search over ±6° and then a least-squares fit. It remembers how far away each wall is.
- On every scan while driving, it measures the walls again. The difference from the start distance is the sideways error, corrected by at most 2 cm and 0.3° per scan.
- **It does not trust a reading just because it is there.** If both walls are visible but disagree, the reading is dropped. A sudden change must hold for about a second. And the robot cannot drift sideways faster than its heading allows, so a reading is accepted only within **5 cm + 8 cm per metre since the last trusted one**. A door or recess in the only visible wall therefore no longer looks like a 40 cm drift.

With this in place, the sideways error at both stops was **0–2 cm** (measured on the walls), against 11–12 cm without it.

### 3. Going round an obstacle
The robot does not swerve in a curve. It follows a planned **dog-leg**, which turned out more reliable in a narrow corridor than smooth arcs (an earlier arc version was dropped because it swung too wide):

```mermaid
flowchart LR
    S[Stop 0.40 m<br/>before it] --> M[Measure for 1 s<br/>edges · depth · round or not]
    M --> T1[Turn 90°]
    T1 --> SW[Move sideways<br/>edge + half width + 9 cm]
    SW --> T2[Turn back]
    T2 --> P[Pass until its far end<br/>is 0.4 m behind]
    P --> T3[Turn 90°]
    T3 --> BK[Back to the line]
    BK --> T4[Turn back, carry on]
```

- The obstacle is grown as a cluster from the nearest point ahead. If it is clearly round, a circle is fitted, so a bin's hidden back half is allowed for.
- Sideways distances are **measured with the LiDAR** against whatever lies ahead in that direction, not estimated from time.
- On the way out it goes left. On the way back it goes right (the mirror image), because the free side of the corridor has swapped. If that side is not clearly free, it waits instead.

### 4. Something moving, or something standing still?
A person walking towards the robot and a box both get closer. The difference is **how fast**, once the robot's own speed is taken out:

| Seen | Decision |
|---|---|
| Closing at more than 0.3 m/s within 1.5 m | `MOVING`: slow down and stop |
| Suddenly 30 cm closer | `CHECK`: drop to 0.15 m/s and watch for 0.6 s |
| Way ahead clear for 1 s | carry on |
| Not moving for 2 s | `STATIC`: go round it |

Readings are filtered so that a single stray point is ignored, while the flickering legs of a chair still count.

### 5. Turning round without losing the way
At B the robot turns round as **two 90° turns**, each checked on the walls. Then it **mirrors its whole frame of reference** (position, heading and walls, left swapped with right). After that, "drive home" is just "drive forward to a distance" again, so the same driving, detour and wall-keeping code runs unchanged in both directions. Mirroring twice gives back the starting frame, and the next order starts as if nothing had happened.

Where the turning point has no walls to check against, the turn is slower, and afterwards the robot looks for the walls along the way home within ±15° and corrects its heading if needed.

---

## The live view

Designed to read at a glance on a phone, in the spirit of a car's driving display:

- **A fixed map with only the car icon turning.** During a turn the walls stay put and the icon rotates. After the robot turns round, the icon makes one smooth 180° turn and then the whole view rotates so the nose points up again.
- **Brightness by urgency.** Moving objects are brightest, then near still objects, then far ones. Outlines are smoothed for display only; every distance shown comes from raw points.
- **One button at a time.** The server accepts a command only in the state it belongs to, only once per state, and only from its own page.
- **A route bar,** Start — A — B, with the car moving along it in both directions.

---

## Safety

- Every motor command must be **acknowledged**. Without an ACK, the robot stops.
- The LiDAR going quiet, the board not answering, a turn that does not turn or turns the wrong way, a heading more than 45° off: each of these stops the robot.
- Before turning round, the robot checks that nothing is within **0.42 m** of the axle (its back corners swing out to 0.39 m).
- Pause from the page or the keyboard at any time. Closing the SSH session also stops the robot.

---

## Results on the real robot

| Test | Result |
|---|---|
| Straight, 10 m | heading error 0.1° |
| Turn in place, 90° | within 1–2° |
| Round one bin | 8–12 cm clearance, about 26 s |
| Two obstacles in a row | passed |
| Person walking towards it | stops at 1.05–1.3 m |
| Person stepping in from the side | stops at 0.6–0.8 m |
| Full delivery: A = 8 m, B = 16 m, 2 obstacles, 1 person | completed in one go |
| Sideways error at the stops, with walls | 0–2 cm (wall reading) |
| Turn round at B, walls nearby | 179.4° and 181.1° |
| Back at the start | 3 cm from the start, by the robot's own estimate |

<sub>Wall readings and the return position are the robot's own measurements and have not been checked with a tape yet. Wall-reading rejection, the post-turn heading check, the continuous order loop, the right-hand detour on the way back and left-wheel distance have so far been tested in simulation only.</sub>

---

## How it was built

One small step at a time, **each tested on the real robot before the next began**:

```mermaid
flowchart LR
    H[Hardware<br/>serial reset · LiDAR at 90°<br/>reversed motor · dead encoder] --> S0[Steps 0–3<br/>straight · stop · turn<br/>hold heading]
    S0 --> S4[Steps 4–5<br/>one detour ·<br/>several detours]
    S4 --> S6[Step 6<br/>moving or still]
    S6 --> W1[W1<br/>live view]
    W1 --> S7[Steps 7a–7d<br/>stops · buttons ·<br/>wall distance]
    S7 --> S8[Steps 8a–8d<br/>turn round · home ·<br/>next order · detour back]
```

A simulator (a fake motor board and LiDAR ray-traced against simple corridor maps) let every change run end to end before it went on the robot, including situations that are hard to set up for real: a recess 4 m long, a turn 10° off, a bin appearing only on the way back.

---

## Limitations and next steps

**Known limitations**
- The LiDAR scans a single plane, so table tops, low steps and glass can be missed.
- Distance comes from the speed command and is about 4–6% off on this floor. The left encoder is now read for comparison and can be switched on as the distance source.
- Without walls nearby, heading relies on scan matching alone.

**Next, towards a smarter robot**
1. **IMU** for heading in open spaces, so turns are exact anywhere.
2. **A map and localisation on it:** stops become points on the map instead of distances, and corridors with corners become possible.
3. **Path planning** on that map, choosing the side and the line of a detour instead of following a fixed dog-leg.
4. **Tracking people** one by one, to follow someone walking the same way rather than stopping for them.
5. **Automatic run reports:** success rate, stop accuracy and time per order, logged on every run.

---

<div align="center">
<sub>Course project · Raspberry Pi 5 · 2D LiDAR · Python</sub>
</div>
