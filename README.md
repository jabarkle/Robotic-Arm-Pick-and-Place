# Precision Cobot Pick-and-Place
### Simulation to Real-World Deployment on a Kinova Gen3 Lite Robotic Arm

This project covers the full development cycle of a robotic pick-and-place system — from virtual simulation to live execution on a physical collaborative robot. The target object was a **20mm x 20mm aluminum corner bracket**, chosen specifically to demonstrate the precision and dexterity required for real-world industrial automation.

---

## Demo Videos

### CoppeliaSim Simulation
[![CoppeliaSim Demo](https://img.shields.io/badge/▶_Watch-CoppeliaSim_Simulation-blue?style=for-the-badge)](https://cmu.box.com/s/82ba00xyr3v5nreomiwfomsp100u61ns)

> UR5 robot arm simulated in CoppeliaSim EDU — end effector moves from Point A to Point B using Inverse Kinematics.

---

### Kinova Gen3 Lite — Live Pick-and-Place
[![Kinova Success](https://img.shields.io/badge/▶_Watch-Live_Robot_Demo-success?style=for-the-badge)](https://cmu.box.com/s/mwtlgkamichvj1ddf5nwegupm6kanwyf)

> Physical Kinova Gen3 Lite arm picks a 20mm corner bracket from one bin and places it in another, 1 ft away.

---

### Terminal Feedback Log — Live Run
[![Terminal Output](https://img.shields.io/badge/▶_Watch-Terminal_Output-orange?style=for-the-badge)](#)

> Real-time motor feedback: action events, actual tip position, and position error logged per move.

---

## Overview

Most robotics projects stop at simulation. This one doesn't.

**Phase 1** used CoppeliaSim EDU to build intuition around inverse kinematics, coordinate frames, and Cartesian motion control. A Lua script drove a UR5 arm through a point-to-point trajectory while a generated IK solver handled all joint angle computation automatically.

**Phase 2** took those concepts and applied them to a live Kinova Gen3 Lite cobot using the Kortex Python SDK. Coordinates were acquired by physically hand-guiding the arm into position (admittance mode) and reading the live tool pose. The Python controller then executed a full pick-and-place sequence with real-time motor feedback, position error logging, and graceful abort handling for out-of-range targets.

The part being picked — a 20mm x 20mm aluminum corner bracket — required precise gripper alignment and careful orientation tuning to place cleanly without disturbing the target bin.

---

## Part 1: CoppeliaSim Simulation

- Loaded a UR5 robot arm into CoppeliaSim EDU
- Configured Inverse Kinematics using the built-in IK Generator (Jacobian-based solver)
- Created a `UR5_target` dummy object that the arm tracks in real time
- Wrote a Lua actuation script that interpolates the target from Point A to Point B each simulation step
- The IK solver automatically computed joint angles to follow the moving target

**Key insight:** the IK script and the movement script are completely separate. The movement script decides *where* to go. The IK script decides *how the joints get there*. Understanding this separation was the foundation for everything in Phase 2.

```lua
-- Each simulation step, nudge the target toward the goal
local s = math.min(stepSize, dist)
sim.setObjectPosition(targetHandle, sim.handle_world, {
    cur[1] + dx/dist * s,
    cur[2] + dy/dist * s,
    cur[3] + dz/dist * s
})
```

---

## Part 2: Kinova Gen3 Lite — Real Hardware

- Connected to the robot over Ethernet using the Kortex Python SDK
- Used admittance mode (hand-guiding) to physically move the arm to each bin and record Cartesian coordinates
- Implemented Cartesian motion control, gripper commands, and action event callbacks
- Added a box clearance offset (~1 ft) to lift the part clear of the bin walls before lateral transit
- Tuned gripper orientation at the place position (+55° Z rotation) for clean part placement
- All terminal output logged to a timestamped file per run

**Position accuracy on the physical robot:**

| Move | dx (m) | dy (m) | dz (m) |
|---|---|---|---|
| Pick Approach | 0.0014 | 0.0011 | 0.0016 |
| Place Approach | 0.0005 | 0.0015 | 0.0014 |

Sub-2mm accuracy at the critical approach waypoints.

```python
# Acquire the servo control, build a Cartesian action, execute and wait
base_servo_mode.servoing_mode = Base_pb2.SINGLE_LEVEL_SERVOING
base.SetServoingMode(base_servo_mode)

cartesian_pose = action.reach_pose.target_pose
cartesian_pose.x, cartesian_pose.y, cartesian_pose.z = x, y, z
cartesian_pose.theta_x, cartesian_pose.theta_y, cartesian_pose.theta_z = theta_x, theta_y, theta_z

base.ExecuteAction(action)
finished = e.wait(timeout)
```

---

## Results

| Run | Outcome |
|---|---|
| Successful pick-and-place | All 8 moves completed, ACTION_END on every step |
| Out-of-range target test | Immediate ACTION_ABORT, arm did not move, error logged at 1.39m |

Full terminal log from the successful run: [`logs/success_log.txt`](logs/success_log.txt)

---

## Tech Stack

![Python](https://img.shields.io/badge/Python-3.9-blue?style=flat-square&logo=python)
![Lua](https://img.shields.io/badge/Lua-5.3-purple?style=flat-square&logo=lua)
![CoppeliaSim](https://img.shields.io/badge/CoppeliaSim-EDU-lightgrey?style=flat-square)
![Kinova](https://img.shields.io/badge/Kinova-Gen3_Lite-red?style=flat-square)
![Kortex SDK](https://img.shields.io/badge/Kortex-SDK_2.6-darkblue?style=flat-square)

- **CoppeliaSim EDU** — robotics simulation environment
- **Lua** — simulation scripting and IK-driven motion
- **Python 3.9 / Kortex SDK** — physical robot control via TCP
- **Kinova Gen3 Lite** — 6-DOF collaborative robot arm
- **Inverse Kinematics** — Jacobian pseudoinverse solver (sim) + firmware IK (hardware)
- **Admittance Mode** — hand-guided coordinate acquisition
- **Threading + Event callbacks** — non-blocking action execution with abort detection

---

## Repo Structure

```
├── src/
│   ├── robotController_v2.py     # Full pick-and-place controller (Kinova)
│   └── read_position.py          # Reads live tip coordinates from robot
├── simulation/
│   └── coppelia_movement_script.lua  # Lua movement script (CoppeliaSim)
├── logs/
│   └── success_log.txt           # Motor feedback log from successful run
├── videos/
│   ├── Coppelia_sim_pick_and_place.mp4
│   ├── Kenova_Success.MOV
│   └── Kenova_Screen_Recording_Terminal_Output.mp4
└── README.md
```

---

## Hardware

- **Robot:** Kinova Gen3 Lite (6-DOF, 5kg, ~0.85m reach)
- **Connection:** Ethernet, static IP `192.168.1.10`
- **SDK:** Kortex API 2.6.0
- **Target object:** 20mm x 20mm aluminum corner bracket
- **Bin separation:** 1 ft (0.305m)
