# Rapidly Movement - Robostem 2025

This repository contains a complete differential-drive robot control system that integrates:
- A **firmware module** running on an Arduino board (or compatible MCU) for motor control, PPM signal decoding, and safe motion management.
- A **Python GUI** for real-time telemetry visualization, plotting, and debugging via serial communication.

The system was designed for robust operation under competitive or experimental robotics environments, ensuring safety during direction changes and providing a clean, scalable structure for future extensions.

---

## Repository Structure

```
Rapidly_Movement/
├── firmware/
│   └── ReadPPM/
│       ├── ReadPPM.ino          # Main firmware code for motor control
│       ├── FlyskyPPM.cpp/.h     # Handles PPM decoding and smoothing
│
├── gui/
│   └── robot_gui.py              # Python visualization and telemetry interface
│
├── assets/                       # Optional diagrams, screenshots, or figures
├── requirements.txt              # Python dependencies
├── .gitignore                    # Ignored files for Git/GitHub
└── README.md                     # Documentation
```

---

## 1. Firmware (Arduino)

### Overview

The firmware implements a **differential-drive controller** using signals from a FlySky or compatible RC receiver through **PPM decoding**.  
It reads channels for throttle and steering, applies smoothing via **Exponential Moving Average (EMA)**, and converts stick input into PWM commands for four BLDC motors (two per side).

### Main Features

- **PPM Decoding:**  
  Uses hardware interrupts to capture PPM pulses from the receiver.  
  Supports multi-channel input (default: 6 channels).

- **EMA Filtering:**  
  Smooths jitter and noise in RC signal readings using an exponential moving average with configurable shift value (`EMA_SHIFT`).

- **Deadzone Handling:**  
  Introduces a stick “quiet band” to prevent unintentional motion near the center position.

- **Differential Mixing:**  
  Combines throttle and steering inputs into left/right side PWM outputs.  
  The left side subtracts steering, and the right side adds steering.

- **Safe Direction Reversal:**  
  Uses a multi-phase state machine to handle transitions between forward and reverse safely:
  - **REVERSING_DECEL:** Gradual deceleration to zero.
  - **REVERSING_COAST:** Motor coasts briefly to avoid current spikes.
  - **REVERSING_SETTLE:** Waits before switching direction pins.
  - **REVERSING_SOFTSTART:** Smooth ramp-up in the new direction.

- **Kick Start Pulse:**  
  When motors start from rest, a short high-power pulse (“kick”) ensures motion begins consistently before entering normal acceleration.

- **Acceleration Profiles:**  
  Separate time constants for acceleration (`tauAccelMs`) and deceleration (`tauDecelMs`), producing smoother control response.

- **Per-Motor State Machines:**  
  Each of the four motors operates independently with its own state machine for:
  - Direction logic
  - PWM output
  - Timing for transitions and kicks
  - Ramp computation for smooth control

- **Channel Arbitration:**  
  Supports both **CH1** and **CH4** as possible steering channels.  
  A priority and timing-based arbitration system determines which stick currently controls the robot’s heading.

- **Telemetry Output (JSON):**  
  Sends compact, machine-readable telemetry lines through serial, such as:
  ```json
  {"ch2":497,"v":0.00,"w":-0.99,"lspwm":-95.0,"rspwm":99.0,"ldir":"B","rdir":"F","lmag":99,"rmag":99}
  ```
  This is parsed by the Python GUI.

### Key Safety Measures

1. **Direction Inversion Delay:** Prevents sudden polarity changes that could damage H-bridges or drivers.
2. **PWM Ramping:** Softens acceleration/deceleration transitions.
3. **Kick Pulse Control:** Limits duration and ensures sufficient time between kicks (`retriggerDelayMs`).
4. **Magnitude Clamping:** PWM and directional magnitudes are limited to `maxPWM` to avoid driver overload.
5. **Fallback Neutral Mode:** If no signal or zero throttle, all motors are set to STOPPED state.

### Files

- `FlyskyPPM.h / .cpp`  
  Implements:
  - Interrupt-based PPM decoding
  - Synchronization gap detection (`SYNC_GAP_US`)
  - Pulse validation (`MIN_PULSE_US`, `MAX_PULSE_US`)
  - Channel smoothing (EMA)
  - Mapping microseconds to a normalized [0–1000] range

- `ReadPPM.ino`  
  Main firmware handling control logic, motor states, channel mapping, and serial telemetry.

---

## 2. Python Telemetry GUI

### Overview

The Python GUI (`robot_gui.py`) provides live feedback from the robot using serial data.  
It helps visualize the robot’s motion direction, wheel states, and PWM levels, while also plotting key telemetry variables over time.

### Features

- **Live Serial Reading:**  
  Reads JSON telemetry at ~50 Hz using `pyserial`.

- **Visualization:**
  - Displays a schematic of the robot with four wheels (UL, UR, LL, LR).
  - Colors:
    - Green → Forward motion
    - Red → Reverse motion
    - Gray → Stopped
  - Arrows show overall motion:
    - Vertical cyan arrow → forward/backward
    - Horizontal cyan arrow → turning left/right
  - Side bars represent PWM magnitude for each side.

- **Real-Time Charts (Matplotlib):**
  - **Chart 1:** Linear velocity (`v`) and angular velocity (`w`), both normalized [-1, 1].
  - **Chart 2:** PWM magnitudes for left and right sides (0–220).

- **Simulation Mode:**
  If no serial device is detected, the GUI generates simulated motion for testing.

- **Keyboard Shortcuts:**
  - Press **`q`** to exit safely.

- **Status Indicator:**
  Shows active serial port and baud rate, or “SIMULATION” when not connected.

### Dependencies

Listed in `requirements.txt`:
```
pyserial>=3.5
matplotlib>=3.5
tk>=0.1.0 ; platform_system!="Linux"
```

### Running the GUI

From the project root:
```bash
cd gui
python3 robot_gui.py --port /dev/ttyACM0
```

If you want to simulate without hardware:
```bash
python3 robot_gui.py --simulate
```

---

## 3. Example Serial Output

Example output from the firmware:
```
TEL: {"ch2":480,"v":-0.22,"w":0.35,"lspwm":-79.2,"rspwm":91.4,"ldir":"B","rdir":"F","lmag":79,"rmag":91,"ul":78,"ll":77,"ur":90,"lr":89}
```

The GUI parses these messages, updating wheel indicators and charts in real-time.
