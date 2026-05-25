# DIY 2DOF Motion Platform for MSFS2024 + VR

A 2-axis (pitch + roll) motion platform controlled by a Teensy 4.0, driven by two CL57T closed-loop stepper drivers, with MPU6050 IMU for auto-calibration and VR motion compensation.

## Features

- Reads pitch and roll from **MSFS2024** via SimConnect at 50 Hz
- Controls two **CL57T** stepper drivers via AccelStepper (smooth acceleration)
- **Auto-calibrates** on power-on using MPU6050 accelerometer (levels the platform)
- Sends real IMU orientation back to PC for **VR motion compensation** (UDP)
- Safe serial timeout: motors return to center and de-energize after 2 s without data
- Configurable travel limits, scaling, and baud rate

---

## Hardware

| Component | Quantity | Notes |
|---|---|---|
| Teensy 4.0 | 1 | 3.3 V logic — connects directly to CL57T |
| MPU6050 breakout | 1 | GY-521 module with onboard 4.7 kΩ pullups |
| CL57T stepper driver | 2 | One for roll, one for pitch |
| Stepper motor | 2 | Matched to your CL57T configuration |
| Power supply 24–48 V DC | 1 | For stepper motors |
| USB cable | 1 | Teensy to PC |

---

## Wiring Diagram

```
                         TEENSY 4.0
                       ┌─────────────┐
                USB ──►│ USB         │◄──── PC (runs MSFS2024)
                       │             │
               GND ────│ GND         │
             3V3 ────│ 3V3         │──► MPU6050  VCC
                       │             │
           Pin  2 ──────│ ROLL_STEP   │──────────────────────► CL57T ROLL   PUL+
           Pin  3 ──────│ ROLL_DIR    │──────────────────────► CL57T ROLL   DIR+
           Pin  4 ──────│ PITCH_STEP  │──────────────────────► CL57T PITCH  PUL+
           Pin  5 ──────│ PITCH_DIR   │──────────────────────► CL57T PITCH  DIR+
           Pin  8 ──────│ ESTOP       │──┐  E-Stop Button
           Pin 18 ──────│ SDA (I2C)   │──► MPU6050  SDA           │
           Pin 19 ──────│ SCL (I2C)   │──► MPU6050  SCL       [BUTTON]
           Pin 13 ──────│ LED         │    (built-in status LED)   │
               GND ─────│ GND         │──────────────────────────┘
                       └─────────────┘


     CL57T — ROLL axis                   CL57T — PITCH axis
    ┌──────────────────┐                ┌──────────────────┐
    │ PUL+ ◄── Pin 2   │                │ PUL+ ◄── Pin 4   │
    │ PUL- ◄── GND     │                │ PUL- ◄── GND     │
    │ DIR+ ◄── Pin 3   │                │ DIR+ ◄── Pin 5   │
    │ DIR- ◄── GND     │                │ DIR- ◄── GND     │
    │ ENA+ ◄── nicht   │                │ ENA+ ◄── nicht   │
    │          belegt  │                │          belegt  │
    │                  │                │                  │
    │ VDC+ ◄── PSU +   │                │ VDC+ ◄── PSU +   │
    │ VDC- ◄── PSU -   │                │ VDC- ◄── PSU -   │
    │ A+/A- ──► Motor  │                │ A+/A- ──► Motor  │
    │ B+/B- ──► Coils  │                │ B+/B- ──► Coils  │
    └──────────────────┘                └──────────────────┘


                      MPU6050  (GY-521 breakout)
                       ┌──────────┐
     Teensy 3V3 ───────│ VCC      │
     Teensy GND ───────│ GND      │
     Teensy Pin 18 ────│ SDA      │  (4.7 kΩ pullup on breakout board)
     Teensy Pin 19 ────│ SCL      │  (4.7 kΩ pullup on breakout board)
     GND ──────────────│ AD0      │  → I2C address 0x68
                       └──────────┘
```

> **CL57T signal notes**
> - Direct connection from Teensy 3.3 V GPIO to CL57T inputs — **no level shifter required.** Verified by the original reference project (level shifter in that BOM is only for the 5 V LED strip).
> - `PUL-` and `DIR-` on both drivers share the **same GND** rail as the Teensy.
> - **ENA is not connected.** When ENA is left unconnected, the CL57T is permanently enabled — motors hold position at all times. This is the same approach as the reference project.

---

## Software Setup

### 1. Teensy Firmware

**Required libraries** (install via Arduino IDE → Library Manager):

| Library | Notes |
|---|---|
| `AccelStepper` ≥ 1.64 | Motor control with acceleration |
| `Adafruit MPU6050` ≥ 2.2 | Installs `Adafruit Unified Sensor` automatically |

**Board setup:**
1. Install [Teensyduino](https://www.pjrc.com/teensy/teensyduino.html)
2. Select board: **Teensy 4.0**
3. Open `Teensy/Motion_Platform/Motion_Platform.ino`
4. Flash to the Teensy

### 2. Python Connector

**Requirements:** Python ≥ 3.8 (Windows only)

```bash
pip install SimConnect pyserial
```

> `mmap` is part of the Python standard library — no extra install needed.

**Run:**

```bash
python PC/MSFS_Connector.py
```

---

## Configuration

### Firmware (`Motion_Platform.ino`)

| `#define` | Default | Description |
|---|---|---|
| `SERIAL_BAUD` | `115200` | Serial baud rate |
| `SERIAL_TIMEOUT_MS` | `2000` | ms without data before motors de-energize |
| `STEPS_PER_DEGREE` | `100.0` | Motor steps per degree of platform movement — **tune after assembly** |
| `MAX_ROLL_DEG` | `20.0` | Software travel limit for roll axis (degrees) |
| `MAX_PITCH_DEG` | `15.0` | Software travel limit for pitch axis (degrees) |
| `MAX_SPEED` | `10000.0` | Steps/sec |
| `ACCELERATION` | `8000.0` | Steps/sec² |
| `CAL_DEADBAND_DEG` | `0.5` | Calibration finishes when IMU is within ±0.5° of level |
| `ESTOP_PIN` | `8` | Emergency stop button pin (button connects pin to GND) |

### Python (`MSFS_Connector.py`)

| Variable | Default | Description |
|---|---|---|
| `COM_PORT` | `"COM8"` | Teensy serial port — check Device Manager |
| `BAUD_RATE` | `115200` | Must match firmware |
| `UDP_PORT` | `4242` | Port for VR motion compensation tool |
| `UPDATE_HZ` | `50` | MSFS poll and serial send rate |
| `MAX_ROLL` | `20.0` | Hard cap before sending to Teensy |
| `MAX_PITCH` | `15.0` | Hard cap before sending to Teensy |
| `SMOOTH_ALPHA` | `0.3` | EMA smoothing: `0.0` = heavy, `1.0` = raw |

---

## Status LED (Pin 13)

| LED behaviour | State |
|---|---|
| Rapid blink | MPU6050 not found — check I2C wiring |
| Slow blink (0.5 Hz) | Calibration in progress |
| Solid ON | Running — receiving MSFS data |

---

## VR Motion Compensation

### Setup for Oculus Rift S + MSFS2024 (MS Store, no SteamVR)

The Rift S runs via the **Oculus PC software → Oculus OpenXR runtime**. MSFS2024 from the MS Store uses OpenXR natively — **no SteamVR required**.

**Tool: [OpenXR Motion Compensation (OXRMC)](https://github.com/BuzzteeBear/OpenXR-MotionCompensation)**

OXRMC is an OpenXR API layer that intercepts calls between MSFS2024 and the Oculus runtime. The Python script feeds real platform orientation (from the MPU6050) directly into OXRMC via a **Windows shared memory** — no physical controller on the platform needed.

### How it works

```
MPU6050 → Teensy → Serial → MSFS_Connector.py → Shared Memory (motionRigPose)
                                                         ↓
                                                      OXRMC reads
                                                         ↓
                                              Oculus OpenXR Runtime
                                                         ↓
                                                    MSFS2024 VR view
                                               (platform motion cancelled)
```

### OXRMC Installation & Configuration

1. Download and install OXRMC from the [GitHub releases page](https://github.com/BuzzteeBear/OpenXR-MotionCompensation/releases)
2. Open the OXRMC config file:
   ```
   %LOCALAPPDATA%\OpenXR-MotionCompensation\OpenXR-MotionCompensation.ini
   ```
3. Set the tracker type to `flypt`:
   ```ini
   [tracker]
   type = flypt
   ```
4. Save and restart OXRMC

The `flypt` tracker type tells OXRMC to read from the `Local\motionRigPose` shared memory — exactly what `MSFS_Connector.py` writes.

### Shared Memory Format

The Python script writes a 48-byte Windows named MMF (`Local\motionRigPose`) in FlyPT Mover format:

| Field | Type | Value | Unit |
|---|---|---|---|
| sway | float64 | 0.0 | mm |
| surge | float64 | 0.0 | mm |
| heave | float64 | 0.0 | mm |
| yaw | float64 | 0.0 | degrees |
| pitch | float64 | IMU pitch | degrees |
| roll | float64 | IMU roll | degrees |

> If OXRMC shows pitch and roll **swapped**, exchange the last two fields in `_pack_mmf()` in `MSFS_Connector.py`.

---

## Startup Sequence

1. Power on the motor PSU (24–48 V)
2. Connect Teensy via USB to PC
3. Teensy boots → LED blinks slowly → calibration runs
4. Platform automatically levels itself using MPU6050 (both motors nudge to 0°)
5. LED turns solid → Teensy is ready
6. Start MSFS2024 and load a flight
7. Run `python PC/MSFS_Connector.py`
8. Platform responds to aircraft pitch and roll

---

## Tuning `STEPS_PER_DEGREE`

After assembly:

1. In MSFS, hold the aircraft level (0° pitch, 0° roll)
2. Manually command the platform via Serial Monitor: send `"10.0,0.0\n"`
3. Measure the actual platform roll angle with a level/protractor
4. Adjust: `STEPS_PER_DEGREE = (1000 steps sent) / (measured degrees)`
5. Repeat for pitch axis with `"0.0,10.0\n"`

---

## Troubleshooting

| Symptom | Likely cause | Fix |
|---|---|---|
| LED blinks rapidly on boot | MPU6050 not detected | Check SDA/SCL/VCC/GND wiring; confirm I2C address is 0x68 (AD0 → GND) |
| Calibration never finishes | Platform can't reach level | Check mechanical range; reduce `CAL_DEADBAND_DEG` to 1.0 temporarily |
| Motor rotates wrong direction | Coil wiring or DIR logic | Swap A+/A- motor wires, or negate `STEPS_PER_DEGREE` for that axis |
| "SimConnect connection failed" | MSFS not running | Start MSFS first, then run the Python script |
| Platform over-travels | `STEPS_PER_DEGREE` too high | Reduce it, or lower `MAX_ROLL_DEG`/`MAX_PITCH_DEG` |
| Jerky motion | Smoothing too low | Increase `SMOOTH_ALPHA` in Python or reduce `ACCELERATION` in firmware |

---

## File Structure

```
DIY_Motion_Plattform/
├── Teensy/
│   └── Motion_Platform/
│       └── Motion_Platform.ino   ← Teensy 4.0 firmware
├── PC/
│   └── MSFS_Connector.py         ← Python MSFS connector + UDP forwarder
├── ReferenceCode/                ← Original reference project (do not modify)
└── README.md
```

---

## License

MIT — see `LICENSE` file.
