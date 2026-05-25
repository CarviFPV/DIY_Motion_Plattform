"""
DIY 2DOF Motion Platform - PC Connector
Reads pitch/roll from MSFS2024 via SimConnect, sends to Teensy via serial.
Receives actual platform orientation from Teensy (MPU6050) and writes it to
a Windows shared memory (Memory-Mapped File) for OXRMC motion compensation.

Requirements:
    pip install SimConnect pyserial

VR Motion Compensation (no SteamVR required):
    Tool : OpenXR Motion Compensation (OXRMC)
           https://github.com/BuzzteeBear/OpenXR-MotionCompensation
    Setup: In OXRMC config set  type = flypt  in the [tracker] section.
           OXRMC reads the shared memory this script writes automatically.
"""

import math
import mmap
import queue
import struct
import threading
import time

import serial
from SimConnect import SimConnect, AircraftRequests

# ============================================================
#  Configuration — edit to match your setup
# ============================================================
COM_PORT        = "COM8"    # Teensy USB serial port (check Device Manager)
BAUD_RATE       = 115200
UPDATE_HZ       = 50        # MSFS poll and serial send rate
MAX_ROLL        = 20.0      # degrees, hard cap matching Teensy firmware limit
MAX_PITCH       = 15.0      # degrees, hard cap matching Teensy firmware limit
SMOOTH_ALPHA    = 0.3       # EMA for MSFS data: 0.0 = heavy smooth, 1.0 = raw
RECONNECT_DELAY = 3.0       # seconds between reconnect attempts
# ============================================================

# FlyPT Mover memory-mapped file — OXRMC reads this with  type = flypt
_MMF_NAME = "Local\\motionRigPose"
_MMF_SIZE = 48  # 6 × float64: sway, surge, heave, yaw, pitch, roll

serial_queue: queue.Queue = queue.Queue(maxsize=5)
oxrmc_queue:  queue.Queue = queue.Queue(maxsize=20)


def _clamp(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))


def _pack_mmf(roll_deg: float, pitch_deg: float) -> bytes:
    """Pack platform orientation into FlyPT shared-memory format.

    Layout: sway(mm), surge(mm), heave(mm), yaw(deg), pitch(deg), roll(deg)
    2DOF platform: translation and yaw are always zero.
    If OXRMC shows roll/pitch swapped, exchange the last two arguments.
    """
    return struct.pack("6d", 0.0, 0.0, 0.0, 0.0, pitch_deg, roll_deg)


# --------------------------------------------------------
#  Serial thread — owns the pyserial connection
# --------------------------------------------------------
class SerialThread(threading.Thread):
    def __init__(self):
        super().__init__(daemon=True, name="SerialThread")

    def run(self):
        while True:
            try:
                ser = serial.Serial(COM_PORT, BAUD_RATE, timeout=0.05)
                time.sleep(2.0)  # wait for Teensy DTR reset
                print(f"[Serial] Connected on {COM_PORT} @ {BAUD_RATE}")
                rx_buf = ""

                while True:
                    # --- Write path: send MSFS data to Teensy ---
                    try:
                        roll, pitch = serial_queue.get_nowait()
                        ser.write(f"{roll:.2f},{pitch:.2f}\n".encode())
                    except queue.Empty:
                        pass

                    # --- Read path: receive IMU data from Teensy ---
                    waiting = ser.in_waiting
                    if waiting:
                        rx_buf += ser.read(waiting).decode(errors="replace")
                        while "\n" in rx_buf:
                            line, rx_buf = rx_buf.split("\n", 1)
                            line = line.strip()
                            if line.startswith("IMU:"):
                                try:
                                    parts = line[4:].split(",")
                                    imu_roll  = float(parts[0])
                                    imu_pitch = float(parts[1])
                                    # Drop stale data; prefer fresh
                                    try:
                                        oxrmc_queue.put_nowait((imu_roll, imu_pitch))
                                    except queue.Full:
                                        try:
                                            oxrmc_queue.get_nowait()
                                        except queue.Empty:
                                            pass
                                        oxrmc_queue.put_nowait((imu_roll, imu_pitch))
                                except (ValueError, IndexError):
                                    pass  # malformed IMU line — ignore

            except serial.SerialException as exc:
                print(f"[Serial] Error: {exc}. Retrying in {RECONNECT_DELAY:.0f}s...")
                time.sleep(RECONNECT_DELAY)
            except Exception as exc:
                print(f"[Serial] Unexpected error: {exc}. Retrying...")
                time.sleep(RECONNECT_DELAY)


# --------------------------------------------------------
#  OXRMC thread — writes IMU data to Windows shared memory
# --------------------------------------------------------
class OXRMCThread(threading.Thread):
    """Writes actual platform orientation to a Windows named Memory-Mapped File.

    OXRMC (OpenXR Motion Compensation) reads this file when configured with
    tracker type 'flypt'. No SteamVR required — works directly with the
    Oculus OpenXR runtime used by MSFS2024 and the Rift S.

    OXRMC config location:
        %LOCALAPPDATA%\\OpenXR-MotionCompensation\\OpenXR-MotionCompensation.ini
    Required setting:
        [tracker]
        type = flypt
    """

    def __init__(self):
        super().__init__(daemon=True, name="OXRMCThread")

    def run(self):
        try:
            mm = mmap.mmap(-1, _MMF_SIZE, tagname=_MMF_NAME)
        except OSError as exc:
            print(f"[OXRMC] Could not create shared memory '{_MMF_NAME}': {exc}")
            print("[OXRMC] Make sure you are running on Windows.")
            return

        # Write zeros so OXRMC sees a valid (neutral) pose immediately
        mm.seek(0)
        mm.write(_pack_mmf(0.0, 0.0))

        print(f"[OXRMC] Shared memory active → '{_MMF_NAME}'")
        print( "[OXRMC] Set  type = flypt  in OXRMC's [tracker] config section.")

        while True:
            imu_roll, imu_pitch = oxrmc_queue.get()  # blocks until data arrives
            mm.seek(0)
            mm.write(_pack_mmf(imu_roll, imu_pitch))


# --------------------------------------------------------
#  SimConnect helpers
# --------------------------------------------------------
def connect_simconnect():
    """Block until MSFS is running and SimConnect connects."""
    while True:
        try:
            sm = SimConnect()
            aq = AircraftRequests(sm, _time=10)
            print("[MSFS] Connected to SimConnect")
            return sm, aq
        except Exception as exc:
            print(f"[MSFS] Connection failed ({exc}). Retrying in {RECONNECT_DELAY:.0f}s...")
            time.sleep(RECONNECT_DELAY)


# --------------------------------------------------------
#  Main loop
# --------------------------------------------------------
def main():
    print("DIY Motion Platform - MSFS Connector")
    print(f"  Serial : {COM_PORT} @ {BAUD_RATE}")
    print(f"  OXRMC  : {_MMF_NAME}  (type = flypt)")
    print(f"  Rate   : {UPDATE_HZ} Hz | Roll ±{MAX_ROLL}° | Pitch ±{MAX_PITCH}°")
    print()

    sm, aq = connect_simconnect()

    SerialThread().start()
    OXRMCThread().start()

    roll_smooth  = 0.0
    pitch_smooth = 0.0
    interval     = 1.0 / UPDATE_HZ

    while True:
        t_start = time.monotonic()

        try:
            raw_pitch = aq.get("PLANE_PITCH_DEGREES") or 0.0
            raw_roll  = aq.get("PLANE_BANK_DEGREES")  or 0.0

            # SimConnect returns radians; convert and invert sign convention
            pitch_deg = float(raw_pitch) * (-180.0 / math.pi)
            roll_deg  = float(raw_roll)  * (-180.0 / math.pi)

            # Exponential moving average to smooth sim data
            pitch_smooth = SMOOTH_ALPHA * pitch_deg  + (1.0 - SMOOTH_ALPHA) * pitch_smooth
            roll_smooth  = SMOOTH_ALPHA * roll_deg   + (1.0 - SMOOTH_ALPHA) * roll_smooth

            roll_out  = _clamp(roll_smooth,  MAX_ROLL)
            pitch_out = _clamp(pitch_smooth, MAX_PITCH)

            # Drop oldest packet if queue full (prefer fresh data)
            try:
                serial_queue.put_nowait((roll_out, pitch_out))
            except queue.Full:
                try:
                    serial_queue.get_nowait()
                except queue.Empty:
                    pass
                serial_queue.put_nowait((roll_out, pitch_out))

        except Exception as exc:
            print(f"[MSFS] Read error: {exc}. Reconnecting...")
            sm, aq = connect_simconnect()

        elapsed    = time.monotonic() - t_start
        sleep_time = interval - elapsed
        if sleep_time > 0:
            time.sleep(sleep_time)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\n[Main] Stopped by user.")
