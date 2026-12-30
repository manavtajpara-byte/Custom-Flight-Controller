"""
Bhramaputra 4.0 - Phase 1 Interactive Keyboard Controller
---------------------------------------------------------
Controls the Arduino Nano (phase1_flight_controller.ino) like a game!

Requirements:
    pip install pyserial

Usage:
    python keyboard_controller.py COM3        (replace COM3 with your Arduino port)

Controls:
    W / S       : Forward / Backward (Surge)
    A / D       : Strafe Left / Right (Sway)
    Q / E       : Yaw Left / Right
    R / F       : Ascend / Descend (Heave)
    + / -       : Increase / Decrease thrust power
    SPACE       : Hover / Zero movement (keep auto-stabilize)
    X           : EMERGENCY STOP (all thrusters 1500 us)
    ESC         : Stop thrusters & quit
"""

import sys
import time
import msvcrt
import serial


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else input("Enter Arduino COM port (e.g. COM3): ").strip()
    baud = 115200

    print(f"Connecting to {port} at {baud} baud...")
    ser = serial.Serial(port, baud, timeout=0.05)
    time.sleep(2.2)  # Wait for Arduino Nano auto-reset
    ser.reset_input_buffer()

    power = 150  # Default thrust offset (us), range 50..300
    surge = sway = heave = yaw = 0

    print("\n=== Bhramaputra 4.0 - Keyboard Control Active ===")
    print("  W/S: Surge | A/D: Sway | Q/E: Yaw | R/F: Heave")
    print("  +/-: Power | SPACE: Hover | X: E-STOP | ESC: Quit\n")

    try:
        while True:
            if msvcrt.kbhit():
                ch = msvcrt.getch()
                if ch == b"\x1b":  # ESC
                    ser.write(b"S\n")
                    print("\nExiting safely (all thrusters stopped).")
                    break

                key = ch.decode("utf-8", errors="ignore").lower()
                surge = sway = heave = yaw = 0

                if key == "w":
                    surge = power
                elif key == "s":
                    surge = -power
                elif key == "a":
                    sway = -power
                elif key == "d":
                    sway = power
                elif key == "q":
                    yaw = -power
                elif key == "e":
                    yaw = power
                elif key == "r":
                    heave = power
                elif key == "f":
                    heave = -power
                elif key in ("+", "="):
                    power = min(300, power + 25)
                    print(f"Thrust power: {power} us")
                    continue
                elif key == "-":
                    power = max(50, power - 25)
                    print(f"Thrust power: {power} us")
                    continue
                elif key == " ":
                    ser.write(b"C,0,0,0,0\n")
                    print("Hover (0,0,0,0)")
                    continue
                elif key == "x":
                    ser.write(b"S\n")
                    print("EMERGENCY STOP!")
                    continue
                else:
                    continue

                cmd = f"C,{surge},{sway},{heave},{yaw}\n"
                ser.write(cmd.encode("ascii"))
                print(f"Sent: {cmd.strip()}  (Power={power} us)")

            # Print latest telemetry line if available
            if ser.in_waiting:
                line = ser.readline().decode("utf-8", errors="ignore").strip()
                if line:
                    print(f"  [FC] {line}", end="\r")

            time.sleep(0.02)
    finally:
        ser.write(b"S\n")
        ser.close()


if __name__ == "__main__":
    main()
