"""
One-off ESC bench test script for ArduPilot / PX4 over MAVLink (USB).
Commands a single motor (target RPM via closed-loop PI, or direct throttle %),
reads RPM + current draw, and logs everything to CSV.

Usage:
    python esc_bench.py --port COM5 --motor 1
"""

import argparse
import csv
import signal
import sys
import threading
import time
from datetime import datetime
from pymavlink import mavutil


class EscBench:
    def __init__(self, port: str, baud: int, motor_id: int, max_throttle: float,
                 kp: float, ki: float, csv_path: str):
        self.port = port
        self.baud = baud
        self.motor_id = motor_id
        self.max_throttle = max_throttle
        self.kp = kp
        self.ki = ki
        self.csv_path = csv_path

        self.master = None
        self.running = True
        self.lock = threading.Lock()

        # Control state
        self.mode = "idle"  # "idle", "rpm", "throttle"
        self.target_rpm = 0.0
        self.throttle_pct = 0.0
        self.integral = 0.0

        # Telemetry state
        self.actual_rpm = 0.0
        self.esc_current_a = 0.0
        self.esc_voltage_v = 0.0
        self.fc_current_a = 0.0
        self.fc_voltage_v = 0.0

    def connect(self):
        print(f"Connecting to {self.port} (baud {self.baud})...")
        self.master = mavutil.mavlink_connection(self.port, baud=self.baud)
        hb = self.master.wait_heartbeat(timeout=10)
        if not hb:
            raise TimeoutError("No MAVLink heartbeat received. Check COM port / USB cable.")
        print(f"Connected! System {self.master.target_system}, Component {self.master.target_component}")

        # Request ESC_TELEMETRY_1_TO_4 (msg 11030) and BATTERY_STATUS (msg 147) at 20 Hz
        for msg_id, hz in [(11030, 20), (147, 20), (11031, 20), (11032, 20)]:
            self.master.mav.command_long_send(
                self.master.target_system,
                self.master.target_component,
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                0,
                msg_id,
                int(1_000_000 / hz),
                0, 0, 0, 0, 0,
            )

    def send_motor_throttle(self, throttle_pct: float, timeout_s: float = 2.0):
        """Send MAV_CMD_DO_MOTOR_TEST. Short timeout_s ensures motor stops if script dies."""
        throttle_pct = max(0.0, min(self.max_throttle, throttle_pct))
        self.master.mav.command_long_send(
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_CMD_DO_MOTOR_TEST,
            0,
            float(self.motor_id),  # param1: motor instance (1-indexed)
            0.0,                   # param2: throttle type (0 = %)
            float(throttle_pct),   # param3: throttle value
            float(timeout_s),      # param4: timeout in seconds
            1.0,                   # param5: motor count
            0.0,                   # param6: test order (0 = default)
            0.0,
        )

    def stop_motor(self):
        with self.lock:
            self.mode = "idle"
            self.target_rpm = 0.0
            self.throttle_pct = 0.0
            self.integral = 0.0
        if self.master:
            self.send_motor_throttle(0.0, timeout_s=0.1)

    def telemetry_loop(self):
        idx = self.motor_id - 1
        while self.running:
            msg = self.master.recv_match(
                type=["ESC_TELEMETRY_1_TO_4", "ESC_TELEMETRY_5_TO_8", "BATTERY_STATUS"],
                blocking=True,
                timeout=0.1,
            )
            if not msg:
                continue
            mtype = msg.get_type()
            with self.lock:
                if mtype == "ESC_TELEMETRY_1_TO_4" and 0 <= idx < 4:
                    self.actual_rpm = float(msg.rpm[idx])
                    self.esc_current_a = float(msg.current[idx]) / 100.0  # cA -> A
                    self.esc_voltage_v = float(msg.voltage[idx]) / 100.0  # cV -> V
                elif mtype == "ESC_TELEMETRY_5_TO_8" and 4 <= idx < 8:
                    i = idx - 4
                    self.actual_rpm = float(msg.rpm[i])
                    self.esc_current_a = float(msg.current[i]) / 100.0
                    self.esc_voltage_v = float(msg.voltage[i]) / 100.0
                elif mtype == "BATTERY_STATUS":
                    if msg.current_battery != -1:
                        self.fc_current_a = float(msg.current_battery) / 100.0  # 10mA -> A
                    if msg.voltages and msg.voltages[0] != 65535:
                        self.fc_voltage_v = float(msg.voltages[0]) / 1000.0     # mV -> V

    def control_and_log_loop(self):
        dt = 0.1  # 10 Hz
        with open(self.csv_path, "w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow([
                "timestamp", "mode", "target_rpm", "actual_rpm",
                "throttle_pct", "esc_current_a", "fc_current_a",
                "esc_voltage_v", "fc_voltage_v"
            ])

            tick = 0
            while self.running:
                t0 = time.monotonic()
                with self.lock:
                    mode = self.mode
                    target_rpm = self.target_rpm
                    actual_rpm = self.actual_rpm

                    if mode == "rpm":
                        err = target_rpm - actual_rpm
                        self.integral = max(-20.0, min(20.0, self.integral + err * dt))
                        self.throttle_pct = max(
                            0.0,
                            min(self.max_throttle, self.kp * err + self.ki * self.integral)
                        )
                    elif mode == "idle":
                        self.throttle_pct = 0.0

                    throttle = self.throttle_pct
                    esc_i = self.esc_current_a
                    fc_i = self.fc_current_a
                    esc_v = self.esc_voltage_v
                    fc_v = self.fc_voltage_v

                if mode != "idle":
                    self.send_motor_throttle(throttle, timeout_s=2.0)

                writer.writerow([
                    datetime.now().isoformat(timespec="milliseconds"),
                    mode,
                    f"{target_rpm:.0f}",
                    f"{actual_rpm:.0f}",
                    f"{throttle:.2f}",
                    f"{esc_i:.2f}",
                    f"{fc_i:.2f}",
                    f"{esc_v:.2f}",
                    f"{fc_v:.2f}",
                ])
                f.flush()

                tick += 1
                if tick % 5 == 0:  # Print live status every 0.5s
                    v = fc_v or esc_v
                    sys.stdout.write(
                        f"\r[{mode.upper():8s}] Target: {target_rpm:6.0f} RPM | "
                        f"Actual: {actual_rpm:6.0f} RPM | Thr: {throttle:5.1f}% | "
                        f"ESC: {esc_i:5.2f}A | FC: {fc_i:5.2f}A | {v:5.2f}V   "
                    )
                    sys.stdout.flush()

                elapsed = time.monotonic() - t0
                if elapsed < dt:
                    time.sleep(dt - elapsed)

    def run(self):
        self.connect()
        t_telem = threading.Thread(target=self.telemetry_loop, daemon=True)
        t_ctrl = threading.Thread(target=self.control_and_log_loop, daemon=True)
        t_telem.start()
        t_ctrl.start()

        print(f"\nLogging to: {self.csv_path}")
        print("Commands:")
        print("  <number>   -> Set target RPM (e.g. '5000')")
        print("  t <pct>    -> Set direct throttle % (e.g. 't 15')")
        print("  s          -> Print current live telemetry")
        print("  0 / stop   -> Stop motor")
        print("  q          -> Quit (stops motor)\n")

        try:
            while self.running:
                cmd = input("> ").strip().lower()
                if not cmd:
                    continue
                if cmd in ("q", "quit", "exit"):
                    break
                elif cmd in ("0", "stop"):
                    self.stop_motor()
                    print("Motor stopped.")
                elif cmd == "s":
                    with self.lock:
                        print(
                            f"Mode={self.mode} | Target={self.target_rpm:.0f} RPM | "
                            f"Actual={self.actual_rpm:.0f} RPM | Thr={self.throttle_pct:.1f}% | "
                            f"ESC_I={self.esc_current_a:.2f}A | FC_I={self.fc_current_a:.2f}A | "
                            f"V={self.fc_voltage_v or self.esc_voltage_v:.2f}V"
                        )
                elif cmd.startswith("t "):
                    try:
                        pct = float(cmd.split()[1])
                        with self.lock:
                            self.mode = "throttle"
                            self.target_rpm = 0.0
                            self.throttle_pct = max(0.0, min(self.max_throttle, pct))
                        print(f"Throttle set to {self.throttle_pct:.1f}%")
                    except ValueError:
                        print("Usage: t <percent>")
                else:
                    try:
                        rpm = float(cmd)
                        if rpm <= 0:
                            self.stop_motor()
                            print("Motor stopped.")
                        else:
                            with self.lock:
                                self.mode = "rpm"
                                self.target_rpm = rpm
                            print(f"Target RPM set to {rpm:.0f}")
                    except ValueError:
                        print("Unknown command. Enter RPM, 't <pct>', 's', 'stop', or 'q'.")
        finally:
            self.running = False
            self.stop_motor()
            print("Motor stopped. Exiting.")


def main():
    parser = argparse.ArgumentParser(description="ESC Bench Test (MAVLink)")
    parser.add_argument("--port", required=True, help="Serial port (e.g. COM5 or /dev/ttyACM0)")
    parser.add_argument("--baud", type=int, default=115200, help="Baud rate (default: 115200)")
    parser.add_argument("--motor", type=int, default=1, help="Motor number 1-8 (default: 1)")
    parser.add_argument("--max-throttle", type=float, default=60.0, help="Max throttle %% cap (default: 60)")
    parser.add_argument("--kp", type=float, default=0.002, help="RPM PI proportional gain")
    parser.add_argument("--ki", type=float, default=0.001, help="RPM PI integral gain")
    parser.add_argument("--out", default=None, help="Output CSV path")
    args = parser.parse_args()

    csv_path = args.out or f"esc_log_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv"
    bench = EscBench(args.port, args.baud, args.motor, args.max_throttle, args.kp, args.ki, csv_path)

    def handle_sigint(sig, frame):
        bench.running = False
        bench.stop_motor()
        sys.exit(0)

    signal.signal(signal.SIGINT, handle_sigint)
    bench.run()


if __name__ == "__main__":
    main()
