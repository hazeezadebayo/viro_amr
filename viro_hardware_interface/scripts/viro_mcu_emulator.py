import os
import pty
import time
import math
import select
import sys

class ViroMcuEmulator:
    def __init__(self):
        # Physical Parameters (matching Viro URDF)
        self.wheel_radius = 0.0325
        self.wheel_separation = 0.252
        self.ticks_per_rev = 400
        
        # State Variables
        self.left_tick_count = 0.0
        self.right_tick_count = 0.0
        self.v_left = 0.0
        self.v_right = 0.0
        
        # IMU State (Simple Orientation)
        self.yaw = 0.0
        
        # PTY Setup
        self.master, self.slave = pty.openpty()
        self.s_name = os.ttyname(self.slave)
        print(f"\n[Viro MCU Emulator] Virtual Serial Port: {self.s_name}")
        print("[Viro MCU Emulator] Waiting for connection...")

    def update_kinematics(self, dt):
        """Simple differential drive integration."""
        # Calculate distance moved by each wheel in meters
        d_left = self.v_left * dt
        d_right = self.v_right * dt
        
        # Update tick counts
        # (dist / distance_per_rev) * ticks_per_rev
        dist_per_rev = 2.0 * math.pi * self.wheel_radius
        self.left_tick_count += (d_left / dist_per_rev) * self.ticks_per_rev
        self.right_tick_count += (d_right / dist_per_rev) * self.ticks_per_rev
        
        # Update simulated orientation (Yaw)
        # v_ang = (v_r - v_l) / separation
        v_ang = (self.v_right - self.v_left) / self.wheel_separation
        self.yaw += v_ang * dt

    def get_enc_string(self):
        """Format: ENC <left_ticks> <right_ticks>"""
        return f"ENC {int(self.left_tick_count)} {int(self.right_tick_count)}\n"

    def get_imu_string(self):
        """Format: IMU <qx> <qy> <qz> <qw> <gx> <gy> <gz> <ax> <ay> <az>"""
        # Simplified quaternion from yaw
        qz = math.sin(self.yaw / 2.0)
        qw = math.cos(self.yaw / 2.0)
        return f"IMU 0.0 0.0 {qz:.4f} {qw:.4f} 0.0 0.0 0.0 0.0 0.0 0.0\n"

    def process_command(self, line):
        """Expects: CMD <vl> <vr>"""
        try:
            parts = line.split()
            if len(parts) >= 3 and parts[0] == "CMD":
                self.v_left = float(parts[1])
                self.v_right = float(parts[2])
                # print(f"[MCU] Set Speeds: L={self.v_left:.3f} R={self.v_right:.3f}")
        except Exception as e:
            print(f"[MCU] Error parsing CMD: {e}")

    def run(self):
        last_time = time.time()
        buf = ""
        
        try:
            while True:
                current_time = time.time()
                dt = current_time - last_time
                last_time = current_time
                
                # 1. Update Simulation
                self.update_kinematics(dt)
                
                # 2. Check for incoming commands
                r, w, e = select.select([self.master], [], [], 0.01)
                if self.master in r:
                    data = os.read(self.master, 1024).decode()
                    buf += data
                    if "\n" in buf:
                        lines = buf.split("\n")
                        for line in lines[:-1]:
                            self.process_command(line)
                        buf = lines[-1]

                # 3. Send periodic telemetry (~20Hz)
                telemetry = self.get_enc_string() + self.get_imu_string()
                os.write(self.master, telemetry.encode())
                
                time.sleep(0.05)
                
        except KeyboardInterrupt:
            print("\n[Viro MCU Emulator] Stopping...")
        finally:
            os.close(self.master)
            os.close(self.slave)

if __name__ == "__main__":
    emulator = ViroMcuEmulator()
    emulator.run()
