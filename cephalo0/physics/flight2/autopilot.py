"""Glue between the plant (sensor and command dictionaries) and the plain-float controller of flight2/controller.py.  Runs the controller every 2 ms (500 Hz) on the latest sensor values.
This is the firmware's main loop as the plant sees it: sensors in (IMU, flow, range), ESC speed commands and stage servo goals out."""
import math, os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path: sys.path.insert(0, HERE)
import controller as C


class Autopilot:
    def __init__(self, cmd=None, torque_limit=3.6, servo_speed=270.0):
        self.s = C.State(); self.cmd = cmd or dict(pos=(0.0, 0.0), z=1.0, psi=0.0, land=False)
        self.torque_limit = torque_limit; self.servo_speed = servo_speed; self.n = 0
        self.diag = None; self.out = (0.0, 0.0, 0.0, 0.0)

    def preflight(self, p_rest, T=1.0, chunk=0.002):
        """power-on calibration in ball mode: step a plant at rest (rotors stopped) for T seconds, average the IMU samples (one per 2 ms controller tick) and hand the means to controller.calibrate()."""
        g = [0.0, 0.0, 0.0]; a = [0.0, 0.0, 0.0]; k = 0
        for i in range(int(round(T / chunk))):
            s = p_rest.step(chunk, {})
            for j in range(3): g[j] += float(s["imu"]["gyro"][j]); a[j] += float(s["imu"]["accel"][j])
            k += 1
        C.calibrate(self.s, [x / k for x in g], [x / k for x in a])
        return [x / k for x in g], [x / k for x in a]

    def tick(self, R):
        s = R.sens
        gyro = tuple(float(x) for x in s["imu"]["gyro"]); acc = tuple(float(x) for x in s["imu"]["accel"])
        fl = s["flow"]; flow = (float(fl["v_body"][0]), float(fl["v_body"][1])); rg = s["range"]
        omA, omB, cgx, cgy, diag = C.update(self.s, gyro, flow, bool(fl["valid"]), float(rg["m"]), bool(rg["valid"]), acc, self.cmd, 0.002)
        ax, ay = C.stage_angles(cgx, cgy)
        self.diag = diag; self.out = (omA, omB, cgx, cgy); self.n += 1
        for g, om in (("A", omA), ("B", omB)):
            R.esc_cmd[g] = dict(mode=1, omega_cmd=om, torque_limit=self.torque_limit, arm=True)
        return dict(servo={"steer.x": dict(goal_deg=math.degrees(ax), speed_dps=self.servo_speed, enable=True), "steer.y": dict(goal_deg=math.degrees(ay), speed_dps=self.servo_speed, enable=True)})
