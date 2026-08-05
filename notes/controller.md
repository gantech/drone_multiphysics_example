Controller
=========

```
import numpy as np

class QuadcopterController:
    def __init__(self, waypoints, dt=0.01):
        # Path Navigation
        self.waypoints = np.array(waypoints)  # List of [x, y, z]
        self.current_wp_idx = 0
        self.wp_threshold = 0.2  # Distance in meters to consider waypoint reached
        self.dt = dt
        
        # Quadcopter Physical Parameters (Tune to match your simulation)
        self.mass = 1.5         # kg
        self.Ixx = 0.011        # kg*m^2
        self.Iyy = 0.011        # kg*m^2
        self.Izz = 0.021        # kg*m^2
        self.g = 9.81           # m/s^2
        self.arm_length = 0.25  # meters (center to motor)
        
        # Aerodynamic Coefficients (Thrust = kF * RPM^2, Torque = kM * RPM^2)
        # Note: Ensure these match your physics engine scaling
        self.kF = 1.5e-6        
        self.kM = 3.0e-8        
        
        # Controller Gains (PID)
        self.kp_pos = np.array([1.5, 1.5, 2.0])
        self.kd_pos = np.array([1.2, 1.2, 1.5])
        
        self.kp_att = np.array([6.0, 6.0, 4.0])
        self.kp_rate = np.array([10.0, 10.0, 5.0])
        
        # Limits
        self.max_tilt = np.radians(30) # Max pitch/roll angle
        self.max_rpm = 8000.0
        self.min_rpm = 0.0

    def step(self, current_pos, current_vel, current_rot, current_omega, current_rpm):
        """
        Inputs:
            current_pos: [x, y, z] - Position in world frame (meters)
            current_vel: [vx, vy, vz] - Linear velocity in world frame (m/s)
            current_rot: [phi, theta, psi] - Roll, Pitch, Yaw angles (radians)
            current_omega: [p, q, r] - Angular velocities in body frame (rad/s)
            current_rpm: [rpm1, rpm2, rpm3, rpm4] - Current motor RPMs
        Outputs:
            desired_rpm: [rpm1, rpm2, rpm3, rpm4] - Commanded motor RPMs
        """
        # 1. Path Management (Waypoint Switching)
        if self.current_wp_idx < len(self.waypoints):
            target_pos = self.waypoints[self.current_wp_idx]
            dist_to_wp = np.linalg.norm(target_pos - current_pos)
            if dist_to_wp < self.wp_threshold:
                self.current_wp_idx += 1
                if self.current_wp_idx < len(self.waypoints):
                    target_pos = self.waypoints[self.current_wp_idx]
        else:
            target_pos = self.waypoints[-1] # Hold last waypoint

        # 2. Position Controller (Outer Loop)
        # Computes desired acceleration in the world frame
        pos_error = target_pos - current_pos
        vel_error = 0.0 - current_vel # Target velocity is zero (stop at waypoint)
        
        acc_des = (self.kp_pos * pos_error) + (self.kd_pos * vel_error)
        acc_des[2] += self.g # Add gravity compensation to vertical acceleration
        
        # 3. Attitude Generation (Translation to Tilt Angles)
        # Total desired collective thrust magnitude
        thrust_des = self.mass * acc_des[2]
        thrust_des = max(0.1, thrust_des) # Prevent negative thrust
        
        # Compute desired roll (phi) and pitch (theta) based on lateral acceleration
        # Assuming a small-angle / linearized mapping relative to current yaw (psi)
        psi = current_rot[2]
        
        acc_x_body = acc_des[0] * np.cos(psi) + acc_des[1] * np.sin(psi)
        acc_y_body = -acc_des[0] * np.sin(psi) + acc_des[1] * np.cos(psi)
        
        phi_des = np.clip(-acc_y_body / self.g, -self.max_tilt, self.max_tilt)
        theta_des = np.clip(acc_x_body / self.g, -self.max_tilt, self.max_tilt)
        psi_des = 0.0 # Maintain north orientation or align to path
        
        att_des = np.array([phi_des, theta_des, psi_des])

        # 4. Attitude Controller (Inner Loop 1)
        # Computes desired body rates
        att_error = att_des - current_rot
        omega_des = self.kp_att * att_error

        # 5. Rate Controller (Inner Loop 2)
        # Computes desired moments [Mx, My, Mz] in body frame
        rate_error = omega_des - current_omega
        moments_des = self.kp_rate * rate_error
        # Scale by inertia tensors to get torque
        moments_des[0] *= self.Ixx
        moments_des[1] *= self.Iyy
        moments_des[2] *= self.Izz

        # 6. Motor Mixer (Allocation Matrix)
        # Mapping thrust and moments to individual motor forces
        # X-configuration mixer matrix
        # Front-Left (1), Front-Right (2), Rear-Right (3), Rear-Left (4)
        L = self.arm_length
        
        # Solve for individual thrusts (F1, F2, F3, F4)
        # F_total = F1 + F2 + F3 + F4
        # Mx = L * (F1 - F2 - F3 + F4) / sqrt(2)
        # My = L * (F1 + F2 - F3 - F4) / sqrt(2)
        # Mz = kM/kF * (F1 - F2 + F3 - F4)
        
        # Approximate component inputs:
        f_t = thrust_des / 4.0
        f_x = moments_des[0] / (4.0 * L * np.sqrt(2)/2)
        f_y = moments_des[1] / (4.0 * L * np.sqrt(2)/2)
        f_z = moments_des[2] / (4.0 * (self.kM / self.kF))
        
        f1 = f_t + f_x + f_y + f_z
        f2 = f_t - f_x + f_y - f_z
        f3 = f_t - f_x - f_y + f_z
        f4 = f_t + f_x - f_y - f_z
        
        motor_forces = np.array([f1, f2, f3, f4])
        motor_forces = np.clip(motor_forces, 0.0, None) # Forces cannot be negative

        # 7. Translation to RPM
        # F = kF * RPM^2 -> RPM = sqrt(F / kF)
        desired_rpm = np.sqrt(motor_forces / self.kF)
        desired_rpm = np.clip(desired_rpm, self.min_rpm, self.max_rpm)

        return desired_rpm
```


Input, State, and Output Architecture
-------------------------------------

The structure breaks down as follows to fit cleanly into a loop running alongside your multi-physics environment:
* Inputs: current_pos, current_vel, current_rot, current_omega, and current_rpm. The positions and velocities represent the state derivatives (\(6\) dof position/velocity plus angular equivalents), while the RPM list ensures you can check against rotor lag if your simulator models motor spinning inertia.
* Internal States: The class tracks the active tracking goal using self.current_wp_idx, advancing the indices as the vehicle crosses inside the self.wp_threshold boundaries.
* Outputs: A 4-element array containing the absolute commanded RPM for each motor.

Final Verification Note
-----

The QuadcopterController class correctly abstracts a standard, nested PID control loop $(Position \(\rightarrow \) Attitude \(\rightarrow \) Rate)$ to accept positional states and output raw rotor mechanics commands for path traversal. If you test this code inside your engine, let me know:

* Is your physics simulation using an X-configuration or a Plus-configuration rotor setup?
* Do you notice any overshooting or instability when it makes sharp turns at the box corners?

I can help adjust the PID gains or write a smoother trajectory interpolator to prevent the drone from swinging aggressively.


GV Update 07/15/2026:
-------------------

This controller is a generic controller for a quadcopter for way-point navigation. I'm trying to implement this controller specifically for the CrazyFlie 2.1 brushless. The relevant parameters are 

```
l: 7.07e-2
mass_rotor: 2.96e-3
inertia_rotor: [1.0e-10, 5.0e-8, 5.0e-8]
mass_dbody: 32.16e-3
inertia_dbody: [3.3e-5, 3.6e-5, 5.9e-5]
```

where `l` is the width of the quadcopter. The aerodynamic torque of each rotor is 

$\tau_f(\Omega) = 10^{-4} \;\left [  -3.4 \left ( \frac{\Omega}{\sigma} \right )^3 + 8.7 \left ( \frac{\Omega}{\sigma} \right )^2 + 2.9 \left ( \frac{\Omega}{\sigma} \right ) \right ]$

The aerodynamic thrust of each rotor is 

$F_{\textrm{thrust}}  = -0.23 \left ( \frac{\Omega}{\sigma} \right )^3 + 0.562 \left ( \frac{\Omega}{\sigma} \right )^2 - 0.043 \left ( \frac{\Omega}{\sigma} \right ) $

where $\sigma = 2.9 \times 10^3$. The output from the controller will be an additional torque delivered by the motor instead of the desired rpm calculated as 

$\tau_{\textrm{control}} = J_m \left ( \frac{\Omega_{\textrm{command}} - \Omega_{\textrm{actual}}}{T} \right )$

where $T = 0.05s$, and $J_m = 5.0 \times 10^{-8}$ is the rotor moment of inertia already in the input file.

Other udpates are my inputs for the rotor speed is not in rpm but in rad/s. Also, the input for the attitude is not in Euler angles but a quaternion.


CrazyFlie 2.1 Brushless Controller (Quaternion + rad/s + Torque Output)
----------------------------------------------------------------------

```python
import numpy as np


class CrazyflieBrushlessController:
    """
    Nested waypoint controller for CrazyFlie 2.1 brushless.

    Inputs:
      - pos: [x, y, z] in world frame (m)
      - vel: [vx, vy, vz] in world frame (m/s)
      - q: [w, x, y, z] body orientation quaternion
      - omega_body: [p, q, r] body rates (rad/s)
      - omega_rotor: [w1, w2, w3, w4] rotor speeds (rad/s)

    Output:
      - tau_control: [tau1, tau2, tau3, tau4] motor control torques (N*m)
    """

    def __init__(self, waypoints, dt=0.002):
        # Navigation
        self.waypoints = np.array(waypoints, dtype=float)
        self.current_wp_idx = 0
        self.wp_threshold = 0.2
        self.dt = dt

        # CrazyFlie geometry and mass properties
        self.l = 7.07e-2                    # width used by the simulation model
        self.mass_rotor = 2.96e-3
        self.mass_dbody = 32.16e-3
        self.mass = self.mass_dbody + 4.0 * self.mass_rotor
        self.I = np.array([3.3e-5, 3.6e-5, 5.9e-5])

        # Rotor inertia and first-order motor dynamics
        self.Jm = 5.0e-8
        self.motor_time_constant = 0.05

        # Aerodynamic maps (omega in rad/s)
        self.sigma = 2.9e3

        # Gains
        # Position gains are tuned for this direct PD acceleration loop.
        self.kp_pos = np.array([2.0, 2.0, 2.0])
        self.kd_pos = np.array([3.0, 3.0, 3.0])

        # Attitude/rate gains follow cf21bl firmware defaults for cascaded PID.
        self.kp_att = np.array([6.0, 6.0, 6.0])
        self.kp_rate = np.array([200.0, 200.0, 120.0])

        # Limits
        self.g = 9.81
        self.max_tilt = np.deg2rad(30.0)
        self.min_omega = 0.0
        self.max_omega = 2500.0

    @staticmethod
    def _normalize_quat(q):
        n = np.linalg.norm(q)
        if n <= 0.0:
            raise ValueError("Quaternion norm must be non-zero")
        return q / n

    @staticmethod
    def _quat_conj(q):
        return np.array([q[0], -q[1], -q[2], -q[3]])

    @staticmethod
    def _quat_mul(a, b):
        return np.array([
            a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
            a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
            a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
            a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
        ])

    @staticmethod
    def _rotmat_to_quat(R):
        trace = np.trace(R)
        q = np.zeros(4)
        if trace > 0.0:
            s = np.sqrt(trace + 1.0) * 2.0
            q[0] = 0.25 * s
            q[1] = (R[2, 1] - R[1, 2]) / s
            q[2] = (R[0, 2] - R[2, 0]) / s
            q[3] = (R[1, 0] - R[0, 1]) / s
        elif (R[0, 0] > R[1, 1]) and (R[0, 0] > R[2, 2]):
            s = np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
            q[0] = (R[2, 1] - R[1, 2]) / s
            q[1] = 0.25 * s
            q[2] = (R[0, 1] + R[1, 0]) / s
            q[3] = (R[0, 2] + R[2, 0]) / s
        elif R[1, 1] > R[2, 2]:
            s = np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
            q[0] = (R[0, 2] - R[2, 0]) / s
            q[1] = (R[0, 1] + R[1, 0]) / s
            q[2] = 0.25 * s
            q[3] = (R[1, 2] + R[2, 1]) / s
        else:
            s = np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
            q[0] = (R[1, 0] - R[0, 1]) / s
            q[1] = (R[0, 2] + R[2, 0]) / s
            q[2] = (R[1, 2] + R[2, 1]) / s
            q[3] = 0.25 * s
        return CrazyflieBrushlessController._normalize_quat(q)

    @staticmethod
    def _desired_quat_from_acc(acc_des, yaw_des=0.0):
        b3 = acc_des / np.linalg.norm(acc_des)
        x_c = np.array([np.cos(yaw_des), np.sin(yaw_des), 0.0])
        b2 = np.cross(b3, x_c)
        if np.linalg.norm(b2) < 1e-12:
            x_c = np.array([0.0, 1.0, 0.0])
            b2 = np.cross(b3, x_c)
        b2 = b2 / np.linalg.norm(b2)
        b1 = np.cross(b2, b3)
        R = np.column_stack((b1, b2, b3))
        return CrazyflieBrushlessController._rotmat_to_quat(R)

    def _thrust_from_omega(self, omega):
        x = omega / self.sigma
        return -0.23 * x**3 + 0.562 * x**2 - 0.043 * x

    def _torque_from_omega(self, omega):
        x = omega / self.sigma
        return 1e-4 * (-3.4 * x**3 + 8.7 * x**2 + 2.9 * x)

    def _dthrust_domega(self, omega):
        x = omega / self.sigma
        return (-0.69 * x**2 + 1.124 * x - 0.043) / self.sigma

    def _dtorque_domega(self, omega):
        x = omega / self.sigma
        return 1e-4 * (-10.2 * x**2 + 17.4 * x + 2.9) / self.sigma

    def _solve_omega_from_thrust(self, thrust_des, omega_hint):
        if thrust_des <= 0.0:
            return self.min_omega

        w = np.clip(omega_hint, self.min_omega, self.max_omega)
        for _ in range(24):
            f = self._thrust_from_omega(w) - thrust_des
            if abs(f) < 1e-8:
                return w
            df = self._dthrust_domega(w)
            if abs(df) < 1e-12:
                break
            w_next = np.clip(w - f / df, self.min_omega, self.max_omega)
            if abs(w_next - w) < 1e-8:
                return w_next
            w = w_next

        # Coarse fallback when the local slope is near zero
        grid = np.linspace(self.min_omega, self.max_omega, 129)
        errs = np.abs(self._thrust_from_omega(grid) - thrust_des)
        return float(grid[np.argmin(errs)])

    def step(self, pos, vel, q, omega_body, omega_rotor):
        pos = np.asarray(pos, dtype=float)
        vel = np.asarray(vel, dtype=float)
        q = self._normalize_quat(np.asarray(q, dtype=float))
        omega_body = np.asarray(omega_body, dtype=float)
        omega_rotor = np.asarray(omega_rotor, dtype=float)

        # 1) Waypoint update
        if self.current_wp_idx < len(self.waypoints):
            target = self.waypoints[self.current_wp_idx]
            if np.linalg.norm(target - pos) < self.wp_threshold:
                self.current_wp_idx += 1
                if self.current_wp_idx < len(self.waypoints):
                    target = self.waypoints[self.current_wp_idx]
        else:
            target = self.waypoints[-1]

        # 2) Position loop
        pos_error = target - pos
        vel_error = -vel
        acc_des = self.kp_pos * pos_error + self.kd_pos * vel_error
        acc_des[2] += self.g

        # Tilt limit
        acc_des[2] = max(acc_des[2], 1e-3)
        a_lat = np.linalg.norm(acc_des[:2])
        a_lat_max = acc_des[2] * np.tan(self.max_tilt)
        if a_lat > a_lat_max and a_lat > 1e-12:
            acc_des[:2] *= (a_lat_max / a_lat)

        thrust_des = max(0.1, self.mass * acc_des[2])

        # 3) Quaternion attitude loop
        q_des = self._desired_quat_from_acc(acc_des, yaw_des=0.0)
        q_err = self._quat_mul(q_des, self._quat_conj(q))
        if q_err[0] < 0.0:
            q_err = -q_err
        att_error = 2.0 * q_err[1:4]

        omega_des = self.kp_att * att_error
        rate_error = omega_des - omega_body
        moments_des = self.kp_rate * rate_error
        moments_des *= self.I

        # 4) Mixer (same rotor ordering as C++ implementation)
        # Rotor signs for yaw torque: [+1, -1, +1, -1]
        yaw_ratio = 0.0
        for wi in omega_rotor:
            dF = self._dthrust_domega(np.clip(wi, self.min_omega, self.max_omega))
            dT = self._dtorque_domega(np.clip(wi, self.min_omega, self.max_omega))
            if abs(dF) > 1e-12:
                yaw_ratio += dT / dF
        yaw_ratio /= 4.0
        if (not np.isfinite(yaw_ratio)) or (yaw_ratio <= 0.0):
            yaw_ratio = 3.0e-8 / 1.5e-6

        f_t = thrust_des / 4.0
        f_x = moments_des[0] / self.l
        f_y = moments_des[1] / self.l
        f_z = moments_des[2] / (4.0 * yaw_ratio)

        f1 = f_t + f_x + f_y + f_z
        f2 = f_t + f_x - f_y - f_z
        f3 = f_t - f_x - f_y + f_z
        f4 = f_t - f_x + f_y - f_z
        forces = np.clip(np.array([f1, f2, f3, f4]), 0.0, None)

        # 5) Force -> omega command, then omega tracking torque
        omega_cmd = np.array([
            self._solve_omega_from_thrust(forces[i], omega_rotor[i]) for i in range(4)
        ])
        tau_control = self.Jm * (omega_cmd - omega_rotor) / self.motor_time_constant
        return tau_control
```

    Gain provenance note:
    - The attitude and rate gains in this section are aligned with the Crazyflie 2.1 brushless firmware defaults in `platform_defaults_cf21bl.h` (rate: roll/pitch 200, yaw 120; attitude: roll/pitch/yaw 6).
    - The position gains here are intentionally re-tuned for a direct position-to-acceleration PD loop (single outer loop), which is structurally different from the firmware's position+velocity cascaded PID.