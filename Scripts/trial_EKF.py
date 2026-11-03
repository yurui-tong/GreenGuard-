import numpy as np

class Ekal_fil:
    def __init__(self):
        from filterpy.kalman import ExtendedKalmanFilter
        # State: [x, y, yaw, vx, vy, vyaw]
        # We set dim_z=3 initially, but we will change it dynamically
        self.kf = ExtendedKalmanFilter(dim_x=6, dim_z=3)

        # H for updating Position (x,y) - Maps state to [x, y]
        # Shape: (2, 6)
        self.H_pos = np.array([
            [1, 0, 0, 0, 0, 0],
            [0, 1, 0, 0, 0, 0]])
       
        # H for updating Heading (yaw) - Maps state to [yaw]
        # Shape: (1, 6)
        self.H_yaw = np.array([
            [0, 0, 1, 0, 0, 0]])

        self.kf.P *= 5
        # Process variances added per prediction step.
        # These reproduce your existing settings initially.
        q_position = 0.00005
        q_heading = 0.00005
        q_velocity = 0.00005
        q_turn_rate = 0.00005

        self.kf.Q = np.diag([
            q_position,   # x
            q_position,   # y
            q_heading,    # psi
            q_velocity,   # vx
            q_velocity,   # vy
            q_turn_rate,  # omega
        ])
        
        # Example only—not your actual measurements:
        east_still  = np.array([0.01, -0.02, 0.00, 0.02])
        north_still = np.array([0.02,  0.01, -0.01, 0.00])
       
        # Stationary rover coordinates, in metres.
        # x = east; y = north.
        R_pos = np.cov(np.column_stack((east_still, north_still)),rowvar=False,ddof=1)
        # Use the settled, stationary portion of your heading recording.
        heading_rad=1.37005818e-06
        R_yaw = np.array([[np.var(heading_rad, ddof=1)]])

        self.R_pos=R_pos
        self.R_yaw=R_yaw
        # Measurement noise
        self.R_pos = np.diag([0.5, 0.5])   # GPS Noise (meters)
        self.R_yaw = np.array([[0.05]])    # IMU Noise (radians)
        
    def motion_model(self, dt):
        v = self._vx*np.cos(self._psi) + self._vy*np.sin(self._psi)
        theta = self._psi + self._omega*dt


        
        if abs(self._omega * dt) < 1e-6:
            return np.array([
                [self._x + v * np.cos(self._psi) * dt],
                [self._y + v * np.sin(self._psi) * dt],
                [theta],
                [v * np.cos(theta)],
                [v * np.sin(theta)],
                [self._omega],], dtype=float)
            
        else:
            A = (np.sin(theta) - np.sin(self._psi)) / self._omega
            B = (np.cos(self._psi) - np.cos(theta)) / self._omega
            return np.array([[self._x + v*A],
                         [self._y + v*B],
                         [theta],
                         [v*np.cos(theta)],
                         [v*np.sin(theta)],
                         [self._omega],], dtype=float)
        
    def motion_jacobian(self, dt):
        v = self._vx * np.cos(self._psi) + self._vy * np.sin(self._psi)
        dv = -self._vx * np.sin(self._psi) + self._vy * np.cos(self._psi)

        theta = self._psi + self._omega * dt
        A = np.sin(theta) - np.sin(self._psi)
        B = np.cos(self._psi) - np.cos(theta)
        
        
        if abs(self._omega * dt) < 1e-6:
            c = np.cos(self._psi)
            s = np.sin(self._psi)

            return np.array([
                [1, 0, dt*(dv*c - v*s), dt*c*c, dt*s*c, -0.5*v*s*dt**2],
                [0, 1, dt*(dv*s + v*c), dt*c*s, dt*s*s,  0.5*v*c*dt**2],
                [0, 0, 1,               0,      0,       dt],
                [0, 0, dv*c - v*s,       c*c,    s*c,    -v*s*dt],
                [0, 0, dv*s + v*c,       c*s,    s*s,     v*c*dt],
                [0, 0, 0,               0,      0,       1],], dtype=float)
        
        else:
            return np.array([
        [1, 0, (dv * A + v * (np.cos(theta) - np.cos(self._psi)))
            / self._omega,
            np.cos(self._psi) * A / self._omega,
            np.sin(self._psi) * A / self._omega,
            v * dt * np.cos(theta) / self._omega
            - v * A / self._omega**2,
        ],
        [
            0, 1,
            (dv * B + v * (np.sin(theta) - np.sin(self._psi)))
            / self._omega,
            np.cos(self._psi) * B / self._omega,
            np.sin(self._psi) * B / self._omega,
            v * dt * np.sin(theta) / self._omega
            - v * B / self._omega**2,
        ],
        [0, 0, 1, 0, 0, dt],
        [
            0, 0,
            dv * np.cos(theta) - v * np.sin(theta),
            np.cos(self._psi) * np.cos(theta),
            np.sin(self._psi) * np.cos(theta),
            -v * dt * np.sin(theta),
        ],
        [
            0, 0,
            dv * np.sin(theta) + v * np.cos(theta),
            np.cos(self._psi) * np.sin(theta),
            np.sin(self._psi) * np.sin(theta),
            v * dt * np.cos(theta),
        ],
        [0, 0, 0, 0, 0, 1],], dtype=float)

    def predict(self, dt):
    # Refresh your variables from the current filter state.
        (self._x, self._y, self._psi, self._vx, self._vy, self._omega) = self.kf.x.ravel()

        J = self.motion_jacobian(dt)
        x_next = self.motion_model(dt)
        
        self.kf.P = J @ self.kf.P @ J.T + self.kf.Q
        self.kf.x = x_next

    def update_position(self, pos_x, pos_y):
        self.kf.dim_z = 2

        # Column vector, matching the shape of H @ state.
        z = np.array([[pos_x],
                      [pos_y]], dtype=float)

        self.kf.update(
            z,
            HJacobian=lambda state: self.H_pos,
            Hx=lambda state: self.H_pos @ state,
            R=self.R_pos,
        )

    def update_heading(self, yaw):
        self.kf.dim_z = 1

        def heading_residual(measured, predicted):
            difference = measured - predicted
            return np.arctan2(
                np.sin(difference),
                np.cos(difference),
            )

        self.kf.update(
            np.array([[yaw]], dtype=float),
            HJacobian=lambda state: self.H_yaw,
            Hx=lambda state: self.H_yaw @ state,
            R=self.R_yaw,
            residual=heading_residual,
        )
        
    def update_gyro(self, omega_measured):
        # Assumed gyro standard deviation for this simulation.
        gyro_std = 0.02  # rad/s

        H_gyro = np.array([[0, 0, 0, 0, 0, 1]], dtype=float)

        self.kf.dim_z = 1
        self.kf.update(
            np.array([[omega_measured]], dtype=float),
            HJacobian=lambda state: H_gyro,
            Hx=lambda state: H_gyro @ state,
            R=np.array([[gyro_std**2]]),
        )