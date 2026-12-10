"""Constant-velocity Kalman filter. State: position then velocity, in any number of axes."""
import numpy as np


class KalmanFilter:
    def __init__(self, position, accel_std=5.0, meas_std=0.05, velocity_std=2.0):
        position = np.asarray(position, float)
        n = self.n = len(position)
        self.x = np.r_[position, np.zeros(n)]
        self.P = np.diag([meas_std**2] * n + [velocity_std**2] * n)
        self.q = accel_std**2
        self.R = np.eye(n) * meas_std**2
        self.H = np.eye(n, 2 * n)

    def predict(self, dt):
        n = self.n
        F = np.eye(2 * n)
        F[:n, n:] = np.eye(n) * dt
        G = np.vstack([np.eye(n) * 0.5 * dt**2, np.eye(n) * dt])
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + G @ G.T * self.q
        return self.x[:n].copy()

    def update(self, measurement):
        innovation = np.asarray(measurement, float) - self.H @ self.x
        S = self.H @ self.P @ self.H.T + self.R
        K = self.P @ self.H.T @ np.linalg.inv(S)
        self.x = self.x + K @ innovation
        I_KH = np.eye(2 * self.n) - K @ self.H
        self.P = I_KH @ self.P @ I_KH.T + K @ self.R @ K.T
        return self.x[:self.n].copy()


KalmanFilter3D = KalmanFilter  # [x y z vx vy vz], world metres
