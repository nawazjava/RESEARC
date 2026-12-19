"""Constant-velocity Kalman filter on [d (m), theta (deg), d_rate, theta_rate]."""
import numpy as np


class Kalman:
    def __init__(self, r=(5e-4, 2.0), q=0.1, p0=1000.0):
        self.R = np.diag(r)
        self.Q = q * np.eye(4)
        self.P = p0 * np.eye(4)
        self.x = np.zeros(4)
        self.H = np.array([[1, 0, 0, 0], [0, 1, 0, 0]], float)
        self.init = False

    def update(self, d, theta, dt):
        if not self.init:
            self.x[:2] = [d, theta]
            self.init = True
            return self.x[0], self.x[1]
        F = np.eye(4)
        F[0, 2] = F[1, 3] = dt
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + self.Q
        z = np.array([d, theta])
        S = self.H @ self.P @ self.H.T + self.R
        K = self.P @ self.H.T @ np.linalg.inv(S)
        self.x = self.x + K @ (z - self.H @ self.x)
        self.P = (np.eye(4) - K @ self.H) @ self.P
        return self.x[0], self.x[1]
