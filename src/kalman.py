import numpy as np

from src import parameters as p


class KalmanFilter:

    def __init__(self):
        self.dt = p.dt

        self.F = np.array([
            [1.0, self.dt],
            [0.0, 1.0]
        ])

        self.H = np.eye(2)

        self.Q = np.diag([0.05, 0.1])

        self.R = np.diag([
            p.radar_distance_noise ** 2,
            p.radar_speed_noise ** 2
        ])

        self.P = np.diag([1.0, 1.0])
        self.state = None

    def update(self, measured_gap, measured_relative_speed):

        measurement = np.array([
            measured_gap,
            measured_relative_speed
        ])

        if self.state is None:
            self.state = measurement.copy()
            return self.state.copy()

        # Tahmin
        predicted_state = self.F @ self.state
        predicted_P = self.F @ self.P @ self.F.T + self.Q

        # Ölçüm güncellemesi
        innovation = measurement - self.H @ predicted_state

        S = self.H @ predicted_P @ self.H.T + self.R

        K = predicted_P @ self.H.T @ np.linalg.inv(S)

        self.state = predicted_state + K @ innovation

        identity = np.eye(2)

        self.P = (
            (identity - K @ self.H)
            @ predicted_P
            @ (identity - K @ self.H).T
            + K @ self.R @ K.T
        )

        return self.state.copy()
