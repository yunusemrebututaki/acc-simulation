import numpy as np

from src import parameters as p


class SensorFusion:
    """
    Radar measurements and vehicle motion model fusion.

    State:
        0: Distance to lead vehicle (m)
        1: Relative speed (m/s)
    """

    def __init__(self):
        self.dt = p.dt

        self.F = np.array([
            [1.0, self.dt],
            [0.0, 1.0]
        ])

        self.B = np.array([
            [0.5 * self.dt ** 2],
            [self.dt]
        ])

        self.H = np.eye(2)

        self.Q = np.diag([0.05, 0.1])

        self.R = np.diag([
            p.radar_distance_noise ** 2,
            p.radar_speed_noise ** 2
        ])

        self.P = np.diag([1.0, 1.0])
        self.state = None

    def update(self, measurement=None, relative_acceleration=0.0):

        if self.state is None:
            if measurement is None:
                return None

            self.state = np.array(measurement, dtype=float)
            return self.state.copy()

        # Motion model prediction
        acceleration = np.array([relative_acceleration])

        predicted_state = (
            self.F @ self.state
            + (self.B @ acceleration).flatten()
        )

        predicted_P = (
            self.F @ self.P @ self.F.T + self.Q
        )

        self.state = predicted_state
        self.P = predicted_P

        # Radar measurement correction
        if measurement is not None:

            measurement = np.array(
                measurement,
                dtype=float
            )

            innovation = (
                measurement - self.H @ predicted_state
            )

            S = (
                self.H @ predicted_P @ self.H.T
                + self.R
            )

            K = (
                predicted_P
                @ self.H.T
                @ np.linalg.inv(S)
            )

            self.state = (
                predicted_state + K @ innovation
            )

            identity = np.eye(2)

            self.P = (
                (identity - K @ self.H)
                @ predicted_P
                @ (identity - K @ self.H).T
                + K @ self.R @ K.T
            )

        return self.state.copy()


if __name__ == "__main__":

    fusion = SensorFusion()

    print("SENSOR FUSION TEST")
    print("------------------")

    measurements = [
        (60.0, -2.0),
        (None, None),
        (None, None),
        (59.7, -2.1),
        (None, None),
        (59.3, -2.0)
    ]

    for step, measurement_data in enumerate(measurements):

        measurement = (
            None
            if measurement_data[0] is None
            else measurement_data
        )

        estimate = fusion.update(
            measurement=measurement,
            relative_acceleration=0.0
        )

        if estimate is None:
            print(f"Step {step}: Waiting for first measurement")
        else:
            status = (
                "RADAR + MODEL"
                if measurement is not None
                else "MODEL PREDICTION"
            )

            print(
                f"Step {step} | {status} | "
                f"Gap: {estimate[0]:.2f} m | "
                f"Relative speed: {estimate[1]:.2f} m/s"
            )

    print("\nSensor fusion test completed.")
