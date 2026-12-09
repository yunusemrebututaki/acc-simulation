from collections import deque
import numpy as np

from src import parameters as p


class RadarSensor:

    def __init__(
        self,
        delay_seconds=0.2,
        dropout_probability=0.05,
        seed=None
    ):
        self.delay_steps = max(
            0,
            round(delay_seconds / p.dt)
        )

        self.dropout_probability = dropout_probability

        self.rng = np.random.default_rng(seed)

        self.distance_noise = p.radar_distance_noise
        self.speed_noise = p.radar_speed_noise

        self.buffer = deque(
            maxlen=self.delay_steps + 1
        )

    def measure(self, true_gap, true_relative_speed):

        measurement = (
            true_gap + self.rng.normal(0, self.distance_noise),
            true_relative_speed + self.rng.normal(0, self.speed_noise)
        )

        self.buffer.append(measurement)

        if len(self.buffer) <= self.delay_steps:
            return None

        if self.rng.random() < self.dropout_probability:
            return None

        return self.buffer[0]


if __name__ == "__main__":

    sensor = RadarSensor(
        delay_seconds=0.2,
        dropout_probability=0.05,
        seed=42
    )

    total_steps = 100
    valid_measurements = 0
    missing_measurements = 0

    print("RADAR SENSOR TEST")
    print("-----------------")

    for step in range(total_steps):

        true_gap = 60.0 - step * p.dt
        true_relative_speed = -1.0

        measurement = sensor.measure(
            true_gap,
            true_relative_speed
        )

        if measurement is None:
            missing_measurements += 1
        else:
            valid_measurements += 1

        if step in [0, 1, 2, 3, 4, 20, 40, 60, 80]:

            print(
                f"Time: {step * p.dt:.2f} s | "
                f"Measurement: {measurement}"
            )

    print("\nTEST SUMMARY")
    print(f"Total steps: {total_steps}")
    print(f"Valid measurements: {valid_measurements}")
    print(f"Missing measurements: {missing_measurements}")
    print(f"Sensor delay: {sensor.delay_steps * p.dt:.2f} s")
    print("Sensor test completed.")
