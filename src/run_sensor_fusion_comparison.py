import numpy as np
import matplotlib.pyplot as plt

from src import parameters as p
from src.sensor import RadarSensor
from src.kalman import KalmanFilter
from src.sensor_fusion import SensorFusion


def main():
    duration = 30.0
    steps = int(duration / p.dt)

    sensor = RadarSensor(
        delay_seconds=0.2,
        dropout_probability=0.10,
        seed=42
    )

    kalman = KalmanFilter()
    fusion = SensorFusion()

    times = []
    true_gaps = []
    raw_estimates = []
    kalman_estimates = []
    fusion_estimates = []

    true_relative_speed = -1.0
    initial_gap = 60.0

    last_raw = None
    last_kalman = None
    last_fusion = None

    for step in range(steps):
        current_time = step * p.dt

        true_gap = initial_gap + true_relative_speed * current_time

        measurement = sensor.measure(
            true_gap,
            true_relative_speed
        )

        if measurement is not None:
            last_raw = measurement[0]

            kalman_state = kalman.update(
                measurement[0],
                measurement[1]
            )
            last_kalman = kalman_state[0]

        fusion_state = fusion.update(
            measurement=measurement,
            relative_acceleration=0.0
        )

        if fusion_state is not None:
            last_fusion = fusion_state[0]

        times.append(current_time)
        true_gaps.append(true_gap)

        raw_estimates.append(
            last_raw if last_raw is not None else np.nan
        )

        kalman_estimates.append(
            last_kalman if last_kalman is not None else np.nan
        )

        fusion_estimates.append(
            last_fusion if last_fusion is not None else np.nan
        )

    true_gaps = np.array(true_gaps)
    raw_estimates = np.array(raw_estimates)
    kalman_estimates = np.array(kalman_estimates)
    fusion_estimates = np.array(fusion_estimates)

    def calculate_rmse(estimates):
        valid = np.isfinite(estimates)
        return np.sqrt(
            np.mean((estimates[valid] - true_gaps[valid]) ** 2)
        )

    print("SENSOR FUSION COMPARISON")
    print("------------------------")
    print(f"Raw Radar RMSE:     {calculate_rmse(raw_estimates):.4f} m")
    print(f"Kalman Filter RMSE: {calculate_rmse(kalman_estimates):.4f} m")
    print(f"Sensor Fusion RMSE: {calculate_rmse(fusion_estimates):.4f} m")

    print("\nSENSOR AVAILABILITY")
    print("-------------------")
    valid_raw = np.isfinite(raw_estimates).sum()
    missing = steps - valid_raw

    print(f"Total samples: {steps}")
    print(f"Valid radar samples: {valid_raw}")
    print(f"Missing radar samples: {missing}")
    print(f"Missing rate: {missing / steps * 100:.2f}%")

    plt.figure(figsize=(12, 6))

    plt.plot(times, true_gaps, label="True Gap", linewidth=2)
    plt.plot(times, raw_estimates, label="Raw Radar", alpha=0.6)
    plt.plot(times, kalman_estimates, label="Kalman Filter")
    plt.plot(times, fusion_estimates, label="Sensor Fusion")

    plt.xlabel("Time (s)")
    plt.ylabel("Distance (m)")
    plt.title("Radar, Kalman Filter and Sensor Fusion Comparison")
    plt.grid(True)
    plt.legend()
    plt.tight_layout()

    plt.savefig(
        "results/sensor_fusion_comparison.png",
        dpi=150
    )

    plt.show()

    print("\nGraph saved: results/sensor_fusion_comparison.png")


if __name__ == "__main__":
    main()
