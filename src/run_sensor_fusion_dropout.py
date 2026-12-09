import numpy as np
import matplotlib.pyplot as plt

from src import parameters as p
from src.sensor import RadarSensor
from src.kalman import KalmanFilter
from src.sensor_fusion import SensorFusion


def calculate_rmse(reference, estimate, mask):
    valid = mask & np.isfinite(estimate)

    if not np.any(valid):
        return None

    return np.sqrt(
        np.mean((reference[valid] - estimate[valid]) ** 2)
    )


def main():
    duration = 30.0
    steps = int(duration / p.dt)

    sensor = RadarSensor(
        delay_seconds=0.0,
        dropout_probability=0.0,
        seed=42
    )

    kalman = KalmanFilter()
    fusion = SensorFusion()

    times = []
    true_gaps = []
    raw_values = []
    kalman_values = []
    fusion_values = []

    outage_start = 10.0
    outage_end = 15.0

    initial_gap = 60.0
    relative_speed = -1.0

    last_kalman = None
    last_fusion = None

    for step in range(steps):
        current_time = step * p.dt
        true_gap = initial_gap + relative_speed * current_time

        if outage_start <= current_time < outage_end:
            measurement = None
        else:
            measurement = sensor.measure(
                true_gap,
                relative_speed
            )

        if measurement is not None:
            kalman_state = kalman.update(*measurement)
            last_kalman = kalman_state[0]
            raw_value = measurement[0]
        else:
            raw_value = np.nan

        fusion_state = fusion.update(
            measurement=measurement,
            relative_acceleration=0.0
        )

        if fusion_state is not None:
            last_fusion = fusion_state[0]

        times.append(current_time)
        true_gaps.append(true_gap)
        raw_values.append(raw_value)

        kalman_values.append(
            last_kalman if last_kalman is not None else np.nan
        )

        fusion_values.append(
            last_fusion if last_fusion is not None else np.nan
        )

    times = np.array(times)
    true_gaps = np.array(true_gaps)
    raw_values = np.array(raw_values)
    kalman_values = np.array(kalman_values)
    fusion_values = np.array(fusion_values)

    outage_mask = (
        (times >= outage_start)
        & (times < outage_end)
    )

    raw_rmse = calculate_rmse(
        true_gaps, raw_values, outage_mask
    )

    kalman_rmse = calculate_rmse(
        true_gaps, kalman_values, outage_mask
    )

    fusion_rmse = calculate_rmse(
        true_gaps, fusion_values, outage_mask
    )

    print("SENSOR OUTAGE ROBUSTNESS")
    print("------------------------")
    print(f"Outage duration: {outage_end - outage_start:.1f} s")

    print(
        "Raw Radar RMSE:     "
        + (f"{raw_rmse:.4f} m" if raw_rmse is not None else "N/A - No measurements")
    )

    print(
        "Kalman Hold RMSE:   "
        + (f"{kalman_rmse:.4f} m" if kalman_rmse is not None else "N/A")
    )

    print(
        "Sensor Fusion RMSE: "
        + (f"{fusion_rmse:.4f} m" if fusion_rmse is not None else "N/A")
    )

    plt.figure(figsize=(12, 6))

    plt.plot(times, true_gaps, label="True Gap", linewidth=2)
    plt.plot(times, raw_values, label="Raw Radar", alpha=0.6)
    plt.plot(times, kalman_values, label="Kalman Hold")
    plt.plot(times, fusion_values, label="Sensor Fusion")

    plt.axvspan(
        outage_start,
        outage_end,
        alpha=0.2,
        label="Radar Outage"
    )

    plt.xlabel("Time (s)")
    plt.ylabel("Distance (m)")
    plt.title("Sensor Fusion During Radar Outage")
    plt.grid(True)
    plt.legend()
    plt.tight_layout()

    plt.savefig(
        "results/sensor_fusion_dropout.png",
        dpi=150
    )

    plt.show()

    print("\nGraph saved: results/sensor_fusion_dropout.png")


if __name__ == "__main__":
    main()
