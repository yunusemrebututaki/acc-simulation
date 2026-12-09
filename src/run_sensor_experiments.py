import numpy as np
import matplotlib.pyplot as plt

from src import parameters as p
from src.vehicle_model import Vehicle
from src.scenarios import generate_scenario
from src.controller import Controller
from src.kalman import KalmanFilter


def run_experiment(scenario_name, mode):

    vehicle = Vehicle()
    controller = Controller()
    kalman = KalmanFilter()

    # Her yöntemde aynı gürültü dizisini kullan
    rng = np.random.default_rng(p.random_seed)

    time = np.arange(
        0,
        p.simulation_time + p.dt,
        p.dt
    )

    lead_data = generate_scenario(scenario_name, time)

    lead_speed = lead_data["speed"]
    original_position = lead_data["position"]

    accelerations = []
    true_gaps = []
    target_gaps = []

    gap_estimation_errors = []
    speed_estimation_errors = []

    cut_in_index = np.searchsorted(time, p.cut_in_time)
    current_lead_position = None

    for i in range(len(time)):

        if scenario_name == "E":

            if i < cut_in_index:
                current_lead_position = original_position[i]

            elif i == cut_in_index:
                current_lead_position = vehicle.position + p.cut_in_gap

            else:
                current_lead_position += lead_speed[i - 1] * p.dt

            lead_position = current_lead_position

        else:
            lead_position = original_position[i]

        true_gap = lead_position - vehicle.position
        true_relative_speed = lead_speed[i] - vehicle.speed

        measured_gap = (
            true_gap + rng.normal(0, p.radar_distance_noise)
        )

        measured_relative_speed = (
            true_relative_speed
            + rng.normal(0, p.radar_speed_noise)
        )

        if mode == "Noise-Free":

            control_gap = true_gap
            control_relative_speed = true_relative_speed

        elif mode == "Noisy":

            control_gap = measured_gap
            control_relative_speed = measured_relative_speed

        else:

            estimate = kalman.update(
                measured_gap,
                measured_relative_speed
            )

            control_gap = estimate[0]
            control_relative_speed = estimate[1]

        gap_estimation_errors.append(control_gap - true_gap)

        speed_estimation_errors.append(
            control_relative_speed - true_relative_speed
        )

        estimated_lead_speed = (
            vehicle.speed + control_relative_speed
        )

        emergency = controller.safety_control(
            control_gap,
            vehicle.speed,
            estimated_lead_speed
        )

        command = controller.distance_control(
            vehicle.speed,
            control_gap,
            estimated_lead_speed
        )

        if emergency:
            command = p.brake_emergency

        result = vehicle.update(
            command,
            emergency=emergency
        )

        accelerations.append(result["acceleration"])
        true_gaps.append(true_gap)

        target_gaps.append(
            p.standstill_gap + p.time_gap * result["speed"]
        )

    accelerations = np.asarray(accelerations)

    jerk = np.diff(accelerations) / p.dt

    return {
        "acceleration": accelerations,
        "gap": np.asarray(true_gaps),
        "target_gap": np.asarray(target_gaps),
        "gap_estimation_rmse": float(
            np.sqrt(np.mean(np.square(gap_estimation_errors)))
        ),
        "speed_estimation_rmse": float(
            np.sqrt(np.mean(np.square(speed_estimation_errors)))
        ),
        "gap_tracking_rmse": float(
            np.sqrt(np.mean((np.asarray(true_gaps) - target_gaps) ** 2))
        ),
        "max_jerk": float(np.max(np.abs(jerk))),
        "rms_jerk": float(np.sqrt(np.mean(jerk ** 2))),
        "acceleration_std": float(np.std(accelerations)),
        "collision": bool(np.any(np.asarray(true_gaps) < 0))
    }


if __name__ == "__main__":

    modes = ["Noise-Free", "Noisy", "Kalman Filtered"]

    all_results = {}

    for scenario in ["B", "E"]:

        all_results[scenario] = {}

        for mode in modes:

            result = run_experiment(scenario, mode)
            all_results[scenario][mode] = result

        time = np.arange(
            0,
            p.simulation_time + p.dt,
            p.dt
        )

        fig, axes = plt.subplots(2, 1, figsize=(12, 9))

        for mode in modes:

            result = all_results[scenario][mode]

            axes[0].plot(
                time,
                result["acceleration"],
                label=mode
            )

            axes[1].plot(
                time,
                result["gap"],
                label=mode
            )

        axes[0].set_title(
            f"Scenario {scenario} - Acceleration Comparison"
        )
        axes[0].set_ylabel("Acceleration (m/s²)")
        axes[0].grid(True)
        axes[0].legend()

        axes[1].set_title(
            f"Scenario {scenario} - Following Distance"
        )
        axes[1].set_xlabel("Time (s)")
        axes[1].set_ylabel("Distance (m)")
        axes[1].grid(True)
        axes[1].legend()

        plt.tight_layout()
        plt.savefig(
            f"results/kalman_scenario_{scenario}.png",
            dpi=150
        )
        plt.close(fig)

    lines = ["RADAR NOISE AND KALMAN FILTER RESULTS", ""]

    for scenario in ["B", "E"]:

        lines.append(f"Scenario {scenario}")
        lines.append(
            f"{'Mode':<20}"
            f"{'Gap Est. RMSE':<16}"
            f"{'Speed Est. RMSE':<17}"
            f"{'RMS Jerk':<12}"
            f"{'Collision'}"
        )

        for mode in modes:

            result = all_results[scenario][mode]

            lines.append(
                f"{mode:<20}"
                f"{result['gap_estimation_rmse']:<16.3f}"
                f"{result['speed_estimation_rmse']:<17.3f}"
                f"{result['rms_jerk']:<12.3f}"
                f"{result['collision']}"
            )

        lines.append("")

    table = "\n".join(lines)

    with open(
        "results/kalman_comparison.txt",
        "w",
        encoding="utf-8"
    ) as file:
        file.write(table)

    print(table)
    print("\nKalman experiment updated successfully.")
