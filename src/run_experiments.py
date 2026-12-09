import numpy as np
import matplotlib.pyplot as plt

from src import parameters as p
from src.vehicle_model import Vehicle
from src.scenarios import generate_scenario
from src.controller import Controller
from src.metrics import calculate_metrics


def run_scenario(name):

    vehicle = Vehicle()
    controller = Controller()

    time = np.arange(0, p.simulation_time + p.dt, p.dt)
    lead_data = generate_scenario(name, time)

    lead_speed = lead_data["speed"]
    original_position = lead_data["position"]

    ego_speeds = []
    gaps = []
    accelerations = []
    target_gaps = []

    cut_in_index = np.searchsorted(time, p.cut_in_time)
    current_lead_position = None

    for i in range(len(time)):

        if name == "E":

            if i < cut_in_index:
                current_lead_position = original_position[i]

            elif i == cut_in_index:
                current_lead_position = vehicle.position + p.cut_in_gap

            else:
                current_lead_position += lead_speed[i - 1] * p.dt

            lead_position = current_lead_position

        else:
            lead_position = original_position[i]

        gap = lead_position - vehicle.position

        emergency = controller.safety_control(
            gap,
            vehicle.speed,
            lead_speed[i]
        )

        command = controller.distance_control(
            vehicle.speed,
            gap,
            lead_speed[i]
        )

        if emergency:
            command = p.brake_emergency

        result = vehicle.update(command, emergency=emergency)

        ego_speeds.append(result["speed"])
        gaps.append(gap)
        accelerations.append(result["acceleration"])
        target_gaps.append(
            p.standstill_gap + p.time_gap * result["speed"]
        )

    metrics = calculate_metrics(
        gaps,
        accelerations,
        target_gaps,
        p.dt
    )

    fig, axes = plt.subplots(3, 1, figsize=(11, 12))

    axes[0].plot(time, ego_speeds, label="Ego Vehicle")
    axes[0].plot(time, lead_speed, "--", label="Lead Vehicle")
    axes[0].axhline(p.set_speed, linestyle=":", label="Target Speed")
    axes[0].set_title(f"Scenario {name} - Speed")
    axes[0].set_ylabel("Speed (m/s)")
    axes[0].grid(True)
    axes[0].legend()

    axes[1].plot(time, gaps, label="Actual Distance")
    axes[1].plot(time, target_gaps, "--", label="Target Distance")
    axes[1].set_title("Following Distance")
    axes[1].set_ylabel("Distance (m)")
    axes[1].grid(True)
    axes[1].legend()

    axes[2].plot(time, accelerations, label="Actual Acceleration")
    axes[2].axhline(
        p.brake_comfort,
        linestyle="--",
        label="Comfort Brake Limit"
    )
    axes[2].axhline(
        p.brake_emergency,
        linestyle=":",
        label="Emergency Brake Limit"
    )
    axes[2].set_title("Acceleration")
    axes[2].set_xlabel("Time (s)")
    axes[2].set_ylabel("Acceleration (m/s²)")
    axes[2].grid(True)
    axes[2].legend()

    plt.tight_layout()
    plt.savefig(f"results/scenario_{name}_results.png", dpi=150)
    plt.close(fig)

    return metrics


if __name__ == "__main__":

    all_metrics = {}

    for name in ["A", "B", "C", "D", "E"]:
        all_metrics[name] = run_scenario(name)

    header = (
        f"{'Scenario':<12}"
        f"{'Min Gap (m)':<15}"
        f"{'Collision':<12}"
        f"{'Gap RMSE (m)':<15}"
        f"{'Max Brake':<15}"
        f"{'Max Jerk':<12}"
    )

    lines = [header, "-" * len(header)]

    for name, result in all_metrics.items():

        line = (
            f"{name:<12}"
            f"{result['minimum_gap']:<15.2f}"
            f"{str(result['collision']):<12}"
            f"{result['gap_rmse']:<15.2f}"
            f"{result['maximum_braking']:<15.2f}"
            f"{result['maximum_jerk']:<12.2f}"
        )

        lines.append(line)

    table = "\n".join(lines)

    print(table)

    with open("results/metrics_table.txt", "w", encoding="utf-8") as file:
        file.write(table)

    print("\nAll scenario graphs and metrics have been saved.")
