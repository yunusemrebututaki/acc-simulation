import numpy as np
import matplotlib.pyplot as plt

from src import parameters as p
from src.vehicle_model import Vehicle
from src.controller import Controller
from src.adaptive_controller import AdaptiveController
from src.scenarios import generate_scenario
from src.metrics import calculate_metrics


def run_scenario(name, controller_type):

    vehicle = Vehicle()
    controller = controller_type()

    time = np.arange(0, p.simulation_time + p.dt, p.dt)
    lead_data = generate_scenario(name, time)

    lead_speed = lead_data["speed"]
    original_position = lead_data["position"]

    ego_speeds = []
    gaps = []
    accelerations = []
    target_gaps = []
    time_gaps = []

    collision = False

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

        if gap < 0:
            collision = True

        ego_speeds.append(result["speed"])
        gaps.append(gap)
        accelerations.append(result["acceleration"])

        if isinstance(controller, AdaptiveController):
            current_time_gap = controller.calculate_time_gap(
                result["speed"],
                lead_speed[i]
            )
        else:
            current_time_gap = p.time_gap

        time_gaps.append(current_time_gap)

        target_gaps.append(
            p.standstill_gap + current_time_gap * result["speed"]
        )

    metrics = calculate_metrics(
        gaps,
        accelerations,
        target_gaps,
        p.dt
    )

    metrics["collision"] = collision
    metrics["average_time_gap"] = float(np.mean(time_gaps))

    return {
        "metrics": metrics,
        "time": time,
        "ego_speeds": ego_speeds,
        "lead_speeds": lead_speed,
        "gaps": gaps,
        "target_gaps": target_gaps,
        "accelerations": accelerations,
        "time_gaps": time_gaps
    }


def main():

    scenarios = ["A", "B", "C", "D", "E"]

    results = {
        "Fixed": {},
        "Adaptive": {}
    }

    for name in scenarios:

        results["Fixed"][name] = run_scenario(name, Controller)
        results["Adaptive"][name] = run_scenario(
            name,
            AdaptiveController
        )

    header = (
        f"{'Scenario':<10}"
        f"{'Controller':<12}"
        f"{'Min Gap':<12}"
        f"{'Max Jerk':<12}"
        f"{'Gap RMSE':<12}"
        f"{'Collision':<12}"
        f"{'Avg Time Gap':<14}"
    )

    lines = [header, "-" * len(header)]

    for name in scenarios:

        for mode in ["Fixed", "Adaptive"]:

            metrics = results[mode][name]["metrics"]

            line = (
                f"{name:<10}"
                f"{mode:<12}"
                f"{metrics['minimum_gap']:<12.2f}"
                f"{metrics['maximum_jerk']:<12.2f}"
                f"{metrics['gap_rmse']:<12.2f}"
                f"{str(metrics['collision']):<12}"
                f"{metrics['average_time_gap']:<14.2f}"
            )

            lines.append(line)

    table = "\n".join(lines)

    print("\nADAPTIVE TIME GAP COMPARISON")
    print("---------------------------")
    print(table)

    with open(
        "results/adaptive_time_gap_comparison.txt",
        "w",
        encoding="utf-8"
    ) as file:
        file.write(table)

    fig, axes = plt.subplots(2, 1, figsize=(11, 9))

    x = np.arange(len(scenarios))
    width = 0.35

    fixed_min_gaps = [
        results["Fixed"][s]["metrics"]["minimum_gap"]
        for s in scenarios
    ]

    adaptive_min_gaps = [
        results["Adaptive"][s]["metrics"]["minimum_gap"]
        for s in scenarios
    ]

    fixed_jerks = [
        results["Fixed"][s]["metrics"]["maximum_jerk"]
        for s in scenarios
    ]

    adaptive_jerks = [
        results["Adaptive"][s]["metrics"]["maximum_jerk"]
        for s in scenarios
    ]

    axes[0].bar(x - width / 2, fixed_min_gaps, width, label="Fixed")
    axes[0].bar(x + width / 2, adaptive_min_gaps, width, label="Adaptive")
    axes[0].set_title("Minimum Following Distance")
    axes[0].set_ylabel("Distance (m)")
    axes[0].set_xticks(x)
    axes[0].set_xticklabels(scenarios)
    axes[0].grid(axis="y")
    axes[0].legend()

    axes[1].bar(x - width / 2, fixed_jerks, width, label="Fixed")
    axes[1].bar(x + width / 2, adaptive_jerks, width, label="Adaptive")
    axes[1].set_title("Maximum Jerk")
    axes[1].set_ylabel("Jerk (m/s³)")
    axes[1].set_xlabel("Scenario")
    axes[1].set_xticks(x)
    axes[1].set_xticklabels(scenarios)
    axes[1].grid(axis="y")
    axes[1].legend()

    plt.tight_layout()
    plt.savefig(
        "results/adaptive_time_gap_comparison.png",
        dpi=150
    )
    plt.close(fig)

    print("\nComparison report saved.")
    print("Comparison graph saved.")


if __name__ == "__main__":
    main()
