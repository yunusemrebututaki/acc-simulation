import numpy as np

from src import parameters as p
from src.vehicle_model import Vehicle
from src.controller import Controller
from src.scenarios import generate_scenario
from src.kalman import KalmanFilter


def run_trial(scenario_name, mode, initial_gap, initial_lead_speed, seed):

    rng = np.random.default_rng(seed)

    vehicle = Vehicle()
    vehicle.position = 0.0

    controller = Controller()
    kalman = KalmanFilter()

    time = np.arange(
        0,
        p.simulation_time + p.dt,
        p.dt
    )

    lead_data = generate_scenario(scenario_name, time)

    lead_speed = np.asarray(lead_data["speed"]).copy()
    lead_position = np.asarray(lead_data["position"]).copy()

    # Başlangıç hızını rastgele seçilen değere uyarla
    lead_speed += initial_lead_speed - p.lead_initial_speed

    # Başlangıç mesafesini ayarla
    lead_position += initial_gap - p.lead_initial_gap

    accelerations = []
    gaps = []

    cut_in_index = np.searchsorted(time, p.cut_in_time)
    current_lead_position = None

    for i in range(len(time)):

        if scenario_name == "E":

            if i < cut_in_index:
                current_lead_position = lead_position[i]

            elif i == cut_in_index:
                current_lead_position = vehicle.position + p.cut_in_gap

            else:
                current_lead_position += lead_speed[i - 1] * p.dt

            current_lead = current_lead_position

        else:
            current_lead = lead_position[i]

        true_gap = current_lead - vehicle.position
        true_relative_speed = lead_speed[i] - vehicle.speed

        measured_gap = (
            true_gap + rng.normal(0, p.radar_distance_noise)
        )

        measured_relative_speed = (
            true_relative_speed
            + rng.normal(0, p.radar_speed_noise)
        )

        if mode == "Noisy":

            control_gap = measured_gap
            control_relative_speed = measured_relative_speed

        else:

            estimate = kalman.update(
                measured_gap,
                measured_relative_speed
            )

            control_gap = estimate[0]
            control_relative_speed = estimate[1]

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
        gaps.append(true_gap)

    accelerations = np.asarray(accelerations)
    gaps = np.asarray(gaps)

    jerk = np.diff(accelerations) / p.dt

    return {
        "collision": bool(np.any(gaps < 0)),
        "minimum_gap": float(np.min(gaps)),
        "maximum_jerk": float(np.max(np.abs(jerk)))
    }


def run_monte_carlo():

    modes = ["Noisy", "Kalman Filtered"]
    scenarios = ["C", "E"]

    results = {}

    for scenario in scenarios:

        results[scenario] = {}

        for mode in modes:

            trials = []

            for run in range(p.monte_carlo_runs):

                rng = np.random.default_rng(
                    p.random_seed + run
                )

                initial_gap = rng.uniform(40.0, 80.0)
                initial_lead_speed = rng.uniform(20.0, 30.0)

                trial = run_trial(
                    scenario,
                    mode,
                    initial_gap,
                    initial_lead_speed,
                    p.random_seed + run
                )

                trials.append(trial)

            collision_rate = (
                sum(item["collision"] for item in trials)
                / len(trials)
                * 100
            )

            mean_gap = np.mean(
                [item["minimum_gap"] for item in trials]
            )

            minimum_gap = np.min(
                [item["minimum_gap"] for item in trials]
            )

            mean_jerk = np.mean(
                [item["maximum_jerk"] for item in trials]
            )

            results[scenario][mode] = {
                "collision_rate": collision_rate,
                "mean_gap": mean_gap,
                "minimum_gap": minimum_gap,
                "mean_jerk": mean_jerk
            }

    lines = [
        "MONTE CARLO SIMULATION RESULTS",
        f"Number of runs per scenario: {p.monte_carlo_runs}",
        ""
    ]

    for scenario in scenarios:

        lines.append(f"Scenario {scenario}")
        lines.append(
            f"{'Mode':<20}"
            f"{'Collision Rate':<18}"
            f"{'Mean Gap':<14}"
            f"{'Minimum Gap':<15}"
            f"{'Mean Max Jerk'}"
        )

        for mode in modes:

            result = results[scenario][mode]

            lines.append(
                f"{mode:<20}"
                f"{result['collision_rate']:<18.1f}"
                f"{result['mean_gap']:<14.2f}"
                f"{result['minimum_gap']:<15.2f}"
                f"{result['mean_jerk']:.2f}"
            )

        lines.append("")

    report = "\n".join(lines)

    with open(
        "results/monte_carlo_results.txt",
        "w",
        encoding="utf-8"
    ) as file:
        file.write(report)

    print(report)
    print("\nMonte Carlo experiments completed.")


if __name__ == "__main__":
    run_monte_carlo()
