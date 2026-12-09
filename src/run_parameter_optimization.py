import itertools
import numpy as np

from src import parameters as p
from src.vehicle_model import Vehicle
from src.controller import Controller
from src.scenarios import generate_scenario


def simulate_scenario(scenario_name):
    vehicle = Vehicle()
    controller = Controller()

    time = np.arange(0, p.simulation_time + p.dt, p.dt)

    lead_data = generate_scenario(scenario_name, time)
    lead_speed = lead_data["speed"]
    original_position = lead_data["position"]

    gaps = []
    accelerations = []
    ego_speeds = []

    collision = False
    emergency_count = 0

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
            emergency_count += 1

        result = vehicle.update(command, emergency=emergency)

        if gap < 0:
            collision = True

        gaps.append(gap)
        accelerations.append(result["acceleration"])
        ego_speeds.append(result["speed"])

    gaps = np.asarray(gaps)
    accelerations = np.asarray(accelerations)
    ego_speeds = np.asarray(ego_speeds)

    target_gaps = p.standstill_gap + p.time_gap * ego_speeds

    gap_rmse = np.sqrt(np.mean((gaps - target_gaps) ** 2))

    jerk = np.diff(accelerations) / p.dt
    maximum_jerk = (
        np.max(np.abs(jerk)) if len(jerk) else 0.0
    )

    minimum_gap = np.min(gaps)

    return {
        "collision": collision,
        "minimum_gap": float(minimum_gap),
        "gap_rmse": float(gap_rmse),
        "maximum_jerk": float(maximum_jerk),
        "emergency_count": emergency_count
    }


def calculate_score(results):
    total_score = 0.0

    for result in results.values():

        score = result["gap_rmse"]
        score += 0.2 * result["maximum_jerk"]

        if result["minimum_gap"] < p.standstill_gap:
            score += 100 * (
                p.standstill_gap - result["minimum_gap"]
            )

        if result["collision"]:
            score += 10000

        total_score += score

    return total_score / len(results)


def evaluate_parameters(values):
    p.kp_speed = values["kp_speed"]
    p.k_gap = values["k_gap"]
    p.k_speed_diff = values["k_speed_diff"]
    p.time_gap = values["time_gap"]

    results = {}

    for scenario in ["A", "B", "C", "D", "E"]:
        results[scenario] = simulate_scenario(scenario)

    score = calculate_score(results)

    return score, results


def main():

    original_parameters = {
        "kp_speed": p.kp_speed,
        "k_gap": p.k_gap,
        "k_speed_diff": p.k_speed_diff,
        "time_gap": p.time_gap
    }

    search_space = {
        "kp_speed": [0.3, 0.4, 0.5],
        "k_gap": [0.15, 0.25, 0.35],
        "k_speed_diff": [0.5, 0.8, 1.1],
        "time_gap": [1.2, 1.5, 1.8]
    }

    combinations = list(itertools.product(
        search_space["kp_speed"],
        search_space["k_gap"],
        search_space["k_speed_diff"],
        search_space["time_gap"]
    ))

    results = []

    print("AUTOMATED PARAMETER OPTIMIZATION")
    print("--------------------------------")
    print(f"Parameter combinations: {len(combinations)}")
    print("Scenarios: A, B, C, D, E")
    print("Optimization started...\n")

    for index, combination in enumerate(combinations, start=1):

        values = dict(zip(search_space.keys(), combination))

        score, scenario_results = evaluate_parameters(values)

        results.append({
            "score": score,
            "parameters": values,
            "scenarios": scenario_results
        })

        if index % 10 == 0:
            print(f"Evaluated: {index}/{len(combinations)}")

    results.sort(key=lambda item: item["score"])

    baseline_score, baseline_results = evaluate_parameters(
        original_parameters
    )

    best = results[0]

    print("\nBASELINE PARAMETERS")
    print("-------------------")
    print(f"Score: {baseline_score:.4f}")

    print("\nBEST PARAMETERS")
    print("---------------")
    print(f"Score: {best['score']:.4f}")

    for name, value in best["parameters"].items():
        print(f"{name}: {value}")

    print("\nBASELINE VS OPTIMIZED")
    print("---------------------")
    print(f"{'Scenario':<12}{'Baseline Gap':>15}{'Optimized Gap':>17}")
    print("-" * 44)

    for scenario in ["A", "B", "C", "D", "E"]:
        baseline_gap = baseline_results[scenario]["minimum_gap"]
        optimized_gap = best["scenarios"][scenario]["minimum_gap"]

        print(
            f"{scenario:<12}"
            f"{baseline_gap:>15.2f}"
            f"{optimized_gap:>17.2f}"
        )

    print("\nOPTIMIZED SCENARIO RESULTS")
    print("-------------------------")

    for scenario, result in best["scenarios"].items():
        print(
            f"{scenario}: "
            f"Min Gap={result['minimum_gap']:.2f} m, "
            f"Gap RMSE={result['gap_rmse']:.2f} m, "
            f"Max Jerk={result['maximum_jerk']:.2f} m/s^3, "
            f"Collision={result['collision']}"
        )

    print("\nOptimization completed.")
    print("Original parameters have not been permanently changed.")


if __name__ == "__main__":
    main()
