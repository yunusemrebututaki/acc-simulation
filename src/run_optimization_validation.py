from src import parameters as p
from src.run_parameter_optimization import evaluate_parameters


def main():

    baseline = {
        "kp_speed": 0.4,
        "k_gap": 0.25,
        "k_speed_diff": 0.8,
        "time_gap": 1.5
    }

    optimized = {
        "kp_speed": 0.5,
        "k_gap": 0.25,
        "k_speed_diff": 0.5,
        "time_gap": 1.8
    }

    original = {
        "kp_speed": p.kp_speed,
        "k_gap": p.k_gap,
        "k_speed_diff": p.k_speed_diff,
        "time_gap": p.time_gap
    }

    try:
        baseline_score, baseline_results = evaluate_parameters(baseline)
        optimized_score, optimized_results = evaluate_parameters(optimized)

        print("OPTIMIZATION VALIDATION")
        print("-----------------------")
        print(f"Baseline score:  {baseline_score:.4f}")
        print(f"Optimized score: {optimized_score:.4f}")

        improvement = (
            (baseline_score - optimized_score)
            / baseline_score * 100
        )

        print(f"Score improvement: {improvement:.2f}%")

        print("\nDETAILED SCENARIO COMPARISON")
        print("---------------------------")

        for scenario in ["A", "B", "C", "D", "E"]:

            base = baseline_results[scenario]
            opt = optimized_results[scenario]

            print(f"\nScenario {scenario}")
            print(
                f"Minimum gap: "
                f"{base['minimum_gap']:.2f} m -> "
                f"{opt['minimum_gap']:.2f} m"
            )
            print(
                f"Gap RMSE: "
                f"{base['gap_rmse']:.2f} m -> "
                f"{opt['gap_rmse']:.2f} m"
            )
            print(
                f"Maximum jerk: "
                f"{base['maximum_jerk']:.2f} -> "
                f"{opt['maximum_jerk']:.2f} m/s^3"
            )
            print(
                f"Collision: "
                f"{base['collision']} -> {opt['collision']}"
            )
            print(
                f"Emergency braking events: "
                f"{base['emergency_count']} -> "
                f"{opt['emergency_count']}"
            )

        print("\nSAFETY CHECK")
        print("------------")

        all_safe = all(
            not result["collision"]
            for result in optimized_results.values()
        )

        print(f"Optimized collision-free: {all_safe}")

        minimum_gap = min(
            result["minimum_gap"]
            for result in optimized_results.values()
        )

        maximum_jerk = max(
            result["maximum_jerk"]
            for result in optimized_results.values()
        )

        print(f"Worst minimum gap: {minimum_gap:.2f} m")
        print(f"Worst maximum jerk: {maximum_jerk:.2f} m/s^3")

    finally:
        for name, value in original.items():
            setattr(p, name, value)


if __name__ == "__main__":
    main()
