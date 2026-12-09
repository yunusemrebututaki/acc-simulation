import os
import random
import importlib
import io
from contextlib import redirect_stdout, redirect_stderr

os.environ["SDL_VIDEODRIVER"] = "dummy"
os.environ["SDL_AUDIODRIVER"] = "dummy"

import pygame
import src.realtime_simulation as simulation


SEEDS = [101, 202, 303, 404, 505, 606, 707, 808, 909, 1001]


def prepare_stress_scenario(sim, seed):
    rng = random.Random(seed)

    ordered_vehicles = sorted(
        sim.vehicles.items(),
        key=lambda item: item[1]["position"]
    )

    previous_position = None

    for vehicle_id, vehicle in ordered_vehicles:
        new_position = vehicle["position"] + rng.uniform(-6.0, 6.0)

        if previous_position is not None:
            new_position = max(
                new_position,
                previous_position + rng.uniform(12.0, 15.0)
            )

        vehicle["position"] = new_position
        previous_position = new_position

        vehicle["speed"] = max(
            4.0,
            min(34.0, vehicle["speed"] + rng.uniform(-6.0, 6.0))
        )

        lane = int(vehicle["lane"])
        vehicle["lateral_position"] = sim.ROAD.get_lane_center(lane)


def run_scenario(seed):
    sim = importlib.reload(simulation)
    prepare_stress_scenario(sim, seed)

    total_steps = int(sim.p.simulation_time / sim.p.dt)

    captured_output = io.StringIO()

    with redirect_stdout(captured_output), redirect_stderr(captured_output):
        for _ in range(total_steps):
            sim.update_simulation()

        result = {
            "seed": seed,
            "vehicles": len(sim.vehicles),
            "simulation_time": sim.simulation_time,
            "final_speed": sim.ego.speed,
            "minimum_gap": sim.minimum_gap,
            "lane_changes": sim.lane_change_count,
            "emergency_events": sim.emergency_count,
            "collision_pairs": sim.global_collision_count,
            "collision": sim.collision
        }

        sim.logger.close(
            sim.simulation_time,
            sim.ego,
            sim.ego_lane,
            sim.collision
        )

    output_lines = captured_output.getvalue().splitlines()

    collision_lines = [
        line.strip()
        for line in output_lines
        if any(
            keyword in line.lower()
            for keyword in ("collision", " çarpış", "crash")
        )
    ]

    result["collision_details"] = collision_lines

    return result


def main():
    results = []

    print("\nACC COLLISION STRESS TEST")
    print("=" * 65)
    print("Scenarios:", len(SEEDS))
    print("Traffic speed variation: +/- 6 m/s")
    print("Minimum initial spacing: 12 m")
    print("=" * 65)

    for index, seed in enumerate(SEEDS, start=1):
        print(f"\nScenario {index}/{len(SEEDS)} | Seed: {seed}")

        result = run_scenario(seed)
        results.append(result)

        print(
            f"Final speed: {result['final_speed']:.2f} m/s | "
            f"Minimum gap: {result['minimum_gap']:.2f} m"
        )

        print(
            f"Lane changes: {result['lane_changes']} | "
            f"Emergency braking: {result['emergency_events']}"
        )

        print(
            f"Collision pairs: {result['collision_pairs']} | "
            f"Collision: {result['collision']}"
        )

        if result["collision"]:
            print("\n  COLLISION DETAILS:")

            if result["collision_details"]:
                for line in result["collision_details"]:
                    print(" ", line)
            else:
                print("  No detailed collision message was captured.")

    pygame.quit()

    collision_free = sum(
        not result["collision"]
        for result in results
    )

    total_collision_pairs = sum(
        result["collision_pairs"]
        for result in results
    )

    valid_gaps = [
        result["minimum_gap"]
        for result in results
        if result["minimum_gap"] != float("inf")
    ]

    print("\nFINAL STRESS TEST SUMMARY")
    print("=" * 65)
    print(f"Total scenarios: {len(results)}")
    print(f"Collision-free scenarios: {collision_free}")
    print(f"Scenarios with collision: {len(results) - collision_free}")
    print(f"Total collision pair episodes: {total_collision_pairs}")

    if valid_gaps:
        print(f"Worst minimum gap: {min(valid_gaps):.2f} m")

    print(
        "Overall result:",
        "PASS" if collision_free == len(results) else "REVIEW REQUIRED"
    )


if __name__ == "__main__":
    main()