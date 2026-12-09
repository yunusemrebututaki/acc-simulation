import os
import random
import importlib
import io
from contextlib import redirect_stdout, redirect_stderr

os.environ["SDL_VIDEODRIVER"] = "dummy"
os.environ["SDL_AUDIODRIVER"] = "dummy"

import pygame
import src.realtime_simulation as simulation


SEEDS = [11, 22, 33, 44, 55]


def prepare_scenario(sim, seed):
    rng = random.Random(seed)

    ordered_vehicles = sorted(
        sim.vehicles.items(),
        key=lambda item: item[1]["position"]
    )

    previous_position = None

    for vehicle_id, vehicle in ordered_vehicles:
        original_position = vehicle["position"]

        new_position = (
            original_position + rng.uniform(-4.0, 4.0)
        )

        if previous_position is not None:
            new_position = max(
                new_position,
                previous_position + 15.0
            )

        vehicle["position"] = new_position
        previous_position = new_position

        vehicle["speed"] = max(
            5.0,
            min(
                32.0,
                vehicle["speed"] + rng.uniform(-3.0, 3.0)
            )
        )

        lane = int(vehicle["lane"])

        vehicle["lateral_position"] = (
            sim.ROAD.get_lane_center(lane)
        )


def run_scenario(seed):
    global simulation

    simulation = importlib.reload(simulation)

    sim = simulation

    prepare_scenario(sim, seed)

    total_steps = int(
        sim.p.simulation_time / sim.p.dt
    )

    with redirect_stdout(io.StringIO()), redirect_stderr(io.StringIO()):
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

    return result


def main():
    results = []

    print("\nMULTI-SCENARIO COLLISION ROBUSTNESS TEST")
    print("=" * 55)

    for index, seed in enumerate(SEEDS, start=1):
        print(
            f"\nRunning scenario {index}/{len(SEEDS)} "
            f"(seed={seed})..."
        )

        result = run_scenario(seed)
        results.append(result)

        print(
            f"Time: {result['simulation_time']:.1f}s | "
            f"Vehicles: {result['vehicles']} | "
            f"Final speed: {result['final_speed']:.2f} m/s"
        )

        print(
            f"Minimum gap: {result['minimum_gap']:.2f} m | "
            f"Lane changes: {result['lane_changes']} | "
            f"Emergency braking: {result['emergency_events']}"
        )

        print(
            f"Collision pairs: {result['collision_pairs']} | "
            f"Collision: {result['collision']}"
        )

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

    print("\nFINAL ROBUSTNESS SUMMARY")
    print("=" * 55)
    print(f"Total scenarios: {len(results)}")
    print(f"Collision-free scenarios: {collision_free}")
    print(f"Scenarios with collision: {len(results) - collision_free}")
    print(f"Total collision pair episodes: {total_collision_pairs}")

    if valid_gaps:
        print(
            f"Worst minimum gap: {min(valid_gaps):.2f} m"
        )

    print(
        "Overall result:",
        "PASS" if collision_free == len(results) else "REVIEW REQUIRED"
    )


if __name__ == "__main__":
    main()
