import csv
import json
from pathlib import Path

from src import parameters as p
from src.vehicle_model import Vehicle
from src.controller import Controller
from src.road_network import RoadNetwork
from src.ego_lane_change import EgoLaneChangeController
from src.emergency_scenario import EmergencyScenario
from src.traffic_collision_safety import TrafficCollisionSafety


DT = p.dt
RESULTS_DIR = Path("results")
RESULTS_DIR.mkdir(exist_ok=True)

results = []


def record(name, passed, metrics):
    result = {
        "scenario": name,
        "status": "PASS" if passed else "FAIL",
        "metrics": metrics
    }
    results.append(result)

    print(f"\n{name}")
    print("-" * 55)
    print(f"Status: {result['status']}")

    for key, value in metrics.items():
        print(f"{key}: {value}")


def run_normal_driving():
    vehicle = Vehicle()
    controller = Controller()

    for _ in range(int(10.0 / DT)):
        command = controller.speed_control(vehicle.speed)
        vehicle.update(command)

    passed = (
        vehicle.speed > p.ego_initial_speed
        and vehicle.speed <= p.set_speed + 0.1
    )

    record(
        "1 - Normal Driving / ACC Speed Control",
        passed,
        {
            "Initial speed": p.ego_initial_speed,
            "Final speed": round(vehicle.speed, 2),
            "Target speed": p.set_speed
        }
    )


def run_slow_leader():
    vehicle = Vehicle()
    controller = Controller()

    lead_position = 60.0
    lead_speed = 15.0
    minimum_gap = float("inf")
    collision = False

    for _ in range(int(12.0 / DT)):
        gap = lead_position - vehicle.position
        minimum_gap = min(minimum_gap, gap)

        emergency = controller.safety_control(
            gap, vehicle.speed, lead_speed
        )

        command = controller.distance_control(
            vehicle.speed, gap, lead_speed
        )

        if emergency:
            command = p.brake_emergency

        vehicle.update(command, emergency=emergency)

        lead_position += lead_speed * DT

        if gap <= 0:
            collision = True

    passed = not collision and minimum_gap > 0

    record(
        "2 - Slow Lead / Distance Keeping",
        passed,
        {
            "Lead speed": lead_speed,
            "Minimum gap": round(minimum_gap, 2),
            "Final ego speed": round(vehicle.speed, 2),
            "Collision": collision
        }
    )


def run_sudden_braking():
    vehicle = Vehicle()
    controller = Controller()
    emergency_scenario = EmergencyScenario()

    lead = {
        "position": 55.0,
        "speed": 20.0,
        "lane": 1
    }

    emergency_started = False
    ego_emergency_braking = False
    minimum_gap = float("inf")

    duration = 20.0
    steps = int(duration / DT)

    for step in range(steps):
        simulation_time = step * DT

        vehicles = {"Lead": lead}

        events = emergency_scenario.update(
            simulation_time,
            vehicles,
            DT,
            ego_position=vehicle.position,
            ego_lane=1
        )

        if any(
            event["event"] == "SUDDEN_BRAKING_STARTED"
            for event in events
        ):
            emergency_started = True

        gap = lead["position"] - vehicle.position
        minimum_gap = min(minimum_gap, gap)

        emergency = controller.safety_control(
            gap, vehicle.speed, lead["speed"]
        )

        if emergency:
            ego_emergency_braking = True

        command = controller.distance_control(
            vehicle.speed,
            gap,
            lead["speed"]
        )

        if emergency:
            command = p.brake_emergency

        vehicle.update(command, emergency=emergency)

        lead["position"] += lead["speed"] * DT

    passed = emergency_started and minimum_gap > 0

    record(
        "3 - Sudden Braking / Ego Response",
        passed,
        {
            "Sudden braking triggered": emergency_started,
            "Ego emergency braking": ego_emergency_braking,
            "Minimum gap": round(minimum_gap, 2),
            "Final ego speed": round(vehicle.speed, 2),
            "Final lead speed": round(lead["speed"], 2)
        }
    )


def run_safe_lane_change():
    road = RoadNetwork(lane_count=3, lane_width=3.7)

    controller = EgoLaneChangeController(road=road)
    controller.initialize(1)

    vehicles = {
        "Slow_Leader": {
            "position": 25.0,
            "speed": 15.0,
            "lane": 1
        }
    }

    first_result = controller.update(
        ego_position=0.0,
        ego_speed=20.0,
        vehicles=vehicles,
        leader_gap=25.0,
        dt=DT
    )

    started = first_result["is_changing"] or any(
        event["event"] == "EGO_LANE_CHANGE_STARTED"
        for event in first_result["events"]
    )

    for _ in range(int(4.0 / DT)):
        result = controller.update(
            ego_position=0.0,
            ego_speed=20.0,
            vehicles=vehicles,
            leader_gap=25.0,
            dt=DT
        )

    completed = (
        not result["is_changing"]
        and result["lane"] == 0
    )

    passed = started and completed

    record(
        "4 - Safe Lane Change",
        passed,
        {
            "Lane change started": started,
            "Lane change completed": completed,
            "Final lane": result["lane"],
            "Final lateral position": round(
                result["lateral_position"], 2
            )
        }
    )


def run_unsafe_lane_change():
    road = RoadNetwork(lane_count=3, lane_width=3.7)

    controller = EgoLaneChangeController(road=road)
    controller.initialize(1)

    vehicles = {
        "Slow_Leader": {
            "position": 25.0,
            "speed": 15.0,
            "lane": 1
        },
        "Fast_Rear": {
            "position": -5.0,
            "speed": 35.0,
            "lane": 0
        }
    }

    evaluation = controller._evaluate_target_lane(
        target_lane=0,
        ego_position=0.0,
        ego_speed=20.0,
        vehicles=vehicles
    )

    result = controller.update(
        ego_position=0.0,
        ego_speed=20.0,
        vehicles=vehicles,
        leader_gap=25.0,
        dt=DT
    )

    rejected = (
        not evaluation["safe"]
        and result["lane"] != 0
        and result["target_lane"] != 0
    )

    record(
        "5 - Unsafe Lane Change Rejection",
        rejected,
        {
            "Target lane": 0,
            "Evaluation reason": evaluation["reason"],
            "Predicted rear gap": round(
                evaluation.get("predicted_rear_gap", 0.0), 2
            ),
            "Lane change rejected": rejected,
            "Current lane": result["lane"]
        }
    )


def run_fast_rear_approach():
    safety = TrafficCollisionSafety()

    vehicles = {
        "Ego": {
            "position": 100.0,
            "speed": 20.0,
            "lane": 1
        },
        "Fast_Rear": {
            "position": 85.0,
            "speed": 35.0,
            "lane": 1
        }
    }

    old_speed = vehicles["Fast_Rear"]["speed"]

    events = safety.update(vehicles, DT)

    new_speed = vehicles["Fast_Rear"]["speed"]

    braking = any(
        event["event"] == "COLLISION_AVOIDANCE_BRAKING"
        for event in events
    )

    passed = braking and new_speed < old_speed

    record(
        "6 - Fast Rear Vehicle / Collision Avoidance",
        passed,
        {
            "Initial rear speed": old_speed,
            "Final rear speed": round(new_speed, 2),
            "Braking activated": braking,
            "Speed reduction": round(old_speed - new_speed, 2)
        }
    )


def run_traffic_density():
    safety = TrafficCollisionSafety()

    vehicles = {}

    speeds = [32.0, 20.0, 33.0, 18.0]

    for lane in range(3):
        for index in range(4):
            vehicle_id = f"L{lane}_V{index}"

            vehicles[vehicle_id] = {
                "position": index * 18.0,
                "speed": speeds[index],
                "lane": lane
            }

    braking_events = safety.update(vehicles, DT)
    collisions = safety.check_collisions(vehicles)

    passed = (
        len(vehicles) == 12
        and len(collisions) == 0
    )

    record(
        "7 - Traffic Density / Multiple Vehicles",
        passed,
        {
            "Vehicle count": len(vehicles),
            "Lane count": 3,
            "Braking events": len(braking_events),
            "Collision count": len(collisions)
        }
    )


def run_collision_check():
    safety = TrafficCollisionSafety()

    vehicles = {
        "Vehicle_A": {
            "position": 100.0,
            "speed": 10.0,
            "lane": 1
        },
        "Vehicle_B": {
            "position": 103.0,
            "speed": 10.0,
            "lane": 1
        },
        "Vehicle_C": {
            "position": 100.0,
            "speed": 10.0,
            "lane": 0
        }
    }

    collisions = safety.check_collisions(vehicles)

    expected_collision = (
        len(collisions) == 1
        and collisions[0]["front_vehicle"] == "Vehicle_B"
        and collisions[0]["rear_vehicle"] == "Vehicle_A"
    )

    record(
        "8 - Physical Collision Detection",
        expected_collision,
        {
            "Detected collision count": len(collisions),
            "Expected collision count": 1,
            "Collision pair": (
                f'{collisions[0]["rear_vehicle"]} - '
                f'{collisions[0]["front_vehicle"]}'
                if collisions else "None"
            ),
            "Adjacent lane correctly ignored": (
                all(
                    "Vehicle_C" not in (
                        item["front_vehicle"],
                        item["rear_vehicle"]
                    )
                    for item in collisions
                )
            )
        }
    )


def save_reports():
    csv_path = RESULTS_DIR / "controlled_scenarios.csv"
    txt_path = RESULTS_DIR / "controlled_scenarios_summary.txt"

    with csv_path.open(
        "w", newline="", encoding="utf-8-sig"
    ) as file:
        writer = csv.DictWriter(
            file,
            fieldnames=["scenario", "status", "metrics"]
        )
        writer.writeheader()

        for result in results:
            writer.writerow({
                "scenario": result["scenario"],
                "status": result["status"],
                "metrics": json.dumps(
                    result["metrics"],
                    ensure_ascii=False
                )
            })

    passed = sum(
        result["status"] == "PASS"
        for result in results
    )

    with txt_path.open("w", encoding="utf-8") as file:
        file.write("CONTROLLED ACC SCENARIO TEST\n")
        file.write("=" * 60 + "\n\n")

        for result in results:
            file.write(
                f'{result["scenario"]}\n'
                f'Status: {result["status"]}\n'
            )

            for key, value in result["metrics"].items():
                file.write(f"{key}: {value}\n")

            file.write("\n")

        file.write("=" * 60 + "\n")
        file.write(f"Total scenarios: {len(results)}\n")
        file.write(f"Passed: {passed}\n")
        file.write(f"Failed: {len(results) - passed}\n")

    print("\n" + "=" * 60)
    print("CONTROLLED SCENARIO TEST SUMMARY")
    print("=" * 60)
    print(f"Total scenarios: {len(results)}")
    print(f"Passed: {passed}")
    print(f"Failed: {len(results) - passed}")
    print(f"CSV report: {csv_path}")
    print(f"TXT report: {txt_path}")


if __name__ == "__main__":
    print("=" * 60)
    print("DETERMINISTIC CONTROLLED ACC SCENARIOS")
    print("=" * 60)

    run_normal_driving()
    run_slow_leader()
    run_sudden_braking()
    run_safe_lane_change()
    run_unsafe_lane_change()
    run_fast_rear_approach()
    run_traffic_density()
    run_collision_check()

    save_reports()
