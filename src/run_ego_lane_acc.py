from src.road_network import RoadNetwork
from src.vehicle_model import Vehicle
from src.controller import Controller
from src.traffic_manager import TrafficManager
from src.traffic_lane_change import TrafficLaneChangeManager
from src.ego_lane_change import EgoLaneChangeController
from src.lane_keeping import LaneKeeping
from src import parameters as p


road = RoadNetwork(lane_count=3, lane_width=3.7)

ego = Vehicle(position=0.0, speed=20.0)
ego_lane = 1
ego_y = road.get_lane_center(ego_lane)

acc = Controller()
traffic_manager = TrafficManager(ego_lane=ego_lane)

ego_lane_controller = EgoLaneChangeController(
    road=road,
    decision_gap=20.0,
    lane_change_duration=3.0,
    min_front_gap=15.0,
    min_rear_gap=10.0,
    safety_buffer=2.0,
    lane_change_cooldown=5.0
)

ego_lane_controller.initialize(ego_lane)

lane_keeping = LaneKeeping(road=road)

traffic_lane_manager = TrafficLaneChangeManager(
    road=road,
    decision_gap=25.0
)

vehicles = {
    "Slow_Leader": {
        "position": 25.0,
        "speed": 12.0,
        "lane": 1
    },
    "Left_Front": {
        "position": 80.0,
        "speed": 22.0,
        "lane": 0
    },
    "Left_Rear": {
        "position": -35.0,
        "speed": 18.0,
        "lane": 0
    },
    "Right_Blocker": {
        "position": 10.0,
        "speed": 15.0,
        "lane": 2
    }
}

dt = p.dt
steps = int(20.0 / dt)

minimum_front_gap = float("inf")
minimum_rear_gap = float("inf")

collision = False
emergency_count = 0
lane_events = []

print("INTEGRATED ACC + SAFE EGO LANE CHANGE")
print("-------------------------------------")

for step in range(steps):
    time = step * dt

    # Move traffic vehicles
    for vehicle in vehicles.values():
        vehicle["position"] += vehicle["speed"] * dt

    # Detect current leader
    traffic_manager.ego_lane = ego_lane

    traffic = traffic_manager.update(
        ego.position,
        vehicles
    )

    gap = traffic["gap"]

    # Estimate ego speed using current ACC leader
    anticipated_speed = (
        traffic["speed"]
        if traffic["leader_id"] is not None
        else ego.speed
    )

    # Ego lane-change decision
    lane_result = ego_lane_controller.update(
        ego_position=ego.position,
        ego_speed=ego.speed,
        vehicles=vehicles,
        leader_gap=gap,
        dt=dt,
        anticipated_speed=anticipated_speed
    )

    for event in lane_result["events"]:
        lane_events.append(event)
        print(f"Time {time:.2f} s | Ego event: {event}")

    previous_lane = ego_lane
    ego_lane = lane_result["lane"]

    # Refresh leader after completed lane change
    if ego_lane != previous_lane:
        traffic_manager.ego_lane = ego_lane
        traffic = traffic_manager.update(
            ego.position,
            vehicles
        )

    # Ego safety information
    ego_safety_data = {
        "position": ego.position,
        "speed": ego.speed,
        "lane": ego_lane
    }

    protected_target_lane = (
        lane_result["target_lane"]
        if lane_result["is_changing"]
        else None
    )

    # Protect ego current and target lanes
    traffic_events = traffic_lane_manager.update(
        vehicles,
        dt,
        ego_vehicle=ego_safety_data,
        ego_target_lane=protected_target_lane
    )

    for event in traffic_events:
        lane_events.append(event)
        print(f"Time {time:.2f} s | Traffic event: {event}")

    # Refresh leader after traffic lane changes
    if traffic_events:
        traffic_manager.ego_lane = ego_lane
        traffic = traffic_manager.update(
            ego.position,
            vehicles
        )

    # Lateral position control
    ego_y = lane_result["lateral_position"]

    if not lane_result["is_changing"]:
        keeping = lane_keeping.update(
            ego_y,
            ego_lane,
            dt
        )
        ego_y = keeping["lateral_position"]

    # ACC control
    if traffic["leader_id"] is None:
        command = acc.speed_control(ego.speed)
        emergency = False

    else:
        gap = traffic["gap"]

        emergency = acc.safety_control(
            gap,
            ego.speed,
            traffic["speed"]
        )

        command = acc.distance_control(
            ego.speed,
            gap,
            traffic["speed"]
        )

        if emergency:
            command = p.brake_emergency
            emergency_count += 1

        if gap <= 0:
            collision = True

    # Update ego vehicle
    ego.update(command, emergency=emergency)

    # Measure distances in current discrete lane
    for vehicle_id, vehicle in vehicles.items():
        if vehicle["lane"] != ego_lane:
            continue

        relative_gap = vehicle["position"] - ego.position

        if relative_gap > 0:
            minimum_front_gap = min(
                minimum_front_gap,
                relative_gap
            )
        elif relative_gap < 0:
            minimum_rear_gap = min(
                minimum_rear_gap,
                abs(relative_gap)
            )

        if abs(relative_gap) < 2.0:
            collision = True

    if step % 100 == 0:
        gap_text = (
            f"{traffic['gap']:.2f} m"
            if traffic["gap"] is not None
            else "No leader"
        )

        print(
            f"Time {time:.1f} s | "
            f"Lane {ego_lane} | "
            f"Speed {ego.speed:.2f} m/s | "
            f"Gap {gap_text} | "
            f"Lateral Y {ego_y:.3f} m"
        )


print("\nFINAL RESULTS")
print("-------------")

print(f"Collision: {collision}")
print(f"Final speed: {ego.speed:.2f} m/s")
print(f"Final position: {ego.position:.2f} m")
print(f"Final lane: {ego_lane}")
print(f"Final lateral position: {ego_y:.3f} m")
print(f"Minimum front separation: {minimum_front_gap:.2f} m")
print(f"Minimum rear separation: {minimum_rear_gap:.2f} m")
print(f"Lane change events: {len(lane_events)}")
print(f"Emergency activations: {emergency_count}")

print("\nFINAL TRAFFIC")
print("-------------")

for vehicle_id, vehicle in vehicles.items():
    print(
        f"{vehicle_id}: "
        f"Lane {vehicle['lane']}, "
        f"Position {vehicle['position']:.2f} m, "
        f"Speed {vehicle['speed']:.2f} m/s"
    )
