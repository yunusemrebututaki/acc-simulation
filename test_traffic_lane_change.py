from src.road_network import RoadNetwork
from src.traffic_lane_change import TrafficLaneChangeManager

road = RoadNetwork(lane_count=3, lane_width=3.7)

manager = TrafficLaneChangeManager(
    road=road,
    lane_change_duration=3.0
)

vehicles = {
    "Vehicle_A": {
        "position": 0.0,
        "speed": 15.0,
        "lane": 1
    },
    "Vehicle_B": {
        "position": 15.0,
        "speed": 10.0,
        "lane": 1
    }
}

print("AUTOMATIC TRAFFIC LANE CHANGE TEST")
print("----------------------------------")

for step in range(1, 81):
    for vehicle in vehicles.values():
        vehicle["position"] += vehicle["speed"] * 0.05

    events = manager.update(vehicles, 0.05)

    for event in events:
        print(event)

    if step % 20 == 0:
        print(
            f"Time: {step * 0.05:.2f} s | "
            f"Vehicle_A lane: {vehicles['Vehicle_A']['lane']} | "
            f"Vehicle_B lane: {vehicles['Vehicle_B']['lane']}"
        )

print("\nFINAL VEHICLE STATES")
print("--------------------")

for vehicle_id, vehicle in vehicles.items():
    print(
        f"{vehicle_id}: "
        f"Lane={vehicle['lane']}, "
        f"Position={vehicle['position']:.2f} m, "
        f"Lateral={vehicle['lateral_position']:.2f} m"
    )
