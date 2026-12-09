from src.road_network import RoadNetwork
from src.ego_lane_change import EgoLaneChangeController

road = RoadNetwork(lane_count=3, lane_width=3.7)

controller = EgoLaneChangeController(
    road=road,
    decision_gap=30.0
)

controller.initialize(lane=1)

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

ego_position = 0.0
ego_speed = 20.0
dt = 0.05

print("EGO LANE CHANGE CONTROLLER TEST")
print("--------------------------------")

first_result = controller.update(
    ego_position=ego_position,
    ego_speed=ego_speed,
    vehicles=vehicles,
    leader_gap=25.0,
    dt=dt
)

print("Initial decision:")
print(first_result)

for step in range(1, 100):
    result = controller.update(
        ego_position=ego_position,
        ego_speed=ego_speed,
        vehicles=vehicles,
        leader_gap=25.0,
        dt=dt
    )

    if result["events"]:
        print(f"Time {step * dt:.2f} s: {result['events']}")

print("\nFINAL RESULT")
print("------------")
print(f"Current lane: {result['lane']}")
print(f"Lateral position: {result['lateral_position']:.2f} m")
print(f"Target lane: {result['target_lane']}")
print(f"Changing: {result['is_changing']}")

print(
    "Expected lane center:",
    f"{road.get_lane_center(0):.2f} m"
)
