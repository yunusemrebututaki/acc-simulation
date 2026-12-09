from src.road_network import RoadNetwork
from src.ego_lane_change import EgoLaneChangeController

road = RoadNetwork(lane_count=3, lane_width=3.7)

controller = EgoLaneChangeController(
    road=road,
    decision_gap=20.0
)

controller.initialize(1)

vehicles = {
    "Current_Slow_Leader": {
        "position": 15.0,
        "speed": 12.0,
        "lane": 1
    },
    "Safe_Front": {
        "position": 80.0,
        "speed": 20.0,
        "lane": 0
    },
    "Safe_Rear": {
        "position": -50.0,
        "speed": 10.0,
        "lane": 0
    },
    "Unsafe_Front": {
        "position": 10.0,
        "speed": 15.0,
        "lane": 2
    }
}

result = controller.update(
    ego_position=0.0,
    ego_speed=20.0,
    vehicles=vehicles,
    leader_gap=15.0,
    dt=0.05,
    anticipated_speed=12.0
)

print("SAFE LANE CHANGE TEST")
print("---------------------")
print("Current lane:", result["lane"])
print("Target lane:", result["target_lane"])
print("Changing:", result["is_changing"])
print("Events:", result["events"])

assert result["is_changing"]
assert result["target_lane"] == 0

print("\nTEST PASSED: Safe and advantageous lane change accepted.")
