from src.road_network import RoadNetwork
from src.lane_changing import LaneChanging

road = RoadNetwork(lane_count=3, lane_width=3.7)

print("SAFE LANE CHANGE TEST")
print("---------------------")

vehicle = LaneChanging(road)
vehicle.initialize(1)

safe_traffic = {
    "front": {"position": 30.0, "lane": 2},
    "rear": {"position": -20.0, "lane": 2}
}

result = vehicle.request_lane_change(
    target_lane=2,
    ego_position=0.0,
    vehicles=safe_traffic
)

print(f"Safe request accepted: {result}")

print("\nUNSAFE FRONT GAP TEST")
print("---------------------")

vehicle = LaneChanging(road)
vehicle.initialize(1)

unsafe_front_traffic = {
    "front": {"position": 8.0, "lane": 2}
}

result = vehicle.request_lane_change(
    target_lane=2,
    ego_position=0.0,
    vehicles=unsafe_front_traffic
)

print(f"Unsafe front request accepted: {result}")

print("\nUNSAFE REAR GAP TEST")
print("--------------------")

vehicle = LaneChanging(road)
vehicle.initialize(1)

unsafe_rear_traffic = {
    "rear": {"position": -5.0, "lane": 2}
}

result = vehicle.request_lane_change(
    target_lane=2,
    ego_position=0.0,
    vehicles=unsafe_rear_traffic
)

print(f"Unsafe rear request accepted: {result}")
