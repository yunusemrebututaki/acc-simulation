from src.road_network import RoadNetwork
from src.lane_changing import LaneChanging

road = RoadNetwork(lane_count=3, lane_width=3.7)
vehicle = LaneChanging(road, lane_change_duration=3.0)

vehicle.initialize(1)

print("LANE CHANGE TEST")
print("----------------")
print(f"Initial lane: {vehicle.current_lane}")

accepted = vehicle.request_lane_change(2)
print(f"Change request accepted: {accepted}")

for step in range(1, 61):
    y = vehicle.update(0.05)

    if step % 10 == 0:
        print(
            f"Time: {step * 0.05:.2f} s | "
            f"Lateral position: {y:.2f} m | "
            f"Changing: {vehicle.is_changing}"
        )

print(f"\nFinal lane: {vehicle.current_lane}")
print(f"Final lateral position: {vehicle.road.get_lane_center(vehicle.current_lane):.2f} m")

print("\nINVALID CHANGE TEST")
print("-------------------")
print(f"Non-adjacent lane request: {vehicle.request_lane_change(0)}")
