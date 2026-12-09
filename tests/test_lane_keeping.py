from src.road_network import RoadNetwork
from src.lane_keeping import LaneKeeping

road = RoadNetwork(lane_count=3, lane_width=3.7)
controller = LaneKeeping(road)

lateral_position = 6.0
target_lane = 1

print("LANE KEEPING TEST")
print("-----------------")
print(f"Initial position: {lateral_position:.2f} m")
print(f"Target lane: {target_lane}")

for step in range(1, 101):
    result = controller.update(
        lateral_position,
        target_lane,
        0.05
    )

    lateral_position = result["lateral_position"]

    if step % 20 == 0:
        print(
            f"Time: {step * 0.05:.2f} s | "
            f"Position: {lateral_position:.3f} m | "
            f"Error: {result['error']:.3f} m"
        )

print("\nFINAL RESULT")
print("------------")
print(f"Target center: {road.get_lane_center(target_lane):.2f} m")
print(f"Final position: {lateral_position:.3f} m")
print(f"Final error: {abs(lateral_position - road.get_lane_center(target_lane)):.3f} m")
