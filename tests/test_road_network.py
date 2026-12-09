from src.road_network import RoadNetwork

road = RoadNetwork(lane_count=3, lane_width=3.7)

print("MULTI-LANE ROAD TEST")
print("--------------------")
print(f"Lane count: {road.lane_count}")
print(f"Lane width: {road.lane_width:.2f} m")
print(f"Total road width: {road.road_width:.2f} m")

for lane in range(road.lane_count):
    lower, upper = road.get_lane_bounds(lane)

    print(
        f"Lane {lane}: "
        f"Center={road.get_lane_center(lane):.2f} m, "
        f"Bounds=({lower:.2f}, {upper:.2f}) m, "
        f"Adjacent={road.get_adjacent_lanes(lane)}"
    )

print("\nLane detection tests:")

for y in [1.0, 4.0, 8.0, 11.5]:
    print(f"Y={y:.2f} m -> Lane {road.get_lane_from_y(y)}")
