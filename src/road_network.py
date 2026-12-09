class RoadNetwork:
    def __init__(self, lane_count=3, lane_width=3.7):
        if lane_count < 1:
            raise ValueError("Lane count must be at least 1.")

        if lane_width <= 0:
            raise ValueError("Lane width must be positive.")

        self.lane_count = lane_count
        self.lane_width = lane_width
        self.road_width = lane_count * lane_width

    def is_valid_lane(self, lane):
        return isinstance(lane, int) and 0 <= lane < self.lane_count

    def get_lane_center(self, lane):
        if not self.is_valid_lane(lane):
            raise ValueError(f"Invalid lane: {lane}")

        return (lane + 0.5) * self.lane_width

    def get_lane_bounds(self, lane):
        if not self.is_valid_lane(lane):
            raise ValueError(f"Invalid lane: {lane}")

        lower = lane * self.lane_width
        upper = (lane + 1) * self.lane_width

        return lower, upper

    def get_adjacent_lanes(self, lane):
        if not self.is_valid_lane(lane):
            raise ValueError(f"Invalid lane: {lane}")

        adjacent = []

        if lane > 0:
            adjacent.append(lane - 1)

        if lane < self.lane_count - 1:
            adjacent.append(lane + 1)

        return adjacent

    def get_lane_from_y(self, lateral_position):
        if not 0 <= lateral_position < self.road_width:
            return None

        lane = int(lateral_position // self.lane_width)
        return lane

    def get_lane_centerline(self):
        return [
            self.get_lane_center(lane)
            for lane in range(self.lane_count)
        ]
