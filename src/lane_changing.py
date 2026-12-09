from src.road_network import RoadNetwork


class LaneChanging:

    def __init__(
        self,
        road=None,
        lane_change_duration=3.0,
        min_front_gap=15.0,
        min_rear_gap=10.0,
        safety_buffer=1.0
    ):
        self.road = road if road is not None else RoadNetwork()

        self.lane_change_duration = lane_change_duration
        self.min_front_gap = min_front_gap
        self.min_rear_gap = min_rear_gap
        self.safety_buffer = safety_buffer

        if lane_change_duration <= 0:
            raise ValueError("Lane change duration must be positive.")

        if min_front_gap < 0 or min_rear_gap < 0:
            raise ValueError("Safety gaps cannot be negative.")

        if safety_buffer < 0:
            raise ValueError("Safety buffer cannot be negative.")

        self.current_lane = None
        self.target_lane = None

        self.start_y = None
        self.target_y = None
        self.current_y = None

        self.elapsed_time = 0.0
        self.active_duration = lane_change_duration

        self.is_changing = False
        self.is_aborting = False

    def initialize(self, lane):
        if not self.road.is_valid_lane(lane):
            raise ValueError("Invalid initial lane.")

        self.current_lane = lane
        self.target_lane = lane

        self.start_y = self.road.get_lane_center(lane)
        self.target_y = self.start_y
        self.current_y = self.start_y

        self.elapsed_time = 0.0
        self.active_duration = self.lane_change_duration

        self.is_changing = False
        self.is_aborting = False

        return self.current_y

    def is_lane_change_safe(
        self,
        target_lane,
        ego_position,
        vehicles,
        ego_speed=0.0
    ):
        if not self.road.is_valid_lane(target_lane):
            return False

        horizon = (
            self.lane_change_duration
            + self.safety_buffer
        )

        for vehicle in vehicles.values():

            if vehicle["lane"] != target_lane:
                continue

            gap = vehicle["position"] - ego_position
            other_speed = vehicle.get("speed", 0.0)

            if abs(gap) < 1e-9:
                return False

            if gap > 0:
                closing_speed = max(
                    0.0,
                    ego_speed - other_speed
                )

                predicted_gap = (
                    gap - closing_speed * horizon
                )

                if predicted_gap < self.min_front_gap:
                    return False

            else:
                closing_speed = max(
                    0.0,
                    other_speed - ego_speed
                )

                predicted_gap = (
                    abs(gap) - closing_speed * horizon
                )

                if predicted_gap < self.min_rear_gap:
                    return False

        return True

    def request_lane_change(
        self,
        target_lane,
        ego_position=0.0,
        vehicles=None,
        ego_speed=0.0
    ):
        if self.current_lane is None:
            raise RuntimeError("Initialize lane changing first.")

        if self.is_changing:
            return False

        if target_lane not in self.road.get_adjacent_lanes(
            self.current_lane
        ):
            return False

        if vehicles is None:
            vehicles = {}

        if not self.is_lane_change_safe(
            target_lane,
            ego_position,
            vehicles,
            ego_speed
        ):
            return False

        self.start_y = self.road.get_lane_center(
            self.current_lane
        )

        self.target_y = self.road.get_lane_center(
            target_lane
        )

        self.current_y = self.start_y
        self.target_lane = target_lane

        self.elapsed_time = 0.0
        self.active_duration = self.lane_change_duration

        self.is_changing = True
        self.is_aborting = False

        return True

    def abort_lane_change(
        self,
        current_y=None,
        return_duration=0.75
    ):
        if not self.is_changing or self.is_aborting:
            return False

        if return_duration <= 0:
            raise ValueError("Return duration must be positive.")

        if current_y is not None:
            self.current_y = current_y

        self.start_y = self.current_y

        self.target_lane = self.current_lane
        self.target_y = self.road.get_lane_center(
            self.current_lane
        )

        self.elapsed_time = 0.0
        self.active_duration = return_duration

        self.is_aborting = True

        return True

    def update(self, dt):
        if dt <= 0:
            raise ValueError("Time step must be positive.")

        if self.current_lane is None:
            raise RuntimeError("Initialize lane changing first.")

        if not self.is_changing:
            self.current_y = self.road.get_lane_center(
                self.current_lane
            )
            return self.current_y

        self.elapsed_time = min(
            self.elapsed_time + dt,
            self.active_duration
        )

        progress = min(
            self.elapsed_time / self.active_duration,
            1.0
        )

        smooth_progress = (
            3 * progress**2 - 2 * progress**3
        )

        self.current_y = (
            self.start_y
            + (self.target_y - self.start_y)
            * smooth_progress
        )

        if self.elapsed_time >= self.active_duration - 1e-9:
            self.current_lane = self.target_lane
            self.current_y = self.target_y

            self.is_changing = False
            self.is_aborting = False

            self.elapsed_time = 0.0
            self.active_duration = self.lane_change_duration

        return self.current_y