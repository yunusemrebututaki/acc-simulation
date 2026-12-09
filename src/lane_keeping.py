class LaneKeeping:
    def __init__(self, road, kp=1.5, kd=0.8, max_lateral_speed=1.5):
        self.road = road
        self.kp = kp
        self.kd = kd
        self.max_lateral_speed = max_lateral_speed
        self.previous_error = 0.0

    def update(self, lateral_position, target_lane, dt):
        if dt <= 0:
            raise ValueError("Time step must be positive.")

        if not self.road.is_valid_lane(target_lane):
            raise ValueError("Invalid target lane.")

        target_position = self.road.get_lane_center(target_lane)

        error = target_position - lateral_position
        derivative = (error - self.previous_error) / dt

        lateral_speed = (
            self.kp * error
            + self.kd * derivative
        )

        lateral_speed = max(
            -self.max_lateral_speed,
            min(self.max_lateral_speed, lateral_speed)
        )

        self.previous_error = error

        new_position = lateral_position + lateral_speed * dt

        lower, upper = self.road.get_lane_bounds(target_lane)
        new_position = max(lower, min(upper, new_position))

        return {
            "lateral_position": new_position,
            "target_position": target_position,
            "error": error,
            "lateral_speed": lateral_speed
        }
