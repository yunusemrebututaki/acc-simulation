import numpy as np

from src import parameters as p


class AdaptiveController:

    def __init__(
        self,
        base_time_gap=1.5,
        min_time_gap=1.2,
        max_time_gap=2.5,
        closing_speed_factor=0.1
    ):
        self.base_time_gap = base_time_gap
        self.min_time_gap = min_time_gap
        self.max_time_gap = max_time_gap
        self.closing_speed_factor = closing_speed_factor

    def speed_control(self, current_speed):
        return p.kp_speed * (p.set_speed - current_speed)

    def calculate_time_gap(self, ego_speed, lead_speed):

        closing_speed = max(0.0, ego_speed - lead_speed)

        adaptive_gap = (
            self.base_time_gap
            + self.closing_speed_factor * closing_speed
        )

        return float(np.clip(
            adaptive_gap,
            self.min_time_gap,
            self.max_time_gap
        ))

    def distance_control(self, current_speed, gap, lead_speed):

        speed_command = self.speed_control(current_speed)

        if gap > p.radar_range:
            return speed_command

        time_gap = self.calculate_time_gap(
            current_speed,
            lead_speed
        )

        target_gap = p.standstill_gap + time_gap * current_speed

        gap_command = (
            p.k_gap * (gap - target_gap)
            + p.k_speed_diff * (lead_speed - current_speed)
        )

        return min(speed_command, gap_command)

    def safety_control(self, gap, ego_speed, lead_speed):

        closing_speed = ego_speed - lead_speed

        if gap <= 0:
            return True

        if closing_speed > 0:
            ttc = gap / closing_speed

            if ttc < 2.0:
                return True

        return False
