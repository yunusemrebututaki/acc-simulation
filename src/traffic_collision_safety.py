import math


class TrafficCollisionSafety:

    def __init__(
        self,
        min_gap=8.0,
        max_braking=8.0,
        vehicle_length=4.8,
        vehicle_width=1.9,
        lane_width=3.7
    ):
        if min_gap <= 0 or max_braking <= 0:
            raise ValueError("Safety parameters must be positive.")

        if vehicle_length <= 0 or vehicle_width <= 0:
            raise ValueError("Vehicle dimensions must be positive.")

        if lane_width <= 0:
            raise ValueError("Lane width must be positive.")

        self.min_gap = float(min_gap)
        self.max_braking = float(max_braking)
        self.vehicle_length = float(vehicle_length)
        self.vehicle_width = float(vehicle_width)
        self.lane_width = float(lane_width)

        self.lateral_safety_margin = 0.35
        self.braking_events = 0

    def _get_lateral_position(self, vehicle):
        if "lateral_position" in vehicle:
            return float(vehicle["lateral_position"])

        return (
            vehicle["lane"] * self.lane_width
            + self.lane_width / 2.0
        )

    def _lateral_safety_overlap(self, first, second):
        distance = abs(
            self._get_lateral_position(first)
            - self._get_lateral_position(second)
        )

        return distance < (
            self.vehicle_width + self.lateral_safety_margin
        )

    def _physical_lateral_overlap(self, first, second):
        distance = abs(
            self._get_lateral_position(first)
            - self._get_lateral_position(second)
        )

        return distance < self.vehicle_width

    def update(self, vehicles, dt):
        if dt <= 0:
            raise ValueError("dt must be positive.")

        events = []
        items = list(vehicles.items())

        for rear_id, rear in items:

            nearest_front = None
            nearest_gap = float("inf")

            for front_id, front in items:

                if rear_id == front_id:
                    continue

                gap = (
                    float(front["position"])
                    - float(rear["position"])
                )

                if gap <= 0:
                    continue

                # Boylamasına frenleme yalnızca fiziksel
                # yanal çakışma varsa uygulanır.
                if not self._physical_lateral_overlap(rear, front):
                    continue

                if gap < nearest_gap:
                    nearest_gap = gap
                    nearest_front = (front_id, front)

            if nearest_front is None:
                continue

            front_id, front = nearest_front

            rear_speed = max(0.0, float(rear["speed"]))
            front_speed = max(0.0, float(front["speed"]))

            closing_speed = rear_speed - front_speed

            if closing_speed <= 0:
                continue

            bumper_gap = nearest_gap - self.vehicle_length

            reaction_distance = closing_speed * dt

            available_gap = (
                bumper_gap
                - self.min_gap
                - reaction_distance
            )

            if available_gap <= 0:
                safe_closing_speed = 0.0
            else:
                safe_closing_speed = math.sqrt(
                    2.0 * self.max_braking * available_gap
                )

            maximum_safe_speed = (
                front_speed + safe_closing_speed
            )

            if rear_speed > maximum_safe_speed:

                old_speed = rear_speed

                rear["speed"] = max(
                    0.0,
                    min(rear_speed, maximum_safe_speed)
                )

                events.append({
                    "event": "COLLISION_AVOIDANCE_BRAKING",
                    "vehicle_id": rear_id,
                    "leader_id": front_id,
                    "gap": bumper_gap,
                    "center_distance": nearest_gap,
                    "closing_speed": closing_speed,
                    "old_speed": old_speed,
                    "new_speed": rear["speed"]
                })

                self.braking_events += 1

        return events

    def check_collisions(self, vehicles):
        collisions = []
        items = list(vehicles.items())

        for index, (first_id, first) in enumerate(items):

            for second_id, second in items[index + 1:]:

                longitudinal_distance = abs(
                    float(first["position"])
                    - float(second["position"])
                )

                lateral_distance = abs(
                    self._get_lateral_position(first)
                    - self._get_lateral_position(second)
                )

                longitudinal_overlap = (
                    longitudinal_distance < self.vehicle_length
                )

                lateral_overlap = (
                    lateral_distance < self.vehicle_width
                )

                if not (
                    longitudinal_overlap
                    and lateral_overlap
                ):
                    continue

                if first["position"] >= second["position"]:
                    front_id = first_id
                    rear_id = second_id
                else:
                    front_id = second_id
                    rear_id = first_id

                collisions.append({
                    "front_vehicle": front_id,
                    "rear_vehicle": rear_id,
                    "lane": vehicles[rear_id].get("lane"),
                    "center_distance": longitudinal_distance,
                    "lateral_distance": lateral_distance
                })

        return collisions