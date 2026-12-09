from src.lane_changing import LaneChanging
from src.road_network import RoadNetwork
from src import parameters as p


class EgoLaneChangeController:

    def __init__(
        self,
        road=None,
        decision_gap=45.0,
        lane_change_duration=3.0,
        min_front_gap=15.0,
        min_rear_gap=10.0,
        safety_buffer=2.0,
        lane_change_cooldown=7.0,
        front_safety_margin=10.0,
        rear_safety_margin=5.0,
        min_speed_advantage=2.0,
        urgent_lane_change_gap=35.0,
        urgent_speed_difference=4.0,
        urgent_wait_duration=5.0
    ):
        self.road = road if road is not None else RoadNetwork()

        self.decision_gap = decision_gap
        self.lane_change_cooldown = lane_change_cooldown
        self.front_safety_margin = front_safety_margin
        self.rear_safety_margin = rear_safety_margin
        self.min_speed_advantage = min_speed_advantage

        self.urgent_lane_change_gap = urgent_lane_change_gap
        self.urgent_speed_difference = urgent_speed_difference
        self.urgent_wait_duration = urgent_wait_duration

        self.urgent_wait_timer = 0.0
        self.braking_maneuver_pending = False
        self.braking_maneuver_ready = False

        self.time_since_lane_change = lane_change_cooldown

        self.changer = LaneChanging(
            road=self.road,
            lane_change_duration=lane_change_duration,
            min_front_gap=min_front_gap,
            min_rear_gap=min_rear_gap,
            safety_buffer=safety_buffer
        )

        self.vehicle_width = 1.9
        self.lateral_safety_margin = 0.35

        self.initialized = False
        self.events = []

    def initialize(self, lane):
        lateral_position = self.changer.initialize(lane)
        self.initialized = True
        return lateral_position

    def _lane_center(self, lane):
        return self.road.get_lane_center(lane)

    def _get_vehicle_lateral_position(self, vehicle):
        if "lateral_position" in vehicle:
            return float(vehicle["lateral_position"])

        return self._lane_center(vehicle["lane"])

    def _is_vehicle_in_corridor(
        self,
        vehicle,
        reference_y,
        target_lane=None
    ):
        vehicle_y = self._get_vehicle_lateral_position(vehicle)
        lateral_limit = self.vehicle_width + self.lateral_safety_margin

        if abs(vehicle_y - reference_y) < lateral_limit:
            return True

        if target_lane is not None and vehicle.get("lane") == target_lane:
            return True

        return False

    def _get_lane_information(
        self,
        lane,
        ego_position,
        vehicles,
        target_lane=None
    ):
        front_vehicle = None
        rear_vehicle = None

        front_gap = float("inf")
        rear_gap = float("inf")

        evaluation_lane = (
            target_lane if target_lane is not None else lane
        )

        reference_y = self._lane_center(evaluation_lane)

        for vehicle in vehicles.values():

            if not self._is_vehicle_in_corridor(
                vehicle,
                reference_y,
                target_lane=evaluation_lane
            ):
                continue

            relative_position = (
                float(vehicle["position"]) - ego_position
            )

            if 0 < relative_position < front_gap:
                front_gap = relative_position
                front_vehicle = vehicle

            elif (
                relative_position < 0
                and abs(relative_position) < rear_gap
            ):
                rear_gap = abs(relative_position)
                rear_vehicle = vehicle

        lane_speed = (
            min(
                p.set_speed,
                float(front_vehicle["speed"])
            )
            if front_vehicle is not None
            else p.set_speed
        )

        return {
            "front_vehicle": front_vehicle,
            "rear_vehicle": rear_vehicle,
            "front_gap": front_gap,
            "rear_gap": rear_gap,
            "lane_speed": lane_speed
        }

    def _get_maneuver_horizon(self):
        return (
            self.changer.lane_change_duration
            + self.changer.safety_buffer
        )

    def _evaluate_rear_safety(
        self,
        information,
        ego_speed
    ):
        rear_vehicle = information["rear_vehicle"]

        required_rear_gap = (
            self.changer.min_rear_gap
            + self.rear_safety_margin
        )

        if rear_vehicle is None:
            return {
                "safe": True,
                "predicted_rear_gap": float("inf"),
                "required_rear_gap": required_rear_gap
            }

        rear_speed = max(
            0.0,
            float(rear_vehicle.get("speed", 0.0))
        )

        closing_speed = max(
            0.0,
            rear_speed - ego_speed
        )

        horizon = self._get_maneuver_horizon()

        predicted_rear_gap = (
            information["rear_gap"]
            - closing_speed * horizon
        )

        return {
            "safe": predicted_rear_gap >= required_rear_gap,
            "predicted_rear_gap": predicted_rear_gap,
            "required_rear_gap": required_rear_gap
        }

    def _evaluate_front_safety(
        self,
        information,
        ego_speed
    ):
        front_vehicle = information["front_vehicle"]
        front_gap = information["front_gap"]

        required_front_gap = (
            p.standstill_gap
            + p.time_gap * max(0.0, ego_speed)
            + self.front_safety_margin
        )

        if front_vehicle is None:
            return {
                "safe": True,
                "predicted_front_gap": float("inf"),
                "required_front_gap": required_front_gap
            }

        front_speed = max(
            0.0,
            float(front_vehicle.get("speed", 0.0))
        )

        closing_speed = max(
            0.0,
            ego_speed - front_speed
        )

        horizon = self._get_maneuver_horizon()

        predicted_front_gap = (
            front_gap - closing_speed * horizon
        )

        return {
            "safe": predicted_front_gap >= required_front_gap,
            "predicted_front_gap": predicted_front_gap,
            "required_front_gap": required_front_gap
        }

    def _evaluate_target_lane(
        self,
        target_lane,
        ego_position,
        ego_speed,
        vehicles
    ):
        information = self._get_lane_information(
            target_lane,
            ego_position,
            vehicles
        )

        front_safety = self._evaluate_front_safety(
            information,
            ego_speed
        )

        if not front_safety["safe"]:
            return {
                "safe": False,
                "reason": "INSUFFICIENT_FRONT_GAP",
                "front_gap": information["front_gap"],
                "predicted_front_gap": (
                    front_safety["predicted_front_gap"]
                ),
                "required_front_gap": (
                    front_safety["required_front_gap"]
                ),
                "rear_gap": information["rear_gap"],
                "predicted_speed": information["lane_speed"]
            }

        rear_safety = self._evaluate_rear_safety(
            information,
            ego_speed
        )

        if not rear_safety["safe"]:
            return {
                "safe": False,
                "reason": "UNSAFE_TARGET_REAR_APPROACH",
                "front_gap": information["front_gap"],
                "rear_gap": information["rear_gap"],
                "predicted_rear_gap": (
                    rear_safety["predicted_rear_gap"]
                ),
                "required_rear_gap": (
                    rear_safety["required_rear_gap"]
                ),
                "predicted_speed": information["lane_speed"]
            }

        source_information = self._get_lane_information(
            self.changer.current_lane,
            ego_position,
            vehicles
        )

        source_rear_safety = self._evaluate_rear_safety(
            source_information,
            ego_speed
        )

        if not source_rear_safety["safe"]:
            return {
                "safe": False,
                "reason": "UNSAFE_SOURCE_REAR_APPROACH",
                "front_gap": information["front_gap"],
                "rear_gap": information["rear_gap"],
                "predicted_rear_gap": (
                    source_rear_safety["predicted_rear_gap"]
                ),
                "required_rear_gap": (
                    source_rear_safety["required_rear_gap"]
                ),
                "predicted_speed": information["lane_speed"]
            }

        if not self.changer.is_lane_change_safe(
            target_lane,
            ego_position,
            vehicles,
            ego_speed
        ):
            return {
                "safe": False,
                "reason": "RELATIVE_SPEED_SAFETY_CHECK",
                "front_gap": information["front_gap"],
                "rear_gap": information["rear_gap"],
                "predicted_speed": information["lane_speed"]
            }

        return {
            "safe": True,
            "reason": "SAFE",
            "front_gap": information["front_gap"],
            "rear_gap": information["rear_gap"],
            "predicted_front_gap": (
                front_safety["predicted_front_gap"]
            ),
            "required_front_gap": (
                front_safety["required_front_gap"]
            ),
            "predicted_speed": information["lane_speed"]
        }

    def _choose_target_lane(
        self,
        ego_position,
        expected_ego_speed,
        vehicles
    ):
        current_information = self._get_lane_information(
            self.changer.current_lane,
            ego_position,
            vehicles
        )

        current_lane_speed = current_information["lane_speed"]
        candidates = []

        for lane in self.road.get_adjacent_lanes(
            self.changer.current_lane
        ):
            evaluation = self._evaluate_target_lane(
                lane,
                ego_position,
                expected_ego_speed,
                vehicles
            )

            if not evaluation["safe"]:
                continue

            speed_advantage = (
                evaluation["predicted_speed"]
                - current_lane_speed
            )

            if speed_advantage < self.min_speed_advantage:
                continue

            candidates.append({
                "lane": lane,
                "speed_advantage": speed_advantage,
                "front_gap": evaluation["front_gap"],
                "predicted_front_gap": (
                    evaluation["predicted_front_gap"]
                )
            })

        if not candidates:
            return None

        candidates.sort(
            key=lambda item: (
                item["speed_advantage"],
                item["predicted_front_gap"],
                item["front_gap"]
            ),
            reverse=True
        )

        return candidates[0]["lane"]

    def update(
        self,
        ego_position,
        ego_speed,
        vehicles,
        leader_gap,
        dt,
        anticipated_speed=None,
        leader_is_braking=False
    ):
        if not self.initialized:
            raise RuntimeError(
                "Ego lane controller is not initialized."
            )

        if dt <= 0:
            raise ValueError("dt must be positive.")

        self.events = []
        self.time_since_lane_change += dt

        expected_ego_speed = ego_speed

        if anticipated_speed is not None:
            expected_ego_speed = min(
                ego_speed,
                anticipated_speed
            )

        speed_difference = (
            ego_speed - anticipated_speed
            if anticipated_speed is not None
            else 0.0
        )

        urgent_change = (
            not leader_is_braking
            and not self.braking_maneuver_pending
            and not self.braking_maneuver_ready
            and leader_gap is not None
            and leader_gap <= self.urgent_lane_change_gap
            and speed_difference >= self.urgent_speed_difference
        )

        if (
            leader_is_braking
            and not self.braking_maneuver_pending
            and not self.braking_maneuver_ready
            and not self.changer.is_changing
        ):
            self.braking_maneuver_pending = True
            self.urgent_wait_timer = 0.0

            self.events.append({
                "event": "EGO_WAITING_AFTER_SUDDEN_BRAKING",
                "wait_duration": self.urgent_wait_duration
            })

        if self.braking_maneuver_pending:
            self.urgent_wait_timer += dt

            if self.urgent_wait_timer >= self.urgent_wait_duration:
                self.braking_maneuver_pending = False
                self.braking_maneuver_ready = True

                self.events.append({
                    "event": "EGO_BRAKING_WAIT_COMPLETED",
                    "waited": round(
                        self.urgent_wait_timer,
                        2
                    )
                })

        cooldown_finished = (
            self.time_since_lane_change
            >= self.lane_change_cooldown
        )

        delayed_maneuver = self.braking_maneuver_ready

        braking_response = (
            self.braking_maneuver_pending
            and leader_gap is not None
            and leader_gap <= self.urgent_lane_change_gap
        )

        can_change = (
            not self.changer.is_changing
            and (
                cooldown_finished
                or urgent_change
                or delayed_maneuver
                or braking_response
            )
        )

        if (
            can_change
            and leader_gap is not None
            and leader_gap < self.decision_gap
        ):
            current_information = self._get_lane_information(
                self.changer.current_lane,
                ego_position,
                vehicles
            )

            target_lane = self._choose_target_lane(
                ego_position,
                expected_ego_speed,
                vehicles
            )

            if target_lane is not None:
                target_information = self._get_lane_information(
                    target_lane,
                    ego_position,
                    vehicles
                )

                speed_advantage = (
                    target_information["lane_speed"]
                    - current_information["lane_speed"]
                )

                accepted = self.changer.request_lane_change(
                    target_lane,
                    ego_position=ego_position,
                    vehicles=vehicles,
                    ego_speed=expected_ego_speed
                )

                if accepted:

                    if braking_response:
                        reason = "IMMEDIATE_SUDDEN_BRAKING_RESPONSE"

                    elif delayed_maneuver:
                        reason = "SUDDEN_BRAKING_RESPONSE"

                    elif urgent_change:
                        reason = "URGENT_SAFETY_MANEUVER"

                    else:
                        reason = "BETTER_TRAFFIC_FLOW"

                    self.events.append({
                        "event": "EGO_LANE_CHANGE_STARTED",
                        "from_lane": self.changer.current_lane,
                        "to_lane": target_lane,
                        "speed_advantage": round(
                            speed_advantage,
                            2
                        ),
                        "reason": reason
                    })

                    self.braking_maneuver_ready = False
                    self.braking_maneuver_pending = False
                    self.urgent_wait_timer = 0.0

        old_lane = self.changer.current_lane

        lateral_position = self.changer.update(dt)

        if old_lane != self.changer.current_lane:
            self.time_since_lane_change = 0.0

            self.events.append({
                "event": "EGO_LANE_CHANGE_COMPLETED",
                "from_lane": old_lane,
                "to_lane": self.changer.current_lane
            })

        return {
            "lane": self.changer.current_lane,
            "target_lane": self.changer.target_lane,
            "lateral_position": lateral_position,
            "is_changing": self.changer.is_changing,
            "events": self.events
        }
