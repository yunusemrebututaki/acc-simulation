from src.lane_changing import LaneChanging
from src.road_network import RoadNetwork
from src.traffic_collision_safety import TrafficCollisionSafety


class TrafficLaneChangeManager:

    def __init__(
        self,
        road=None,
        lane_change_duration=3.0,
        decision_gap=25.0,
        min_front_gap=15.0,
        min_rear_gap=10.0,
        safety_buffer=1.0
    ):
        self.road = road if road is not None else RoadNetwork()

        self.lane_change_duration = lane_change_duration
        self.decision_gap = decision_gap
        self.min_front_gap = min_front_gap
        self.min_rear_gap = min_rear_gap
        self.safety_buffer = safety_buffer

        self.lane_changers = {}
        self.events = []

        self.collision_safety = TrafficCollisionSafety(
            min_gap=8.0,
            max_braking=8.0,
            vehicle_length=4.8,
            vehicle_width=1.9,
            lane_width=self.road.lane_width
        )

        self._active_collision_pairs = set()

    def _get_lane_changer(self, vehicle_id, lane):

        if vehicle_id not in self.lane_changers:
            changer = LaneChanging(
                road=self.road,
                lane_change_duration=self.lane_change_duration,
                min_front_gap=self.min_front_gap,
                min_rear_gap=self.min_rear_gap,
                safety_buffer=self.safety_buffer
            )

            changer.initialize(lane)
            self.lane_changers[vehicle_id] = changer

        return self.lane_changers[vehicle_id]

    def _get_lane_center(self, lane):
        return self.road.get_lane_center(lane)

    def _get_lateral_position(self, vehicle):
        if "lateral_position" in vehicle:
            return float(vehicle["lateral_position"])

        return self._get_lane_center(vehicle["lane"])

    def _build_safety_view(
        self,
        vehicle_id,
        vehicles,
        ego_vehicle=None,
        ego_target_lane=None,
        ego_lateral_position=None
    ):
        safety_vehicles = dict(vehicles)

        if ego_vehicle is not None:
            ego_copy = dict(ego_vehicle)

            if ego_lateral_position is not None:
                ego_copy["lateral_position"] = ego_lateral_position
            else:
                ego_copy.setdefault(
                    "lateral_position",
                    self._get_lane_center(ego_copy["lane"])
                )

            safety_vehicles["__EGO__"] = ego_copy

            if ego_target_lane is not None:
                target_copy = dict(ego_copy)
                target_copy["lane"] = ego_target_lane
                target_copy["lateral_position"] = (
                    self._get_lane_center(ego_target_lane)
                )

                safety_vehicles["__EGO_TARGET__"] = target_copy

        for other_id, other_vehicle in vehicles.items():

            if other_id == vehicle_id:
                continue

            other_changer = self.lane_changers.get(other_id)

            if other_changer is None or not other_changer.is_changing:
                continue

            target_lane = other_changer.target_lane

            if target_lane is None:
                continue

            proxy = dict(other_vehicle)
            proxy["lane"] = target_lane
            proxy["lateral_position"] = (
                self._get_lane_center(target_lane)
            )

            safety_vehicles[f"__TRANSITION__{other_id}"] = proxy

        return safety_vehicles

    def _find_front_gap(
        self,
        vehicle_id,
        vehicle,
        vehicles
    ):
        front_gaps = []

        for other_id, other in vehicles.items():

            if other_id == vehicle_id:
                continue

            if other["lane"] != vehicle["lane"]:
                continue

            gap = other["position"] - vehicle["position"]

            if gap > 0:
                front_gaps.append(gap)

        return min(front_gaps) if front_gaps else float("inf")

    def _find_lane_front_gap(
        self,
        vehicle_id,
        vehicle,
        target_lane,
        vehicles
    ):
        front_gaps = []

        for other_id, other in vehicles.items():

            if other_id == vehicle_id:
                continue

            if other["lane"] != target_lane:
                continue

            gap = other["position"] - vehicle["position"]

            if gap > 0:
                front_gaps.append(gap)

        return min(front_gaps) if front_gaps else float("inf")

    def _choose_target_lane(
        self,
        vehicle_id,
        vehicle,
        vehicles
    ):
        candidates = []
        changer = self.lane_changers[vehicle_id]

        for lane in self.road.get_adjacent_lanes(vehicle["lane"]):

            safe = changer.is_lane_change_safe(
                lane,
                vehicle["position"],
                vehicles,
                vehicle.get("speed", 0.0)
            )

            if not safe:
                continue

            front_gap = self._find_lane_front_gap(
                vehicle_id,
                vehicle,
                lane,
                vehicles
            )

            candidates.append((front_gap, lane))

        if not candidates:
            return None

        candidates.sort(reverse=True)
        return candidates[0][1]

    def _add_braking_diagnostics(
        self,
        event,
        safety_vehicles,
        dt
    ):
        vehicle_id = event.get("vehicle_id")
        leader_id = event.get("leader_id")

        rear = safety_vehicles.get(vehicle_id)
        front = safety_vehicles.get(leader_id)

        if rear is None or front is None:
            return event

        rear_lateral = self._get_lateral_position(rear)
        front_lateral = self._get_lateral_position(front)

        lateral_distance = abs(
            rear_lateral - front_lateral
        )

        old_speed = float(event.get("old_speed", rear["speed"]))
        new_speed = float(event.get("new_speed", rear["speed"]))

        event["rear_lane"] = rear.get("lane")
        event["leader_lane"] = front.get("lane")

        event["rear_lateral_position"] = rear_lateral
        event["leader_lateral_position"] = front_lateral
        event["lateral_distance"] = lateral_distance

        event["rear_position"] = float(rear["position"])
        event["leader_position"] = float(front["position"])

        event["leader_speed"] = float(front["speed"])

        event["required_acceleration"] = (
            (new_speed - old_speed) / dt
        )

        event["physical_lateral_overlap"] = (
            lateral_distance < self.collision_safety.vehicle_width
        )

        return event

    def _apply_longitudinal_safety(
        self,
        vehicles,
        dt,
        ego_vehicle=None,
        ego_lateral_position=None
    ):
        safety_vehicles = {
            vehicle_id: dict(vehicle)
            for vehicle_id, vehicle in vehicles.items()
        }

        if ego_vehicle is not None:
            ego_copy = dict(ego_vehicle)

            if ego_lateral_position is not None:
                ego_copy["lateral_position"] = ego_lateral_position
            else:
                ego_copy.setdefault(
                    "lateral_position",
                    self._get_lane_center(ego_copy["lane"])
                )

            safety_vehicles["__EGO__"] = ego_copy

        braking_events = self.collision_safety.update(
            safety_vehicles,
            dt
        )

        for event in braking_events:
            self._add_braking_diagnostics(
                event,
                safety_vehicles,
                dt
            )

        for vehicle_id, vehicle in vehicles.items():
            if vehicle_id in safety_vehicles:
                vehicle["speed"] = safety_vehicles[vehicle_id]["speed"]

        return braking_events

    def _check_traffic_collisions(self, vehicles):

        collisions = self.collision_safety.check_collisions(vehicles)
        current_pairs = set()

        for detected in collisions:

            pair = (
                detected["rear_vehicle"],
                detected["front_vehicle"]
            )

            current_pairs.add(pair)

            if pair in self._active_collision_pairs:
                continue

            self.events.append({
                "event": "TRAFFIC_COLLISION_DETECTED",
                "vehicle_id": detected["rear_vehicle"],
                "leader_id": detected["front_vehicle"],
                "lane": detected["lane"],
                "center_distance": detected["center_distance"],
                "lateral_distance": detected["lateral_distance"]
            })

        self._active_collision_pairs = current_pairs

    def update(
        self,
        vehicles,
        dt,
        ego_vehicle=None,
        ego_target_lane=None,
        ego_lateral_position=None
    ):

        if dt <= 0:
            raise ValueError("dt must be positive.")

        self.events = []

        for vehicle_id, vehicle in vehicles.items():
            self._get_lane_changer(
                vehicle_id,
                vehicle["lane"]
            )

        braking_events = self._apply_longitudinal_safety(
            vehicles,
            dt,
            ego_vehicle,
            ego_lateral_position
        )

        self.events.extend(braking_events)

        for vehicle_id, vehicle in vehicles.items():

            changer = self.lane_changers[vehicle_id]

            safety_vehicles = self._build_safety_view(
                vehicle_id,
                vehicles,
                ego_vehicle,
                ego_target_lane,
                ego_lateral_position
            )

            if changer.is_changing and not changer.is_aborting:

                target_safe = changer.is_lane_change_safe(
                    changer.target_lane,
                    vehicle["position"],
                    safety_vehicles,
                    vehicle.get("speed", 0.0)
                )

                if not target_safe:

                    current_y = vehicle.get(
                        "lateral_position",
                        changer.current_y
                    )

                    changer.abort_lane_change(
                        current_y=current_y,
                        return_duration=0.75
                    )

                    self.events.append({
                        "vehicle_id": vehicle_id,
                        "event": "LANE_CHANGE_ABORTED",
                        "lane": changer.current_lane,
                        "reason": "TARGET_LANE_NO_LONGER_SAFE"
                    })

            if not changer.is_changing:

                front_gap = self._find_front_gap(
                    vehicle_id,
                    vehicle,
                    safety_vehicles
                )

                if front_gap < self.decision_gap:

                    target_lane = self._choose_target_lane(
                        vehicle_id,
                        vehicle,
                        safety_vehicles
                    )

                    if target_lane is not None:

                        accepted = changer.request_lane_change(
                            target_lane,
                            ego_position=vehicle["position"],
                            vehicles=safety_vehicles,
                            ego_speed=vehicle.get("speed", 0.0)
                        )

                        if accepted:
                            self.events.append({
                                "vehicle_id": vehicle_id,
                                "event": "LANE_CHANGE_STARTED",
                                "from_lane": vehicle["lane"],
                                "to_lane": target_lane
                            })

            old_lane = vehicle["lane"]

            lateral_position = changer.update(dt)
            vehicle["lateral_position"] = lateral_position

            if not changer.is_changing:

                vehicle["lane"] = changer.current_lane

                if old_lane != vehicle["lane"]:
                    self.events.append({
                        "vehicle_id": vehicle_id,
                        "event": "LANE_CHANGE_COMPLETED",
                        "from_lane": old_lane,
                        "to_lane": vehicle["lane"]
                    })

        self._check_traffic_collisions(vehicles)

        return self.events
