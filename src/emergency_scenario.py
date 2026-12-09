class EmergencyScenario:
    """Creates sudden-braking events for vehicles ahead of the ego vehicle."""

    def __init__(self, max_trigger_gap=70.0):
        if max_trigger_gap <= 0:
            raise ValueError("max_trigger_gap must be positive.")

        self.events = [
            {"trigger_time": 15.0, "deceleration": -8.0, "duration": 2.5},
            {"trigger_time": 35.0, "deceleration": -9.0, "duration": 2.5},
            {"trigger_time": 55.0, "deceleration": -10.0, "duration": 2.5}
        ]
        self.max_trigger_gap = float(max_trigger_gap)
        self.active_events = {}
        self.triggered_events = set()
        self.completed_events = []

    def _find_ego_leader(self, vehicles, ego_position, ego_lane):
        candidates = []

        for vehicle_id, vehicle in vehicles.items():
            gap = vehicle["position"] - ego_position

            if vehicle["lane"] == ego_lane and gap > 0:
                candidates.append((gap, vehicle_id))

        if not candidates:
            return None, None

        candidates.sort(key=lambda item: item[0])
        gap, vehicle_id = candidates[0]
        return vehicle_id, gap

    def update(self, simulation_time, vehicles, dt, ego_position=0.0, ego_lane=1):
        generated_events = []

        # Event time is the earliest start time.
        # If the leader is farther than 70 m, wait until it gets closer.
        for index, event in enumerate(self.events):
            if index in self.triggered_events or simulation_time < event["trigger_time"]:
                continue

            leader_id, gap = self._find_ego_leader(
                vehicles,
                ego_position,
                ego_lane
            )

            if leader_id is None or gap > self.max_trigger_gap:
                continue

            if leader_id in self.active_events:
                continue

            self.triggered_events.add(index)

            self.active_events[leader_id] = {
                "deceleration": event["deceleration"],
                "remaining": event["duration"],
                "description": f"Emergency braking event {index + 1}"
            }

            generated_events.append({
                "event": "SUDDEN_BRAKING_STARTED",
                "vehicle_id": leader_id,
                "gap": float(gap),
                "deceleration": event["deceleration"],
                "duration": event["duration"]
            })

        completed_ids = []

        for vehicle_id, braking in list(self.active_events.items()):
            if vehicle_id not in vehicles:
                completed_ids.append(vehicle_id)
                continue

            vehicle = vehicles[vehicle_id]

            vehicle["speed"] = max(
                0.0,
                vehicle["speed"] + braking["deceleration"] * dt
            )

            braking["remaining"] -= dt

            if braking["remaining"] <= 0:
                completed_ids.append(vehicle_id)

                generated_events.append({
                    "event": "SUDDEN_BRAKING_COMPLETED",
                    "vehicle_id": vehicle_id
                })

        for vehicle_id in completed_ids:
            self.active_events.pop(vehicle_id, None)

        self.completed_events.extend(generated_events)

        return generated_events

    def is_braking(self, vehicle_id):
        return vehicle_id in self.active_events
