class TrafficManager:
    def __init__(self, ego_lane=1):
        self.ego_lane = ego_lane
        self.current_leader = None
        self.previous_lanes = {}

    def update(self, ego_position, vehicles):
        candidates = []

        for vehicle_id, vehicle in vehicles.items():
            gap = vehicle["position"] - ego_position

            if vehicle["lane"] == self.ego_lane and gap > 0:
                candidates.append((gap, vehicle_id, vehicle))

        candidates.sort(key=lambda item: item[0])

        new_leader = candidates[0] if candidates else None
        new_leader_id = new_leader[1] if new_leader else None

        event = None

        if self.current_leader is None:
            if new_leader_id is not None:
                if self.previous_lanes.get(new_leader_id) != self.ego_lane:
                    event = "INITIAL_ACQUISITION"

        elif new_leader_id != self.current_leader:
            previous_vehicle = vehicles.get(self.current_leader)

            previous_leader_left = (
                previous_vehicle is None
                or previous_vehicle["lane"] != self.ego_lane
                or previous_vehicle["position"] <= ego_position
            )

            if previous_leader_left:
                event = "CUT_OUT"
            elif new_leader_id is not None:
                previous_lane = self.previous_lanes.get(new_leader_id)

                if previous_lane != self.ego_lane:
                    event = "CUT_IN"
                else:
                    event = "LEADER_CHANGE"

        self.current_leader = new_leader_id
        self.previous_lanes = {
            vehicle_id: vehicle["lane"]
            for vehicle_id, vehicle in vehicles.items()
        }

        if new_leader is None:
            return {
                "leader_id": None,
                "gap": None,
                "speed": None,
                "event": event
            }

        return {
            "leader_id": new_leader_id,
            "gap": new_leader[0],
            "speed": new_leader[2]["speed"],
            "event": event
        }


if __name__ == "__main__":
    manager = TrafficManager(ego_lane=1)

    vehicles = {
        "Vehicle_A": {"lane": 1, "position": 60.0, "speed": 20.0},
        "Vehicle_B": {"lane": 2, "position": 35.0, "speed": 18.0}
    }

    print("INITIAL TRAFFIC")
    print(manager.update(0.0, vehicles))

    print("\nCUT-IN TEST")
    vehicles["Vehicle_B"]["lane"] = 1
    print(manager.update(0.0, vehicles))

    print("\nCUT-OUT TEST")
    vehicles["Vehicle_B"]["lane"] = 2
    print(manager.update(0.0, vehicles))

    print("\nNO LEADER TEST")
    vehicles["Vehicle_A"]["lane"] = 2
    print(manager.update(0.0, vehicles))
