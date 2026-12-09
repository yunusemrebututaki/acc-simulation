from src.traffic_collision_safety import TrafficCollisionSafety


def main():
    safety = TrafficCollisionSafety(
        min_gap=8.0,
        max_braking=8.0
    )

    vehicles = {
        "Front": {
            "position": 50.0,
            "speed": 10.0,
            "lane": 1
        },
        "Rear": {
            "position": 30.0,
            "speed": 25.0,
            "lane": 1
        },
        "Other_Lane": {
            "position": 30.0,
            "speed": 25.0,
            "lane": 0
        }
    }

    print("TRAFFIC COLLISION SAFETY TEST")
    print("--------------------------------")

    events = safety.update(vehicles, dt=0.05)

    print("Initial braking events:", len(events))
    print("Rear vehicle speed:", round(vehicles["Rear"]["speed"], 2))
    print("Other lane speed:", round(vehicles["Other_Lane"]["speed"], 2))

    assert vehicles["Rear"]["speed"] < 25.0
    assert vehicles["Other_Lane"]["speed"] == 25.0

    collisions = safety.check_collisions(vehicles)

    assert len(collisions) == 0

    print("Collision check:", "PASSED")
    print("TEST PASSED")


if __name__ == "__main__":
    main()
