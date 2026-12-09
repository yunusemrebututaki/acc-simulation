def create_traffic_scenario(road):
    vehicles = {
        "Slow_Leader": {
            "position": 40.0,
            "speed": 10.0,
            "lane": 1,
            "color": (230, 65, 65)
        },
        "Left_Front": {
            "position": 110.0,
            "speed": 22.0,
            "lane": 0,
            "color": (50, 200, 100)
        },
        "Right_Front": {
            "position": 90.0,
            "speed": 20.0,
            "lane": 2,
            "color": (240, 150, 40)
        },
        "Left_Rear": {
            "position": -60.0,
            "speed": 15.0,
            "lane": 0,
            "color": (240, 150, 40)
        },
        "Left_Middle": {
            "position": 190.0,
            "speed": 25.0,
            "lane": 0,
            "color": (50, 150, 220)
        },
        "Left_Fast_Rear": {
            "position": -120.0,
            "speed": 24.0,
            "lane": 0,
            "color": (180, 100, 220)
        },
        "Middle_Front": {
            "position": 170.0,
            "speed": 22.0,
            "lane": 1,
            "color": (50, 150, 220)
        },
        "Middle_Far": {
            "position": 230.0,
            "speed": 26.0,
            "lane": 1,
            "color": (180, 100, 220)
        },
        "Middle_Rear": {
            "position": -90.0,
            "speed": 23.0,
            "lane": 1,
            "color": (240, 150, 40)
        },
        "Right_Middle": {
            "position": 170.0,
            "speed": 24.0,
            "lane": 2,
            "color": (50, 150, 220)
        },
        "Right_Rear": {
            "position": -70.0,
            "speed": 18.0,
            "lane": 2,
            "color": (180, 100, 220)
        },
        "Right_Far": {
            "position": 280.0,
            "speed": 27.0,
            "lane": 2,
            "color": (50, 200, 100)
        }
    }

    for vehicle in vehicles.values():
        vehicle["lateral_position"] = road.get_lane_center(
            vehicle["lane"]
        )

    return vehicles