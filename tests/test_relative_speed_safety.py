from src.road_network import RoadNetwork
from src.lane_changing import LaneChanging

road = RoadNetwork(lane_count=3, lane_width=3.7)

changer = LaneChanging(
    road=road,
    lane_change_duration=3.0,
    min_front_gap=15.0,
    min_rear_gap=10.0,
    safety_buffer=1.0
)

print("RELATIVE SPEED SAFETY TEST")
print("--------------------------")

changer.initialize(2)

# Ego araç 15 m/s, arkadaki araç 20 m/s.
# Dört saniyede 20 metre yaklaşacağı için manevra reddedilmeli.
traffic = {
    "EGO": {
        "position": 0.0,
        "speed": 20.0,
        "lane": 1
    }
}

accepted = changer.request_lane_change(
    target_lane=1,
    ego_position=25.0,
    vehicles=traffic,
    ego_speed=15.0
)

print(f"Closing rear vehicle request accepted: {accepted}")

# Arkadaki araç yeterince uzakta ve daha yavaş.
changer.initialize(2)

safe_traffic = {
    "EGO": {
        "position": 0.0,
        "speed": 15.0,
        "lane": 1
    }
}

accepted = changer.request_lane_change(
    target_lane=1,
    ego_position=40.0,
    vehicles=safe_traffic,
    ego_speed=15.0
)

print(f"Safe rear gap request accepted: {accepted}")

# Öndeki araç hızından dolayı yaklaşma riski.
changer.initialize(2)

front_traffic = {
    "FRONT": {
        "position": 30.0,
        "speed": 10.0,
        "lane": 1
    }
}

accepted = changer.request_lane_change(
    target_lane=1,
    ego_position=0.0,
    vehicles=front_traffic,
    ego_speed=20.0
)

print(f"Closing front vehicle request accepted: {accepted}")
