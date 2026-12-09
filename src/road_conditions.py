ROAD_CONDITIONS = {
    "dry": {
        "name": "Dry Asphalt",
        "friction": 1.0
    },
    "wet": {
        "name": "Wet Asphalt",
        "friction": 0.65
    },
    "snow": {
        "name": "Snow",
        "friction": 0.30
    },
    "ice": {
        "name": "Ice",
        "friction": 0.10
    }
}


def get_road_condition(condition):

    if condition not in ROAD_CONDITIONS:
        raise ValueError(
            f"Unknown road condition: {condition}. "
            f"Available conditions: {list(ROAD_CONDITIONS.keys())}"
        )

    return ROAD_CONDITIONS[condition]
