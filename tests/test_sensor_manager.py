from src.sensor_manager import SensorSafetyManager


def test_sensor_startup_does_not_use_simulation_time_as_outage():
    sensor = SensorSafetyManager(hold_duration=0.5)

    result = sensor.update(None, 30.0)
    assert result["state"] == "STARTUP"

    result = sensor.update(None, 30.3)
    assert result["state"] == "STARTUP"

    result = sensor.update(None, 30.6)
    assert result["state"] == "FAILSAFE"
    assert result["acceleration_command"] == -2.0


def test_sensor_recovers_after_measurement_returns():
    sensor = SensorSafetyManager(hold_duration=0.5)

    sensor.update(None, 30.0)
    sensor.update(None, 30.6)

    result = sensor.update((58.0, -1.0), 30.7)

    assert result["state"] == "RECOVERING"
