class SensorSafetyManager:

    def __init__(
        self,
        hold_duration=0.5,
        fail_safe_acceleration=-2.0
    ):
        self.hold_duration = hold_duration
        self.fail_safe_acceleration = fail_safe_acceleration

        self.last_measurement = None
        self.last_valid_time = None
        self.start_time = None
        self.state = "STARTUP"

    def update(self, measurement, current_time):

        # Sensörün başlangıç zamanını ilk çağrıda kaydet.
        if self.start_time is None:
            self.start_time = current_time

        if measurement is not None:

            was_failsafe = self.state == "FAILSAFE"

            self.last_measurement = measurement
            self.last_valid_time = current_time

            if was_failsafe:
                self.state = "RECOVERING"
            else:
                self.state = "NORMAL"

            return {
                "state": self.state,
                "measurement": measurement,
                "acceleration_command": None
            }

        # Son geçerli ölçümden veya sensör başlangıcından
        # itibaren geçen süreyi hesapla.
        reference_time = (
            self.last_valid_time
            if self.last_valid_time is not None
            else self.start_time
        )

        elapsed = current_time - reference_time

        if elapsed <= self.hold_duration:

            if self.last_measurement is None:
                self.state = "STARTUP"
            else:
                self.state = "DEGRADED"

            return {
                "state": self.state,
                "measurement": self.last_measurement,
                "acceleration_command": None
            }

        self.state = "FAILSAFE"

        return {
            "state": self.state,
            "measurement": None,
            "acceleration_command": self.fail_safe_acceleration
        }


if __name__ == "__main__":

    manager = SensorSafetyManager(
        hold_duration=0.5,
        fail_safe_acceleration=-2.0
    )

    test_data = [
        (30.0, None),
        (30.1, None),
        (30.3, None),
        (30.6, None),
        (30.7, (58.0, -1.0)),
    ]

    for current_time, measurement in test_data:

        result = manager.update(measurement, current_time)

        print(
            f"Time: {current_time:.1f}s | "
            f"State: {result['state']} | "
            f"Command: {result['acceleration_command']}"
        )