import csv
from pathlib import Path


class SimulationLogger:

    def __init__(self, results_dir="results"):
        self.results_dir = Path(results_dir)
        self.results_dir.mkdir(parents=True, exist_ok=True)

        self.csv_path = self.results_dir / "realtime_simulation_log.csv"
        self.summary_path = self.results_dir / "realtime_simulation_summary.txt"

        self.columns = [
            "simulation_time",
            "ego_position",
            "ego_speed_mps",
            "ego_speed_kmh",
            "ego_acceleration",
            "ego_lane",
            "lane_change_active",
            "leader_id",
            "leader_gap",
            "leader_speed",
            "relative_speed",
            "predicted_gap_2s",
            "ttc",
            "left_lane",
            "left_lane_safe",
            "left_lane_reason",
            "left_front_gap",
            "left_rear_gap",
            "right_lane",
            "right_lane_safe",
            "right_lane_reason",
            "right_front_gap",
            "right_rear_gap",
            "acc_emergency",
            "decision",
            "events"
        ]

        self.file = open(
            self.csv_path,
            "w",
            newline="",
            encoding="utf-8-sig"
        )

        self.writer = csv.DictWriter(
            self.file,
            fieldnames=self.columns
        )

        self.writer.writeheader()

        self.sample_count = 0
        self.speed_sum = 0.0
        self.maximum_speed = 0.0
        self.minimum_speed = float("inf")
        self.minimum_gap = float("inf")

        self.lane_change_started = 0
        self.lane_change_completed = 0
        self.emergency_count = 0
        self.collision = False

        self.events = []

    @staticmethod
    def _value(value):
        if value is None:
            return ""

        if isinstance(value, float) and value == float("inf"):
            return "INF"

        return value

    @staticmethod
    def _lane_value(evaluations, lane):
        if lane is None or lane not in evaluations:
            return {
                "safe": "",
                "reason": "NOT_AVAILABLE",
                "front_gap": "",
                "rear_gap": ""
            }

        result = evaluations[lane]

        return {
            "safe": result.get("safe", ""),
            "reason": result.get("reason", ""),
            "front_gap": result.get("front_gap", ""),
            "rear_gap": result.get("rear_gap", "")
        }

    def record(self, data):

        speed = data["ego_speed"]
        gap = data["leader_gap"]
        events = data.get("events", [])

        self.sample_count += 1
        self.speed_sum += speed

        self.maximum_speed = max(self.maximum_speed, speed)
        self.minimum_speed = min(self.minimum_speed, speed)

        if gap is not None and gap >= 0:
            self.minimum_gap = min(self.minimum_gap, gap)

        if data.get("emergency", False):
            self.emergency_count += 1

        if data.get("collision", False):
            self.collision = True

        for event in events:
            event_name = event.get("event", "")

            if event_name == "EGO_LANE_CHANGE_STARTED":
                self.lane_change_started += 1

            elif event_name == "EGO_LANE_CHANGE_COMPLETED":
                self.lane_change_completed += 1

            self.events.append({
                "time": data["simulation_time"],
                "event": event
            })

        current_lane = data["ego_lane"]

        left_lane = current_lane - 1 if current_lane > 0 else None
        right_lane = (
            current_lane + 1
            if current_lane < data["lane_count"] - 1
            else None
        )

        left = self._lane_value(
            data["lane_evaluations"],
            left_lane
        )

        right = self._lane_value(
            data["lane_evaluations"],
            right_lane
        )

        row = {
            "simulation_time": round(data["simulation_time"], 3),
            "ego_position": round(data["ego_position"], 3),
            "ego_speed_mps": round(speed, 3),
            "ego_speed_kmh": round(speed * 3.6, 2),
            "ego_acceleration": round(data["ego_acceleration"], 3),
            "ego_lane": current_lane + 1,
            "lane_change_active": data["lane_change_active"],
            "leader_id": data["leader_id"] or "",
            "leader_gap": self._value(gap),
            "leader_speed": self._value(data["leader_speed"]),
            "relative_speed": round(data["relative_speed"], 3),
            "predicted_gap_2s": self._value(data["predicted_gap"]),
            "ttc": self._value(data["ttc"]),
            "left_lane": left_lane + 1 if left_lane is not None else "",
            "left_lane_safe": left["safe"],
            "left_lane_reason": left["reason"],
            "left_front_gap": self._value(left["front_gap"]),
            "left_rear_gap": self._value(left["rear_gap"]),
            "right_lane": right_lane + 1 if right_lane is not None else "",
            "right_lane_safe": right["safe"],
            "right_lane_reason": right["reason"],
            "right_front_gap": self._value(right["front_gap"]),
            "right_rear_gap": self._value(right["rear_gap"]),
            "acc_emergency": data.get("emergency", False),
            "decision": data.get("decision", ""),
            "events": " | ".join(
                str(event.get("event", event))
                for event in events
            )
        }

        self.writer.writerow(row)

    def close(self, simulation_time, ego, ego_lane, collision):

        self.file.flush()
        self.file.close()

        average_speed = (
            self.speed_sum / self.sample_count
            if self.sample_count else 0.0
        )

        minimum_gap = (
            self.minimum_gap
            if self.minimum_gap != float("inf")
            else None
        )

        with open(
            self.summary_path,
            "w",
            encoding="utf-8"
        ) as report:

            report.write("REAL-TIME ACC SIMULATION REPORT\n")
            report.write("=" * 38 + "\n\n")

            report.write(f"Simulation time: {simulation_time:.2f} s\n")
            report.write(f"Recorded samples: {self.sample_count}\n")
            report.write(f"Average speed: {average_speed:.2f} m/s\n")
            report.write(f"Average speed: {average_speed * 3.6:.2f} km/h\n")
            report.write(f"Maximum speed: {self.maximum_speed:.2f} m/s\n")
            report.write(f"Minimum speed: {self.minimum_speed:.2f} m/s\n")
            report.write(f"Final speed: {ego.speed:.2f} m/s\n")
            report.write(f"Final position: {ego.position:.2f} m\n")
            report.write(f"Final lane: {ego_lane + 1}\n")

            report.write(
                f"Minimum observed leader gap: "
                f"{minimum_gap if minimum_gap is not None else 'N/A'} m\n"
            )

            report.write(
                f"Lane changes started: {self.lane_change_started}\n"
            )

            report.write(
                f"Lane changes completed: {self.lane_change_completed}\n"
            )

            report.write(
                f"Emergency braking samples: {self.emergency_count}\n"
            )

            report.write(f"Collision: {collision}\n")

            report.write("\nRECORDED EVENTS\n")
            report.write("-" * 38 + "\n")

            for item in self.events:
                report.write(
                    f"{item['time']:.2f}s | {item['event']}\n"
                )

        print("\nSIMULATION LOGGING COMPLETED")
        print("----------------------------")
        print(f"CSV log: {self.csv_path}")
        print(f"Summary: {self.summary_path}")
        print(f"Recorded samples: {self.sample_count}")
        print(f"Recorded events: {len(self.events)}")
