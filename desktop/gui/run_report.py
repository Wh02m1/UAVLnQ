"""Read-only results assembled from a saved UAVLnQ run."""

import csv
import math
import re
from dataclasses import dataclass

from launcher_runtime import CONFIG, MAX_DRONES, read_config


@dataclass
class DroneOutcome:
    drone_id: int
    airborne: bool = False
    waypoint_sent: int = 0
    waypoint_received: int = 0
    rtl_attempts: int = 0
    first_rtl_send: float | None = None
    first_rtl_receive: float | None = None
    controller_received: bool = False
    flight_samples: bool = False
    first_rtl_sample: str | None = None
    land_completed: bool = False


@dataclass
class RunReport:
    drones: tuple[DroneOutcome, ...]
    mission: str | None
    duration: int | None
    archived_effects: tuple[tuple[str, tuple[str, ...]], ...] = ()
    trace_time: float | None = None
    trace_complete: bool = False
    viewer_skipped: int = 0
    controller_log: bool = False

    @property
    def followers(self):
        return tuple(drone for drone in self.drones if drone.drone_id != 1)


CONTROLLER_EVENT = re.compile(
    r"Drone (\d+): (Airborne at |Received leader RTL from ns-3|Land completed)"
)
CONTROLLER_FIELDS = {
    "Airborne at ": "airborne",
    "Received leader RTL from ns-3": "controller_received",
    "Land completed": "land_completed",
}
MISSION_ITEM, NAV_WAYPOINT, NAV_RTL = 39, 16, 20
ARCHIVED_EFFECTS = {
    "Cyber-physical": {
        "ForceDisarm": "Force disarm", "FlightTermination": "Flight termination",
        "ForceRTL": "Force RTL", "SpeedManipulation": "Speed manipulation",
        "HomePositionHijack": "Home position change", "MissionInjection": "Mission change (conditional)",
    },
    "Telemetry and display": {
        "GPSSpoofing": "GPS spoofing", "BatterySpoofing": "Battery spoofing",
        "QGCLocationSpoofing": "QGC location spoofing", "GhostDroneFlood": "Ghost drones",
    },
    "Network traffic": {"HeartbeatFlood": "Heartbeat flood"},
}


def saved_runs(root):
    return sorted((path.parent for path in (root / "runs").glob(f"*/*/{CONFIG}")),
                  key=lambda path: path.name, reverse=True)


def complete_lines(path):
    """Ignore a partially written final record when inspecting a live run."""
    try:
        with path.open(encoding="utf-8", errors="replace") as stream:
            for line in stream:
                if line.endswith("\n"):
                    yield line
    except FileNotFoundError:
        return


def read_network(path, report, drones):
    for row in csv.reader(complete_lines(path)):
        if len(row) < 2:
            continue
        event = row[0]
        try:
            at = float(row[1])
            if not math.isfinite(at) or at < 0:
                continue
            if event == "totals" and len(row) >= 4:
                finished, skipped = int(row[2]), int(row[3])
                if finished not in (0, 1) or skipped < 0:
                    continue
                report.trace_complete |= bool(finished)
                report.viewer_skipped = max(report.viewer_skipped, skipped)
            elif event in ("tx", "rx") and len(row) in (6, 7):
                source, target, message, size = map(int, row[2:6])
                if size <= 0:
                    continue
                command = int(row[6]) if len(row) == 7 else None
                drone = drones.get(target)
                if source == 1 and target != 1 and drone and message == MISSION_ITEM:
                    if command == NAV_WAYPOINT:
                        if event == "tx":
                            drone.waypoint_sent += 1
                        else:
                            drone.waypoint_received += 1
                    elif command == NAV_RTL:
                        if event == "tx":
                            drone.rtl_attempts += 1
                            if drone.first_rtl_send is None:
                                drone.first_rtl_send = at
                        elif drone.first_rtl_receive is None:
                            drone.first_rtl_receive = at
            elif event == "positions":
                if len(row) not in (2 + 2 * len(drones), 4 + 2 * len(drones)):
                    continue
            elif event == "links":
                if len(row) <= 2 or (len(row) - 2) % 4:
                    continue
            else:
                continue
        except ValueError:
            continue
        report.trace_time = max(report.trace_time or 0.0, at)


def read_controller(path, report, drones):
    for line in complete_lines(path):
        report.controller_log = True
        for match in CONTROLLER_EVENT.finditer(line):
            drone = drones.get(int(match[1]))
            if drone:
                setattr(drone, CONTROLLER_FIELDS[match[2]], True)


def read_telemetry(path, drone):
    for row in csv.DictReader(complete_lines(path)):
        timestamp = row.get("timestamp")
        mode = row.get("mode")
        if not timestamp or not mode:
            continue
        drone.flight_samples = True
        if mode.strip().upper() == "RTL":
            drone.first_rtl_sample = timestamp.strip()
            return


def archived_effects(config):
    values = config.get("Attack_config")
    if not isinstance(values, list):
        return ()
    names = {entry["name"] for entry in values
             if isinstance(entry, dict) and isinstance(entry.get("name"), str)}
    effects = []
    for group, labels in ARCHIVED_EFFECTS.items():
        selected = tuple(label for name, label in labels.items() if name in names)
        if selected:
            effects.append((group, selected))
    return tuple(effects)


def load_report(run_dir, captures_dir):
    config = read_config(run_dir)
    configured_drones = config.get("Drones_config")
    if not isinstance(configured_drones, list) or not 1 <= len(configured_drones) <= MAX_DRONES:
        raise ValueError("The saved run has no readable fleet configuration.")
    drone_ids = [drone.get("id") if isinstance(drone, dict) else None for drone in configured_drones]
    if any(type(sid) is not int or not 1 <= sid <= MAX_DRONES for sid in drone_ids) or len(set(drone_ids)) != len(drone_ids):
        raise ValueError("The saved fleet configuration contains invalid drone IDs.")
    drones = {sid: DroneOutcome(sid) for sid in sorted(drone_ids)}
    ns3_config = config.get("NS3_config")
    parameters = str(ns3_config.get("parameters", "")) if isinstance(ns3_config, dict) else ""
    duration = re.search(r"(?:^|\s)--simTime=(\d+)(?:\s|$)", parameters)
    mission = config.get("Mission_profile")
    report = RunReport(tuple(drones.values()), mission if isinstance(mission, str) else None,
                       int(duration[1]) if duration else None, archived_effects=archived_effects(config))
    read_network(run_dir / "ns3-output/live-network.csv", report, drones)
    read_controller(run_dir / "process-logs/controller.log", report, drones)
    for drone in report.drones:
        read_telemetry(captures_dir / "physical data captures" / f"drone-{drone.drone_id}.csv", drone)
    return report
