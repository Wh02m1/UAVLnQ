import json
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

from launcher_runtime import MULTI_MESH
from run_report import load_report, saved_runs


class RunReportTests(unittest.TestCase):
    def setUp(self):
        temporary = TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        self.run = self.root / "runs" / MULTI_MESH / "20261129-160000-example"
        self.captures = self.root / "results" / MULTI_MESH / self.run.name
        self.write(self.run / "drones_config.json", json.dumps({
            "Drones_config": [{"id": sid} for sid in (1, 2, 3)],
            "NS3_config": {"parameters": "--simTime=90 --n=3"},
        }))

    @staticmethod
    def write(path, text):
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text)

    def test_independent_rtl_evidence_and_partial_trace(self):
        self.write(self.run / "ns3-output/live-network.csv", "\n".join((
            "tx,15,1,2,39,49,16", "rx,15.1,1,2,39,49,16",
            "tx,20,1,2,39,49,20", "tx,20,1,3,39,49,20",
            "tx,21,1,2,39,49,20", "rx,21.1,1,2,39,49,20",
            "rx,21.2,4,3,39,49,20", "rx,21.3,1,3,39,0,20",
            "totals,22,0,4", "totals,99,1,4",  # The last record is still being written.
        )))
        self.write(self.run / "process-logs/controller.log", "\n".join((
            "Drone 1: Airborne at 10 m", "Drone 2: Airborne at 10 m",
            "Drone 2: Received leader RTL from ns-3", "Drone 3: Executing RTL", "Drone 1: Land completed", "",
        )))
        path = self.captures / "physical data captures"
        self.write(path / "drone-2.csv", "timestamp,mode\n2026-11-29T16:00:21,RTL\n")
        self.write(path / "drone-3.csv", "timestamp,mode\n2026-11-29T16:00:21,GUIDED\n")

        report = load_report(self.run, self.captures)
        leader, second, third = report.drones
        self.assertEqual(saved_runs(self.root), [self.run])
        self.assertEqual(report.duration, 90)
        self.assertFalse(report.trace_complete)
        self.assertEqual(report.trace_time, 22)
        self.assertEqual(report.viewer_skipped, 4)
        self.assertTrue(leader.land_completed)
        self.assertFalse(leader.flight_samples)
        self.assertEqual((second.waypoint_received, second.waypoint_sent, second.rtl_attempts), (1, 1, 2))
        self.assertEqual((second.first_rtl_send, second.first_rtl_receive), (20, 21.1))
        self.assertTrue(second.controller_received)
        self.assertEqual(second.first_rtl_sample, "2026-11-29T16:00:21")
        self.assertEqual(third.rtl_attempts, 1)
        self.assertIsNone(third.first_rtl_receive)
        self.assertFalse(third.controller_received)
        self.assertTrue(third.flight_samples)
        self.assertIsNone(third.first_rtl_sample)

    def test_missing_sources_and_final_trace_marker(self):
        report = load_report(self.run, self.captures)
        self.assertIsNone(report.trace_time)
        self.assertFalse(report.controller_log)
        self.assertFalse(any(drone.flight_samples for drone in report.drones))
        self.write(self.run / "ns3-output/live-network.csv", "totals,90,1,0\n")
        report = load_report(self.run, self.captures)
        self.assertTrue(report.trace_complete)
        self.assertEqual(report.trace_time, 90)

    def test_archived_effects_use_known_labels(self):
        config_path = self.run / "drones_config.json"
        config = json.loads(config_path.read_text())
        config["Attack_config"] = [
            {"name": "BatterySpoofing"}, {"name": "BatterySpoofing"},
            {"name": "MissionInjection"}, {"name": "HeartbeatFlood"},
            {"name": "unknown"}, {"name": []},
        ]
        self.write(config_path, json.dumps(config))
        report = load_report(self.run, self.captures)
        self.assertEqual(report.archived_effects, (
            ("Cyber-physical", ("Mission change (conditional)",)),
            ("Telemetry and display", ("Battery spoofing",)),
            ("Network traffic", ("Heartbeat flood",)),
        ))


if __name__ == "__main__":
    unittest.main()
