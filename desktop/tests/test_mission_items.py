import unittest
from pathlib import Path
from types import SimpleNamespace

from compact_mission import LEADER_WAYPOINTS, MissionItems
from launcher_runtime import ATTACKER_MESH, FIXED_MESH, MULTI_MESH, managed_ns3_arguments, validate_fleet


class MissionItemsTests(unittest.TestCase):
    def test_original_profile_records_the_simulated_waypoint(self):
        mavlink = SimpleNamespace(MAV_COMP_ID_AUTOPILOT1=1, MAV_CMD_NAV_WAYPOINT=16,
                                  MAV_CMD_NAV_RETURN_TO_LAUNCH=20, MAV_FRAME_MISSION=2,
                                  MAV_FRAME_LOCAL_ENU=4)
        waypoint = SimpleNamespace(
            get_type=lambda: "MISSION_ITEM", get_srcSystem=lambda: 1, get_srcComponent=lambda: 1,
            target_system=2, target_component=1, command=16, frame=4, x=50, y=60, z=30,
        )
        original = MissionItems(3, mavlink, compact=False)
        compact = MissionItems(3, mavlink)
        self.assertEqual(original.record(waypoint), (2, "2,50.0000000,60.0000000,30.0"))
        target = tuple(base + offset for base, offset in zip(LEADER_WAYPOINTS[0], compact.offsets[2]))
        self.assertEqual(compact.record(waypoint), (2, f"2,{target[0]},{target[1]},{target[2]}"))

    def test_launcher_supports_the_two_baseline_topologies(self):
        validate_fleet(FIXED_MESH, 3)
        validate_fleet(MULTI_MESH, 30)
        with self.assertRaises(ValueError):
            validate_fleet(ATTACKER_MESH, 3)

    def test_launcher_accepts_default_and_release_binary_names(self):
        fixed = Path(FIXED_MESH) / "ns3-dev-three_drone_mesh_normal"
        args = ["--simTime=25"]
        for binary in (fixed, fixed.with_name(fixed.name + "-default")):
            self.assertEqual(managed_ns3_arguments(binary, args, 3), [binary, *args])
        multi = Path(MULTI_MESH) / f"ns3-dev-{MULTI_MESH}"
        multi_args = ["--simTime=25", "--n=5"]
        self.assertEqual(managed_ns3_arguments(multi, multi_args, 5), [multi, *multi_args])
