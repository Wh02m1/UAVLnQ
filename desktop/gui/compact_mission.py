"""Compact mission geometry and the bundled ns-3 waypoint adapter."""

import json
import math
import socket
import sys
import threading
from itertools import cycle
from pathlib import Path


COMPACT_MISSION = "compact"
ORIGINAL_MISSION = "original"
LEADER_WAYPOINTS = ((0, 4, 10), (4, 4, 10), (4, 0, 10))
SLOT_SPACING = 4
SLOT_RADIUS = 19


def follower_offsets(count):
    """Number nearby horizontal slots first, then add altitude levels."""
    horizontal = range(-16, 17, SLOT_SPACING)
    slots = []
    for up in range(0, SLOT_RADIUS, SLOT_SPACING):
        layer = [
            (east, north, up)
            for east in horizontal for north in horizontal
            if 0 < east**2 + north**2 + up**2 <= SLOT_RADIUS**2
        ]
        slots.extend(sorted(layer, key=lambda slot: slot[0]**2 + slot[1]**2))
    if not 2 <= count <= len(slots) + 1:
        raise ValueError(f"Unsupported compact formation size: {count}.")
    return dict(enumerate(slots[:count - 1], start=2))


def write_leader_plan(path):
    path.write_text("".join(f"1,{east},{north},{up}\n" for east, north, up in LEADER_WAYPOINTS))


class MissionItems:
    def __init__(self, count, mavlink, compact=True):
        self.offsets = follower_offsets(count)
        self.next_waypoint = dict.fromkeys(self.offsets, 0)
        self.mavlink = mavlink
        self.compact = compact

    def record(self, message):
        mavlink = self.mavlink
        autopilot = mavlink.MAV_COMP_ID_AUTOPILOT1
        if (message.get_type() != "MISSION_ITEM" or message.get_srcSystem() != 1
                or message.get_srcComponent() != autopilot or message.target_component != autopilot
                or message.target_system not in self.offsets):
            return None

        drone_id = message.target_system
        if message.command == mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH and message.frame == mavlink.MAV_FRAME_MISSION:
            return drone_id, f"{drone_id},RTL"
        if message.command != mavlink.MAV_CMD_NAV_WAYPOINT or message.frame != mavlink.MAV_FRAME_LOCAL_ENU:
            return None
        if not self.compact:
            if not all(map(math.isfinite, (message.x, message.y, message.z))):
                return None
            return drone_id, f"{drone_id},{message.x:.7f},{message.y:.7f},{message.z:.1f}"

        index = self.next_waypoint[drone_id]
        if index >= len(LEADER_WAYPOINTS):
            return None
        self.next_waypoint[drone_id] += 1
        # The bundled ns-3 sends three waypoint rounds with sequence zero.
        # Map each round to the selected formation while retaining its timing.
        east, north, up = (base + offset for base, offset in zip(LEADER_WAYPOINTS[index], self.offsets[drone_id]))
        return drone_id, f"{drone_id},{east},{north},{up}"


def forward_telemetry(drone, mavutil):
    drone_id = drone["id"]
    print(f"Connecting to Drone {drone_id} at {drone['mavlink_parser_connection']}...")
    try:
        link = mavutil.mavlink_connection(drone["mavlink_parser_connection"])
        try:
            link.wait_heartbeat()
            print(f"Connected to Drone {drone_id}")
            destination = ("127.0.0.1", drone["qgroundcontrol_port"])
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as qgc:
                while True:
                    if link.select(0.5) and (packet := link.recv()):
                        qgc.sendto(packet, destination)
        finally:
            link.close()
    except OSError as error:
        print(f"Drone {drone_id} telemetry failed: {error}")


def parse_mission_items(compact=True):
    import zmq
    from pymavlink import mavutil

    drones = json.loads(Path("drones_config.json").read_text())["Drones_config"]
    mission = MissionItems(len(drones), mavutil.mavlink, compact)
    parser = mavutil.mavlink.MAVLink(None)
    parser.robust_parsing = True
    with zmq.Context() as context, context.socket(zmq.SUB) as subscriber:
        subscriber.setsockopt(zmq.SUBSCRIBE, b"")
        subscriber.connect("tcp://127.0.0.1:5555")
        for drone in drones:
            threading.Thread(target=forward_telemetry, args=(drone, mavutil), daemon=True).start()
        print("Waiting for ns-3 mission items.")
        while True:
            for message in parser.parse_buffer(subscriber.recv()) or ():
                record = mission.record(message)
                if record is None:
                    continue
                drone_id, line = record
                plan = Path("mission") / f"mission-drone-{drone_id}.pln"
                with plan.open("a") as stream:
                    stream.write(line + "\n")
                print(f"Appended mission item to {plan}: {line}")


def publish_positions(controller, connections, stop_event):
    """Feed ns-3 recent positions without queueing an entire fleet's telemetry."""
    mavutil = controller.mavutil
    mavlink = mavutil.mavlink
    slots = cycle(sorted(connections))
    pending = {}
    leader_rtl_sent = False
    while not stop_event.is_set():
        for index, link in connections.items():
            for _ in range(32):
                message = link.recv_match(type=["GPS_RAW_INT", "HEARTBEAT"])
                if message is None:
                    break
                if message.get_srcSystem() != index + 1:
                    continue
                if message.get_type() == "GPS_RAW_INT":
                    pending[index] = message.get_msgbuf()
                elif (index == 0 and not leader_rtl_sent
                      and message.get_srcComponent() == mavlink.MAV_COMP_ID_AUTOPILOT1
                      and message.base_mode & mavlink.MAV_MODE_FLAG_SAFETY_ARMED
                      and mavutil.mode_string_v10(message) == "RTL"):
                    rtl = mavlink.MAVLink_mission_item_message(
                        0, mavlink.MAV_COMP_ID_AUTOPILOT1, 0, mavlink.MAV_FRAME_MISSION,
                        mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 1, *([math.nan] * 7),
                    )
                    encoder = mavlink.MAVLink(None, srcSystem=1, srcComponent=mavlink.MAV_COMP_ID_AUTOPILOT1)
                    controller.position_publisher.send(bytes((controller.RTL_BRIDGE_TYPE, 0)) + rtl.pack(encoder))
                    leader_rtl_sent = True
                    print("Drone 1: RTL confirmed by heartbeat; sending command to ns-3")

        # The bundled ns-3 bridge reads at most one message every 10 ms. Send
        # up to 60 positions/s and keep capacity for the leader's RTL record.
        for _ in range(min(3, len(connections))):
            index = next(slots)
            if index in pending:
                controller.position_publisher.send(bytes((controller.PUBLISHED_MESSAGES["GPS_RAW_INT"], index))
                                                   + pending.pop(index))
        stop_event.wait(0.05)


def run_controller():
    import connect as controller

    # Reuse the packaged controller with a bounded position feed for this mission.
    def publish(connections, stop_event):
        publish_positions(controller, connections, stop_event)

    controller.publish_drone_mavlink = publish
    commander = controller.DroneCommander()
    try:
        commander.connect_drones(batch_size=len(controller.drones))
        commander.start_missions()
    finally:
        commander.cleanup()


if __name__ == "__main__":
    if "--managed" in sys.argv[1:]:
        run_controller()
    else:
        parse_mission_items(compact="--original" not in sys.argv[1:])
