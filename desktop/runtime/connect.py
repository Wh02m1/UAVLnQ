from dronekit import connect, VehicleMode
from mission_commands import MoveToWaypoint, ReturnHome, Land
from data_logger import DataLogger
from launcher_runtime import managed_ns3_arguments
from pymavlink import mavutil
from concurrent.futures import ThreadPoolExecutor
import threading
import time
import subprocess
import zmq
import queue
import json
import math
import os
from pathlib import Path
import re
import shlex
import shutil
import sys

MANAGED_RUN = "--managed" in sys.argv[1:]
PUBLISHED_MESSAGES = {"GPS_RAW_INT": 0, "SYS_STATUS": 1, "HEARTBEAT": 2}
RTL_BRIDGE_TYPE = 3
NS3_LOG_PATH = Path("process-logs/ns-3.log")
CONNECTION_TIMEOUT = 75
TAKEOFF_TIMEOUT = 50
HEARTBEAT_TIMEOUT = 30

with open("drones_config.json") as f:
    config_file = json.load(f)

drones = config_file["Drones_config"]
CONNECTION_STRINGS_Dronekit = [d["dronekit_connection"] for d in drones]
CONNECTION_STRINGS_Mavlink = [d["mavlink_connection"] for d in drones]

#ns3_bin = "/home/boda/Desktop/ns-3-dev/build/scratch/NS3-Multi-Drone/ns3.44-NS3-Multi-Drone-default"
#ns3_bin = "/home/boda/Desktop/ns-3-dev/build/scratch/drone-mesh/ns3.44-drone_mesh-default"

# Get NS-3 configuration from JSON
try:
    ns3_config = config_file["NS3_config"]
    ns3_bin = ns3_config["ns3_bin"]          # required in JSON
    ns3_parameters = ns3_config["parameters"]  # required in JSON
except KeyError as e:
    raise RuntimeError(f"Missing NS3_config field in drones_config.json: {e}")

if MANAGED_RUN:
    managed_ns3_command = managed_ns3_arguments(
        Path(ns3_bin).resolve(), shlex.split(ns3_parameters), len(drones)
    )
    if [drone["id"] for drone in drones] != list(range(1, len(drones) + 1)) or any(
        not re.fullmatch(r"udp:127\.0\.0\.1:\d+", endpoint)
        for endpoint in CONNECTION_STRINGS_Dronekit + CONNECTION_STRINGS_Mavlink
    ):
        raise ValueError("The desktop launcher requires local SITL connections with consecutive system IDs.")

# ZMQ Setup for position publishing
context = zmq.Context()
position_publisher = context.socket(zmq.PUB)
bind_host = "127.0.0.1" if MANAGED_RUN else "*"
position_publisher.bind(f"tcp://{bind_host}:5556")

def publish_drone_mavlink(connections, stop_event):
    """
    Continuously capture GPS_RAW_INT and SYS_STATUS and HEARTBEAT messages from each drone
    and send raw MAVLink packets via ZMQ.

    Message format for ZMQ:
      - First byte: message type (0 = GPS_RAW_INT, 1 = SYS_STATUS, 2 = HEARTBEAT, 3 = leader RTL)
      - Second byte: zero-based drone index
      - Remaining bytes: raw MAVLink message bytes
    """
    message_types = list(PUBLISHED_MESSAGES)
    leader_rtl_sent = False
    while not stop_event.is_set():
        for index, master in connections.items():
            for _ in range(32):
                message = master.recv_match(type=message_types)
                if message is None:
                    break
                kind = message.get_type()
                position_publisher.send(bytes([PUBLISHED_MESSAGES[kind], index]) + message.get_msgbuf())
                if (MANAGED_RUN and not leader_rtl_sent and kind == "HEARTBEAT" and index == 0
                        and message.get_srcSystem() == 1
                        and message.get_srcComponent() == mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1
                        and message.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
                        and mavutil.mode_string_v10(message) == "RTL"):
                    mavlink = mavutil.mavlink
                    rtl = mavlink.MAVLink_mission_item_message(
                        0, mavlink.MAV_COMP_ID_AUTOPILOT1, 0, mavlink.MAV_FRAME_MISSION,
                        mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 1,
                        math.nan, math.nan, math.nan, math.nan, math.nan, math.nan, math.nan,
                    )
                    encoder = mavlink.MAVLink(None, srcSystem=1, srcComponent=mavlink.MAV_COMP_ID_AUTOPILOT1)
                    position_publisher.send(bytes([RTL_BRIDGE_TYPE, 0]) + rtl.pack(encoder))
                    leader_rtl_sent = True
                    print("Drone 1: RTL confirmed by heartbeat; sending command to ns-3")
        stop_event.wait(0.05)


class DynamicMissionController:
    """Controller for executing queued commands for a single drone."""
    def __init__(self, vehicle, drone_id):
        self.vehicle = vehicle
        self.drone_id = drone_id
        self.command_queue = queue.Queue()
        self.active = True
        self.current_command = None
        self.logger = None
        self.last_command_pop_time = None  # Timestamp of last command pop
        self._return_lock = threading.Lock()
        self._return_requested = False
        self._return_now = threading.Event()

        # Drone 1 publishes mission-complete when Land finishes
        self.complete_pub = None
        if self.drone_id == 1 and not MANAGED_RUN:
            self.complete_pub = context.socket(zmq.PUB)
            self.complete_pub.bind(f"tcp://{bind_host}:5560")

    def notify_command_popped(self):
        """Update timestamp when command is taken from queue."""
        self.last_command_pop_time = time.monotonic()

    def add_command(self, command):
        """Add command to execution queue."""
        with self._return_lock:
            if not self._return_requested:
                self.command_queue.put(command)

    def request_return(self, *, immediate=False):
        """Queue one return and landing, preempting waypoints for a mesh command."""
        with self._return_lock:
            if self._return_requested:
                return
            self._return_requested = True
            if immediate:
                self._return_now.set()
            else:
                self.queue_return_commands()
        print(f"Drone {self.drone_id}: Return to launch and landing queued")

    def queue_return_commands(self):
        self.command_queue.put(ReturnHome(self.vehicle))
        self.command_queue.put(Land(self.vehicle))

    def prepare_drone(self, target_altitude=10):
        """Arm drone and takeoff to initial altitude."""
        print(f"Drone {self.drone_id}: Preparing for mission...")
        deadline = time.monotonic() + TAKEOFF_TIMEOUT if MANAGED_RUN else math.inf
        self._set_mode("GUIDED", deadline)
        while self.active and not self.vehicle.is_armable:
            self.check_deadline(deadline, "become armable in GUIDED")
            print(f"Drone {self.drone_id}: Waiting to become armable...")
            time.sleep(1)
        if self.active:
            self._arm(deadline)
        if self.active:
            self._takeoff(target_altitude, deadline)

    def execute_mission(self):
        """Main mission loop: execute commands from queue after takeoff."""
        if not MANAGED_RUN:
            self.prepare_drone()
            self.start_logging()
        if not self.active:
            return
        print(f"Drone {self.drone_id}: Starting mission execution")
        self.execute_commands()

    def start_logging(self):
        results = os.environ.get("UAVLNQ_RESULTS_DIR") if MANAGED_RUN else None
        directory = Path(results) / "physical data captures" if results else None
        self.logger = DataLogger(self.vehicle, self.drone_id, directory)
        self.logger.start()

    def execute_commands(self):
        while self.active:
            try:
                if self._return_now.is_set():
                    self._return_now.clear()
                    self.current_command = None
                    while not self.command_queue.empty():
                        self.command_queue.get_nowait()
                    self.queue_return_commands()
                # If no current command, get next from queue
                if self.current_command is None:
                    if self.command_queue.empty():
                        time.sleep(1)
                        continue
                    self.current_command = self.command_queue.get()
                    self.notify_command_popped()
                    if isinstance(self.current_command, MoveToWaypoint):
                        waypoint = self.current_command
                        print(f"Drone {self.drone_id}: Waypoint east={waypoint.east:g} "
                              f"north={waypoint.north:g} up={waypoint.up:g}")
                    elif isinstance(self.current_command, ReturnHome):
                        print(f"Drone {self.drone_id}: Executing RTL")
                    self.current_command.begin()

                # Update command if supported
                if hasattr(self.current_command, 'update'):
                    self.current_command.update()

                # Check if command is done
                if self.current_command.is_done():
                    cmd = self.current_command
                    print(f"Drone {self.drone_id}: {type(cmd).__name__} completed")
                    # If this was Drone 1's Land, signal mission complete
                    if self.complete_pub and isinstance(cmd, Land):
                        print("Drone 1: Land done — publishing MISSION_COMPLETE")
                        self.complete_pub.send_string("MISSION_COMPLETE")
                    self.current_command = None
                else:
                    time.sleep(0.1)

            except Exception as e:
                print(f"Drone {self.drone_id}: Mission loop error: {e}")
                self.current_command = None

    def stop(self):
        """Stop mission execution loop."""
        self.active = False

    def check_deadline(self, deadline, action):
        if time.monotonic() >= deadline:
            raise RuntimeError(f"Drone {self.drone_id} could not {action}; see its SITL and MAVProxy logs.")

    def _set_mode(self, mode, deadline):
        """Set drone mode."""
        print(f"Drone {self.drone_id}: Setting mode to {mode}")
        self.vehicle.mode = VehicleMode(mode)
        while self.active and self.vehicle.mode.name != mode:
            self.check_deadline(deadline, f"enter {mode}")
            time.sleep(0.5)

    def _arm(self, deadline):
        """Arm the drone."""
        print(f"Drone {self.drone_id}: Arming...")
        self.vehicle.armed = True
        retry_at = time.monotonic() + 5
        while self.active and not self.vehicle.armed:
            self.check_deadline(deadline, "arm")
            time.sleep(0.5)
            if MANAGED_RUN and self.active and time.monotonic() >= retry_at:
                self.vehicle.armed = True
                retry_at = time.monotonic() + 5

    def _takeoff(self, target_altitude, deadline):
        """Takeoff to target altitude with timeout safety."""
        print(f"Drone {self.drone_id}: Taking off to {target_altitude}m")
        self.vehicle.simple_takeoff(target_altitude)
        start_time = time.monotonic()
        while self.active:
            alt = self.vehicle.location.global_relative_frame.alt
            if alt is not None and alt >= target_altitude * 0.95:
                print(f"Drone {self.drone_id}: Airborne at {alt:.1f} m")
                return
            if not MANAGED_RUN and time.monotonic() - start_time > 30:
                break
            self.check_deadline(deadline, f"reach {target_altitude} m")
            time.sleep(0.5)


class DroneCommander:
    def __init__(self):
        self.vehicles = {}
        self.mav_connections = {}
        self.connection_status = {}
        self.controllers = []  # Dynamic mission controllers
        self.threads = []    # Mission execution threads
        self.watchdog_threads = []
        self.watchdog_stop_events = []
        self.ns3_process = None
        self.stop_event = threading.Event()
        self.bridge_threads = []

        # Listen for Drone 1's mission-complete
        if not MANAGED_RUN:
            self.complete_sub = context.socket(zmq.SUB)
            self.complete_sub.connect("tcp://localhost:5560")
            self.complete_sub.setsockopt_string(zmq.SUBSCRIBE, "")

    def connect_single_drone(self, index, drone):
        drone_id = drone["id"]
        conn_str = drone["dronekit_connection"]
        telemetry_endpoint = drone["mavlink_connection"]
        try:
            self.connection_status[drone_id] = f"waiting for heartbeat on {telemetry_endpoint}"
            telemetry = mavutil.mavlink_connection(telemetry_endpoint)
            self.mav_connections[index] = telemetry
            deadline = time.monotonic() + HEARTBEAT_TIMEOUT
            while not self.stop_event.is_set():
                remaining = deadline - time.monotonic()
                heartbeat = telemetry.wait_heartbeat(timeout=remaining) if remaining > 0 else None
                if heartbeat is None:
                    raise RuntimeError(f"no heartbeat from system {drone_id} on {telemetry_endpoint}")
                if not MANAGED_RUN or heartbeat.get_srcSystem() == drone_id:
                    break
            if self.stop_event.is_set():
                return

            self.connection_status[drone_id] = f"opening DroneKit on {conn_str}"
            prearm_ready = threading.Event()
            if MANAGED_RUN:
                vehicle = connect(conn_str, heartbeat_timeout=HEARTBEAT_TIMEOUT)

                def update_prearm_status(_, __, status):
                    check = mavutil.mavlink.MAV_SYS_STATUS_PREARM_CHECK
                    check_enabled = status.onboard_control_sensors_enabled & check
                    if not check_enabled or status.onboard_control_sensors_health & check:
                        prearm_ready.set()
                    else:
                        prearm_ready.clear()

                vehicle.add_message_listener("SYS_STATUS", update_prearm_status)
            else:
                vehicle = connect(conn_str, wait_ready=True, heartbeat_timeout=30)
                prearm_ready.set()
            self.connection_status[drone_id] = f"waiting for pre-arm checks on {conn_str}"
            self.vehicles[drone_id] = vehicle
            print(f"Connected to drone {drone_id}, waiting for armable state...")
            try:
                while not (vehicle.is_armable and prearm_ready.is_set()):
                    if self.stop_event.wait(0.5):
                        return
            finally:
                if MANAGED_RUN:
                    vehicle.remove_message_listener("SYS_STATUS", update_prearm_status)
            self.connection_status[drone_id] = "ready"
            print(f"Drone {drone_id} connected and armable at {conn_str}")
        except Exception as e:
            self.connection_status[drone_id] = str(e)
            print(f"Failed to connect to drone {drone_id} ({conn_str}): {e}")

    def connect_drones(self, batch_size=5):
        """Open the fleet's links in parallel and preserve configured system IDs."""
        for batch_start in range(0, len(drones), batch_size):
            batch = drones[batch_start:batch_start + batch_size]
            threads = []
            deadline = time.monotonic() + CONNECTION_TIMEOUT
            for index, drone in enumerate(batch, start=batch_start):
                t = threading.Thread(target=self.connect_single_drone,
                                     args=(index, drone), daemon=True)
                t.start()
                threads.append(t)
            for t in threads:
                t.join(max(0, deadline - time.monotonic()))
            failures = [
                f"Drone {d['id']}: {self.connection_status.get(d['id'], 'connection did not start')}"
                for d in batch if self.connection_status.get(d["id"]) != "ready"
            ]
            if failures:
                raise RuntimeError("Fleet connection failed: " + " / ".join(failures))
        print(f"Successfully connected to {len(self.vehicles)} drones")

    def start_ns3(self):
        """Launch ns-3 and send output to the desktop launcher in managed runs."""
        print(f"NS-3 binary: {ns3_bin}")
        print(f"NS-3 parameters: {ns3_parameters}")

        if MANAGED_RUN:
            # A redirected C++ stdout stream can otherwise buffer many seconds of output.
            stdbuf = shutil.which("stdbuf")
            command = [stdbuf, "-oL", "-eL", *managed_ns3_command] if stdbuf else managed_ns3_command
            trace_fd = os.environ.get("UAVLNQ_TRACE_FD")
            inherited_fds = (int(trace_fd),) if trace_fd is not None else ()
            with NS3_LOG_PATH.open("w") as output:
                output.write(f"$ {shlex.join(map(str, managed_ns3_command))}\n")
                output.flush()
                try:
                    self.ns3_process = subprocess.Popen(
                        command, stdout=output, stderr=subprocess.STDOUT, pass_fds=inherited_fds,
                    )
                except OSError as error:
                    message = f"ns-3 could not start ({error.strerror})."
                    output.write(message + "\n")
                    raise RuntimeError(message) from error
                finally:
                    for fd in inherited_fds:
                        os.close(fd)
        else:
            self.ns3_process = subprocess.Popen(["xterm", "-hold", "-e", ns3_bin, ns3_parameters])

        print(f"NS-3 PID {self.ns3_process.pid}, started with parameters: {ns3_parameters}")

    def watchdog(self, drone_id, controller, stop_event):
        """Monitor mission file and queue new waypoints for the drone."""
        filename = Path(f"mission/mission-drone-{drone_id}.pln")
        offset = 0
        filename.touch(exist_ok=True)
        while not stop_event.is_set():
            try:
                if filename.stat().st_size < offset:
                    offset = 0
                with filename.open() as plan:
                    plan.seek(offset)
                    for line in iter(plan.readline, ""):
                        if MANAGED_RUN and drone_id != 1 and not line.endswith("\n"):
                            break  # The parser may still be appending the record.
                        offset = plan.tell()
                        parts = line.strip().split(",")
                        if MANAGED_RUN and drone_id != 1 and parts == [str(drone_id), "RTL"]:
                            print(f"Drone {drone_id}: Received leader RTL from ns-3")
                            controller.request_return(immediate=True)
                            continue
                        if len(parts) != 4 or parts[0].strip() != str(drone_id):
                            if line.strip():
                                print(f"Ignoring invalid waypoint in {filename}: {line.strip()}")
                            continue
                        try:
                            east, north, up = map(float, parts[1:])
                            if not all(map(math.isfinite, (east, north, up))):
                                raise ValueError("waypoint coordinates must be finite")
                        except ValueError as error:
                            print(f"Ignoring invalid waypoint in {filename}: {error}")
                            continue
                        controller.add_command(MoveToWaypoint(east, north, up, controller.vehicle))

                # If no command popped for 60s, queue RTL+LAND
                last_pop = controller.last_command_pop_time
                if (not MANAGED_RUN or drone_id == 1) and last_pop is not None and time.monotonic() - last_pop > 60:
                    controller.request_return()

            except (OSError, UnicodeError) as error:
                print(f"Could not read {filename}: {error}")
            stop_event.wait(0.5)

    def _handle_mission_complete(self):
        """When Drone 1 lands, queue RTL+LAND on other drones."""
        while not self.stop_event.is_set():
            try:
                msg = self.complete_sub.recv_string(zmq.NOBLOCK)
                if msg == "MISSION_COMPLETE":
                    print("Commander: Leader landed. Checking follower return status.")
                    for ctrl in self.controllers[1:]:
                        ctrl.request_return()
            except zmq.Again:
                time.sleep(0.5)
            except Exception as e:
                print(f"Mission complete handler error: {e}")
                time.sleep(1)

    def start_missions(self):
        """Execute missions on all drones concurrently"""
        self.controllers = [
            DynamicMissionController(self.vehicles[drone["id"]], drone["id"]) for drone in drones
        ]
        if MANAGED_RUN:
            for controller in self.controllers:
                controller.start_logging()
            with ThreadPoolExecutor(max_workers=len(self.controllers)) as pool:
                takeoffs = [pool.submit(controller.prepare_drone) for controller in self.controllers]
                for takeoff in takeoffs:
                    takeoff.result()

        print("\nStarting NS-3 simulation...")
        self.start_ns3()
        if not MANAGED_RUN:
            time.sleep(2)  # Give NS-3 a moment to start

        # Start MAVLink publishing thread
        print("Starting MAVLink publisher...")
        mavlink_thread = threading.Thread(
            target=publish_drone_mavlink,
            args=(self.mav_connections, self.stop_event),
            daemon=True
        )
        self.bridge_threads = [mavlink_thread]
        if not MANAGED_RUN:
            self.bridge_threads.append(threading.Thread(target=self._handle_mission_complete, daemon=True))
        for thread in self.bridge_threads:
            thread.start()

        print("\nStarting drone missions...")
        for ctrl in self.controllers:
            # Start watchdog on mission file FIRST
            ev = threading.Event()
            wd = threading.Thread(
                target=self.watchdog,
                args=(ctrl.drone_id, ctrl, ev),
                daemon=True
            )
            wd.start()
            self.watchdog_threads.append(wd)
            self.watchdog_stop_events.append(ev)

            # Then start mission execution thread
            t = threading.Thread(target=ctrl.execute_mission, daemon=True)
            t.start()
            self.threads.append(t)

        if MANAGED_RUN:
            return_code = self.ns3_process.wait()
            with NS3_LOG_PATH.open("a") as output:
                output.write(f"\nns-3 exited with code {return_code}.\n")
            if return_code:
                raise RuntimeError(f"ns-3 exited with code {return_code}. See the ns-3 terminal.")
            print("NS-3 simulation completed.")
        else:
            for t in self.threads:
                t.join()

        print("All missions completed or stopped.")

    def cleanup(self):
        """Clean up resources when missions are complete"""
        print("Cleaning up resources...")
        self.stop_event.set()

        # Stop filesystem watchdogs
        for ev in self.watchdog_stop_events:
            ev.set()

        # Stop all controllers
        for ctrl in self.controllers:
            ctrl.stop()

        # Terminate NS-3 simulation if still running
        if self.ns3_process and self.ns3_process.poll() is None:
            print("Terminating NS-3 simulation...")
            self.ns3_process.terminate()
            try:
                self.ns3_process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                self.ns3_process.kill()
                self.ns3_process.wait()

        for thread in self.bridge_threads + self.watchdog_threads + self.threads:
            thread.join()
        for ctrl in self.controllers:
            if ctrl.logger:
                ctrl.logger.stop()

        # Close all vehicles
        for vehicle in list(self.vehicles.values()):
            try:
                if vehicle.armed:
                    vehicle.mode = VehicleMode("LAND")
                    if not MANAGED_RUN:
                        time.sleep(1)
                vehicle.close()
            except Exception as e:
                print(f"Error closing vehicle: {e}")

        # Close ZMQ connections
        try:
            for connection in list(self.mav_connections.values()):
                connection.close()
            context.destroy(linger=0)
            print("ZMQ connections closed")
        except Exception as e:
            print(f"Error closing ZMQ: {e}")


if __name__ == "__main__":
    commander = DroneCommander()
    try:
        commander.connect_drones(batch_size=len(drones) if MANAGED_RUN else 5)
        if not MANAGED_RUN:
            print(">> Waiting 5 seconds before starting missions...")
            time.sleep(5)
        commander.start_missions()
    finally:
        commander.cleanup()
