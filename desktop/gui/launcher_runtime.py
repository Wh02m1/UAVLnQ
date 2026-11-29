"""Build and supervise a local UAVLnQ desktop simulation."""

import json
import os
import re
import shlex
import shutil
import signal
import socket
import subprocess
import tempfile
import time
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path

from compact_mission import COMPACT_MISSION, ORIGINAL_MISSION, write_leader_plan

ROOT = Path(__file__).resolve().parent
DATA_ROOT = Path(os.environ.get("UAVLNQ_DATA_DIR", ROOT)).resolve()
CONFIG = "drones_config.json"
FIXED_MESH = "3-Leader-Follower-Drone-Mesh"
MULTI_MESH = "Multi-Leader-Follower-Drone-Mesh"
ATTACKER_MESH = "3-Leader-Follower-Drone-Mesh-with-attacker"
MESH_TARGETS = {
    FIXED_MESH: "three_drone_mesh_normal",
    MULTI_MESH: MULTI_MESH,
}
MAX_DRONES = 254

SERVICES = ("QGroundControl", "Mission controller", "MAVLink parser", "ns-3")
STARTUP_TIMEOUT = 180


def vehicle_names(count):
    return {sid: f"{'Leader' if sid == 1 else 'Follower'} · {sid:02d}" for sid in range(1, count + 1)}


def validate_fleet(topology, count):
    if topology not in MESH_TARGETS:
        raise ValueError("Choose a supported leader–follower mesh.")
    if topology == FIXED_MESH and count != 3:
        raise ValueError("The fixed mesh requires three drones.")
    if not 2 <= count <= MAX_DRONES:
        raise ValueError(f"The multi-drone mesh supports 2 to {MAX_DRONES} drones.")


def managed_ns3_arguments(binary, parameters, count):
    """Validate the executable and arguments shared by the launcher and controller."""
    topology = binary.parent.name
    validate_fleet(topology, count)
    expected = 2 if topology == MULTI_MESH else 1
    if (not is_mesh_executable(binary, topology)
            or len(parameters) != expected or not re.fullmatch(r"--simTime=[1-9]\d*", parameters[0])
            or (topology == MULTI_MESH and parameters[1] != f"--n={count}")):
        raise ValueError("The ns-3 executable and arguments must match the selected mesh and fleet size.")
    return [binary, *parameters]


def is_mesh_executable(binary, topology):
    target = re.escape(MESH_TARGETS[topology])
    return re.fullmatch(rf"ns3[\w.-]*-{target}(?:-[\w.-]+)?", binary.name) is not None


@dataclass(frozen=True)
class Installation:
    ardupilot: Path
    ns3: Path
    qgroundcontrol: Path
    python: Path
    mavproxy: Path

    @classmethod
    def discover(cls, root=ROOT):
        workspace = root.parent
        qgc_dir = workspace / "QGroundControl"
        qgc = next(iter(sorted(qgc_dir.glob("QGroundControl*.AppImage"))), qgc_dir / "QGroundControl")
        return cls(
            workspace / "ardupilot",
            workspace / "ns-3-dev",
            qgc,
            root / ".venv/bin/python",
            Path(shutil.which("mavproxy.py") or Path.home() / "venv-ardupilot/bin/mavproxy.py"),
        )


def read_config(root=DATA_ROOT):
    try:
        config = json.loads((root / CONFIG).read_text())
    except FileNotFoundError:
        return {}
    if not isinstance(config, dict):
        raise ValueError(f"{CONFIG} must contain a JSON object.")
    return config


def configured_duration(root=DATA_ROOT):
    try:
        config = read_config(root)
        parameters = shlex.split(config.get("NS3_config", {}).get("parameters", ""))
        return next(int(value.split("=", 1)[1]) for value in parameters if value.startswith("--simTime="))
    except (AttributeError, StopIteration, ValueError):
        return 200


def configured_mission_profile(root=DATA_ROOT):
    try:
        if read_config(root).get("Mission_profile") == ORIGINAL_MISSION:
            return ORIGINAL_MISSION
    except ValueError:
        pass
    return COMPACT_MISSION


def configured_fleet(root=DATA_ROOT):
    try:
        config = read_config(root)
        if config.get("Topology") in MESH_TARGETS:
            topology = config["Topology"]
            count = len(config.get("Drones_config", [])) or 3
            if topology == MULTI_MESH and 2 <= count <= MAX_DRONES:
                return MULTI_MESH, count
            if topology == FIXED_MESH:
                return FIXED_MESH, 3
        binary = config.get("NS3_config", {}).get("ns3_bin") or ""
        count = len(config.get("Drones_config", []))
        if Path(binary).parent.name == MULTI_MESH and 2 <= count <= MAX_DRONES:
            return MULTI_MESH, count
    except (AttributeError, TypeError, ValueError):
        pass
    return FIXED_MESH, 3


def save_config(path, config):
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(mode="w", dir=path.parent, delete=False) as stream:
            temporary = Path(stream.name)
            json.dump(config, stream, indent=4)
            stream.write("\n")
        if path.exists():
            temporary.chmod(path.stat().st_mode & 0o777)
        temporary.replace(path)
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)


def drone_configurations(existing, count):
    if not isinstance(existing, list) or any(not isinstance(item, dict) or "id" not in item for item in existing):
        raise ValueError(f"Drones_config in {CONFIG} must be a list of objects with drone IDs.")
    by_id = {item["id"]: item for item in existing}
    drones = []
    for instance in range(count):
        sysid = instance + 1
        base_port = 14550 + 10 * instance
        drones.append({
            **by_id.get(sysid, {}),
            "id": sysid,
            "dronekit_connection": f"udp:127.0.0.1:{base_port + 1}",
            "mavlink_connection": f"udp:127.0.0.1:{base_port + 2}",
            "mavlink_parser_connection": f"udp:127.0.0.1:{base_port + 3}",
            "qgroundcontrol_port": 14550,
        })
    return drones


def check_ports(drones):
    udp_ports = {14550}
    tcp_ports = {5555, 5556}
    for instance, drone in enumerate(drones):
        udp_ports.add(5501 + 10 * instance)
        tcp_ports.update(5760 + 10 * instance + serial_offset for serial_offset in (0, 2, 3))
        udp_ports.update(int(drone[field].rsplit(":", 1)[1]) for field in (
            "dronekit_connection", "mavlink_connection", "mavlink_parser_connection",
        ))
    for kind, ports in ((socket.SOCK_DGRAM, udp_ports), (socket.SOCK_STREAM, tcp_ports)):
        for port in sorted(ports):
            with socket.socket(socket.AF_INET, kind) as probe:
                try:
                    if kind == socket.SOCK_STREAM:
                        probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                    probe.bind(("0.0.0.0", port))
                except OSError as error:
                    protocol = "UDP" if kind == socket.SOCK_DGRAM else "TCP"
                    raise RuntimeError(f"Cannot reserve {protocol} port {port} ({error.strerror}).") from error


def reset_follower_plans(mission_directory, count):
    for drone_id in range(2, count + 1):
        (mission_directory / f"mission-drone-{drone_id}.pln").write_bytes(b"")


@dataclass
class Process:
    service: str
    handle: subprocess.Popen


class Simulation:
    """A single run. Call tick from the desktop event loop to monitor its children."""

    def __init__(self, installation, duration, root=DATA_ROOT, *, topology=FIXED_MESH, count=3,
                 mission_profile=COMPACT_MISSION):
        self.installation = installation
        self.duration = duration
        self.root = root
        self.source = ROOT if root == DATA_ROOT else root
        self.topology = topology
        self.count = count
        self.mission_profile = mission_profile
        self.vehicles = vehicle_names(count)
        self.directory = None
        self.results_directory = None
        self.processes = []
        self.logs = {}
        self.states = dict.fromkeys((*self.vehicles.values(), *SERVICES), "Waiting")
        self.phase = "Starting"
        self.message = "Launching the simulation services…"
        self.network_started = None
        self.network_completed = False
        self.network_stream = None
        self.controller_error = None
        self.parser_vehicles = set()
        self.startup_deadline = None
        self.shutdown_deadline = None
        self.result = None

    @property
    def active(self):
        return self.phase in {"Starting", "Running", "Stopping"}

    @property
    def airborne_count(self):
        return sum(self.states[name] == "Airborne" for name in self.vehicles.values())

    @property
    def takeoff_detail(self):
        waiting = [(sid, self.states[name]) for sid, name in self.vehicles.items() if self.states[name] != "Airborne"]
        if not waiting:
            return "All drones airborne. Waiting for ns-3 to start…"
        drones = ", ".join(f"{sid} ({state.lower()})" for sid, state in waiting[:3])
        if len(waiting) > 3:
            drones += f", +{len(waiting) - 3} more"
        return f"Waiting for drones {drones}. ns-3 starts once the fleet is airborne."

    def start(self):
        validate_fleet(self.topology, self.count)
        if self.topology == MULTI_MESH and self.mission_profile not in (COMPACT_MISSION, ORIGINAL_MISSION):
            raise ValueError("Choose a supported mission profile.")
        compact = self.topology == MULTI_MESH and self.mission_profile == COMPACT_MISSION
        setup = self.installation
        arducopter = setup.ardupilot / "build/sitl/bin/arducopter"
        defaults = setup.ardupilot / "Tools/autotest/default_params/copter.parm"
        scratch = setup.ns3 / "build/scratch" / self.topology
        binaries = sorted(path for path in scratch.glob("ns3*")
                          if is_mesh_executable(path, self.topology) and path.is_file() and os.access(path, os.X_OK))
        config = read_config(self.root)
        ns3_settings = config.setdefault("NS3_config", {})
        if not isinstance(ns3_settings, dict):
            raise ValueError(f"NS3_config in {CONFIG} must be a JSON object.")
        previous = Path(ns3_settings.get("ns3_bin") or "").absolute()
        binary = previous if previous in binaries else next(iter(binaries), None)
        missing = [str(path) for path in (arducopter, setup.qgroundcontrol, setup.python, setup.mavproxy)
                   if not path.is_file() or not os.access(path, os.X_OK)]
        if not defaults.is_file():
            missing.append(str(defaults))
        if binary is None:
            missing.append(f"Built ns-3 mesh executable in {scratch}")
        if missing:
            raise RuntimeError("Check these paths in Installation:\n" + "\n".join(missing))
        if self.duration < 1:
            raise ValueError("Enter a simulation duration of at least one second.")
        mission_directory = self.root / "mission"
        leader_plan = mission_directory / "mission-drone-1.pln"
        if not compact and not leader_plan.is_file():
            raise RuntimeError(f"Leader mission file is missing: {leader_plan}")

        try:
            subprocess.run(
                [setup.python, "-c", "import dronekit, pymavlink, zmq"],
                check=True, capture_output=True, text=True, timeout=5,
            )
        except subprocess.CalledProcessError as error:
            raise RuntimeError(f"UAVLnQ Python could not load its dependencies.\n{error.stderr.strip()}") from error
        except subprocess.TimeoutExpired as error:
            raise RuntimeError("UAVLnQ Python took too long to load its dependencies.") from error

        drones = drone_configurations(config.get("Drones_config", []), self.count)
        check_ports(drones)
        config["Drones_config"] = drones
        config["Topology"] = self.topology
        if self.topology == MULTI_MESH:
            config["Mission_profile"] = self.mission_profile
        config.pop("Flight_config", None)
        parameters = [f"--simTime={self.duration}"]
        if self.topology == MULTI_MESH:
            parameters.append(f"--n={self.count}")
        managed_ns3_arguments(binary.resolve(), parameters, self.count)
        ns3_settings.update(ns3_bin=str(binary.resolve()), parameters=shlex.join(parameters))
        config.pop("Attack_config", None)

        runs = self.root / "runs" / self.topology
        runs.mkdir(parents=True, exist_ok=True)
        self.directory = Path(tempfile.mkdtemp(prefix=datetime.now().strftime("%Y%m%d-%H%M%S-"), dir=runs))
        for name in ("process-logs", "ns3-output", "mission"):
            (self.directory / name).mkdir()
        results = self.root / "results" / self.topology / self.directory.name
        results.mkdir(parents=True)
        (results / "physical data captures").mkdir()
        (results / "network data capture").mkdir()
        self.results_directory = results.resolve()
        run_leader_plan = self.directory / "mission" / leader_plan.name
        if compact:
            write_leader_plan(run_leader_plan)
        else:
            shutil.copyfile(leader_plan, run_leader_plan)
        reset_follower_plans(self.directory / "mission", self.count)
        reset_follower_plans(mission_directory, self.count)
        save_config(self.directory / CONFIG, config)
        save_config(self.root / CONFIG, config)

        for index, service in enumerate(self.vehicles.values()):
            directory = self.directory / f"sitl-{index}"
            directory.mkdir()
            self.spawn(service, f"sitl-{index}", [
                arducopter, "-I", str(index), "--sysid", str(index + 1),
                "--model", "+", "--speedup", "1", "--defaults", defaults,
            ], directory)

        qgc_env = self.environment()
        if setup.qgroundcontrol.suffix.lower() == ".appimage" and not os.access("/dev/fuse", os.R_OK | os.W_OK):
            qgc_env.setdefault("APPIMAGE_EXTRACT_AND_RUN", "1")
        self.spawn("QGroundControl", "qgroundcontrol", [setup.qgroundcontrol], self.directory, qgc_env)

        for index, (service, drone) in enumerate(zip(self.vehicles.values(), drones)):
            outputs = [drone[field] for field in ("dronekit_connection", "mavlink_connection", "mavlink_parser_connection")]
            command = [
                setup.mavproxy, "--non-interactive", "--retries=20", "--default-modules=output",
                f"--master=tcp:127.0.0.1:{5760 + 10 * index}",
                f"--sitl=127.0.0.1:{5501 + 10 * index}",
                *(f"--out={endpoint}" for endpoint in outputs),
            ]
            self.spawn(service, f"mavproxy-{index}", command, self.directory / f"sitl-{index}")

        self.network_stream, trace_sender = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
        self.network_stream.setblocking(False)
        with trace_sender:
            trace_fd = trace_sender.fileno()
            controller = ROOT / "compact_mission.py" if compact else self.source / "connect.py"
            self.spawn(
                "Mission controller", "controller",
                [setup.python, "-u", controller, "--managed"], self.directory,
                environment=self.environment(UAVLNQ_TRACE_FD=str(trace_fd),
                                             UAVLNQ_RESULTS_DIR=str(self.results_directory)),
                pass_fds=(trace_fd,),
            )
        parser_args = [] if compact else ["--original"]
        self.spawn("MAVLink parser", "parser", [setup.python, "-u", ROOT / "compact_mission.py", *parser_args], self.directory)
        self.logs["ns-3"] = self.directory / "process-logs/ns-3.log"
        self.states["Mission controller"] = "Connecting"
        self.states["MAVLink parser"] = "Connecting"
        self.startup_deadline = time.monotonic() + STARTUP_TIMEOUT
        self.message = f"Waiting for all {self.count} drones to connect and reach takeoff altitude…"

    @staticmethod
    def environment(**extra):
        return {**os.environ, "PYTHONUNBUFFERED": "1", **extra}

    def spawn(self, service, log_name, command, directory, environment=None, pass_fds=()):
        path = self.directory / f"process-logs/{log_name}.log"
        self.logs[log_name] = path
        with path.open("w") as stream:
            stream.write(f"$ {shlex.join(map(str, command))}\n")
            stream.flush()
            handle = subprocess.Popen(
                command, cwd=directory, env=environment or self.environment(), stdin=subprocess.DEVNULL,
                stdout=stream, stderr=subprocess.STDOUT, start_new_session=True, pass_fds=pass_fds,
            )
        self.processes.append(Process(service, handle))
        self.states[service] = "Starting"

    def read_network_events(self):
        if self.network_stream is None:
            return []

        events = []
        for _ in range(2048):
            try:
                events.append(self.network_stream.recv(16384))
            except BlockingIOError:
                if not self.active:
                    self.network_stream.close()
                    self.network_stream = None
                break
        return events

    def observe(self, source, line):
        if self.phase not in {"Starting", "Running"}:
            return
        if source == "controller":
            if line.startswith("NS-3 PID "):
                self.states["ns-3"] = self.states["Mission controller"] = "Running"
                self.phase = "Running"
                self.message = f"The {self.count}-drone mesh is running."
                self.network_started = time.monotonic()
            elif line.startswith("NS-3 simulation completed."):
                self.states["ns-3"] = "Complete"
                self.network_completed = True
            elif line.startswith("RuntimeError: "):
                self.controller_error = line[len("RuntimeError: "):]
                if self.controller_error.startswith("ns-3 "):
                    self.states["ns-3"] = "Failed"
            for drone_id in re.findall(r"Connected to drone (\d+), waiting for armable state", line):
                self.set_vehicle_state(drone_id, "Calibrating")
            for drone_id in re.findall(r"Drone (\d+) connected and armable at ", line):
                self.set_vehicle_state(drone_id, "Ready")
            for drone_id, state in re.findall(r"Drone (\d+): (Arming|Taking off|Airborne)", line):
                self.set_vehicle_state(drone_id, state)
        elif source == "parser":
            self.parser_vehicles.update(re.findall(r"Connected to Drone (\d+)", line))
            if len(self.parser_vehicles) == self.count:
                self.states["MAVLink parser"] = "Receiving"

    def set_vehicle_state(self, drone_id, state):
        name = self.vehicles.get(int(drone_id))
        if name is not None:
            self.states[name] = state

    def tick(self):
        if self.phase == "Stopping":
            self.poll_shutdown()
            return
        if not self.active:
            return
        for process in self.processes:
            code = process.handle.poll()
            if code is None:
                if process.service == "QGroundControl":
                    self.states[process.service] = "Running"
                continue
            if process.service == "Mission controller" and code == 0 and self.network_completed:
                self.stop("Complete", "Simulation complete. Results are ready.")
            else:
                detail = f"{process.service} exited with code {code}. See the process logs."
                if process.service == "Mission controller" and self.controller_error:
                    detail = self.controller_error
                self.stop("Failed", detail, failed_service=process.service)
            return
        if self.phase == "Starting" and time.monotonic() >= self.startup_deadline:
            self.stop("Failed", f"The fleet did not reach takeoff altitude after {STARTUP_TIMEOUT // 60} minutes. See the process logs.",
                      failed_service="Mission controller")

    def stop(self, result="Stopped", message="Simulation stopped.", failed_service=None):
        if self.phase == "Stopping":
            return
        self.phase = "Stopping"
        self.message = "Shutting down simulation services…"
        self.result = (result, message)
        if failed_service:
            self.states[failed_service] = "Failed"
        if result == "Failed" and self.states["ns-3"] == "Running":
            self.states["ns-3"] = "Interrupted"
        self.signal_all(signal.SIGTERM)
        self.shutdown_deadline = time.monotonic() + 3
        self.poll_shutdown()

    def signal_all(self, sig):
        for process in reversed(self.processes):
            try:
                os.killpg(process.handle.pid, sig)
            except ProcessLookupError:
                pass

    def poll_shutdown(self):
        for process in self.processes:
            process.handle.poll()
        groups = [process for process in self.processes if self.group_alive(process.handle.pid)]
        if groups and time.monotonic() < self.shutdown_deadline:
            return
        if groups:
            self.signal_all(signal.SIGKILL)
            if any(process.handle.poll() is None for process in groups):
                return
        self.phase, self.message = self.result
        if self.directory:
            try:
                reset_follower_plans(self.directory / "mission", self.count)
                reset_follower_plans(self.root / "mission", self.count)
            except OSError as error:
                self.phase = "Failed"
                self.message = f"Could not clear the follower plans: {error}"
        for name, state in self.states.items():
            if state not in {"Failed", "Complete", "Interrupted"}:
                self.states[name] = "Stopped" if state != "Waiting" else state

    @staticmethod
    def group_alive(pid):
        try:
            os.killpg(pid, 0)
            return True
        except ProcessLookupError:
            return False
