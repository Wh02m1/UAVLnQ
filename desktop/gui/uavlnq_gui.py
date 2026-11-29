#!/usr/bin/python3
"""Native GTK desktop launcher for UAVLnQ."""

import re
import signal
import sys
import time
from collections import deque
from pathlib import Path

try:
    import gi
    gi.require_version("Gdk", "3.0")
    gi.require_version("GdkPixbuf", "2.0")
    gi.require_version("Gtk", "3.0")
    from gi.repository import Gdk, GLib, Gtk
    from live_network import LiveNetwork
    from results_view import ResultsView
except (ImportError, ValueError):
    raise SystemExit("Use /usr/bin/python3 with python3-gi, python3-cairo, and gir1.2-gtk-3.0 installed.")

from compact_mission import COMPACT_MISSION, ORIGINAL_MISSION
from launcher_runtime import (
    DATA_ROOT, FIXED_MESH, MAX_DRONES, MULTI_MESH, SERVICES, Installation, Simulation,
    configured_duration, configured_fleet, configured_mission_profile, vehicle_names,
)


TERMINAL_COLORS = re.compile(r"\x1b\[[0-9;]*m")

CSS = """
window { background: #f2f0eb; color: #272621; }
.masthead { background: #fffcf7; padding: 14px 24px; border-bottom: 1px solid #dfd9cf; }
.wordmark { color: #272621; font-size: 20px; font-weight: 800; }
.subtitle { color: #696257; font-size: 11px; }
.brand {
    background: #35312b; color: #fff0dc; border-radius: 9px;
    min-width: 41px; min-height: 41px; font-size: 13px; font-weight: 800;
}
.intro { font-size: 30px; font-weight: 800; color: #28251f; }
.muted { color: #625d54; }
.card, .metric { background: #fffdf8; border: 1px solid #dfd9cf; border-radius: 11px; padding: 16px; }
.metric { padding: 10px 15px; }
.metric-value { font-size: 23px; font-weight: 800; }
.success-text { color: #28604a; }
.warning-text { color: #914321; }
.timestamp { color: #5a5146; font-family: monospace; }
.section { font-size: 16px; font-weight: 800; }
.field { font-weight: 700; }
.run-state { font-size: 14px; font-weight: 800; color: #8b3e26; }
.progress trough { background: #ede3d8; border: none; min-height: 6px; border-radius: 5px; }
.progress progress { background: #aa4f31; border: none; min-height: 6px; border-radius: 5px; }
.service-name { font-weight: 600; }
.packet-list { color: #494339; font-family: monospace; font-size: 12px; }
.result-table header button {
    background: #f5f0e7; color: #564c40; text-shadow: none;
    border-color: #e5ded0; box-shadow: none; font-weight: 700; padding: 5px 7px;
}
.result-table.view:selected { background-color: #e8dfd1; color: #302722; }
.state {
    background: #f0ede7; color: #625d54; border-radius: 8px;
    font-size: 12px; font-weight: 700; padding: 3px 9px;
}
.state.live { background: #e3efe5; color: #28543d; }
.state.pending { background: #f7ebd5; color: #72501f; }
.state.bad { background: #f9e7df; color: #933921; }
.row { padding: 3px 0; }
.log-shell { border: 1px solid #e3dcd0; border-radius: 8px; background: #f5f0e7; padding: 8px; }
.log, .log text { color: #322c24; background: #f5f0e7; font-family: monospace; font-size: 12px; }
button { border-radius: 7px; padding: 6px 11px; }
.navigation { background: #f0ebe2; border-radius: 8px; padding: 3px; }
.navigation button {
    min-width: 100px; border: 1px solid transparent; border-radius: 6px;
    background: transparent; color: #63594d; box-shadow: none; font-weight: 600;
}
.navigation button:checked { background: #fffef9; color: #302722; border-color: #e0d7ca; }
.navigation button:hover { color: #8b3e26; }
.start {
    background: #a3472b; border-color: #a3472b; color: #fff9f2;
    text-shadow: none; font-weight: 800;
}
.start:hover { background: #85371f; }
.start:disabled { background: #ebe4d9; border-color: #e4dbcf; color: #776c5e; }
.stop { background: #fffdf8; color: #423a31; text-shadow: none; border-color: #ddd4c6; }
.stop:hover { background: #f4ede3; }
.stop:disabled { background: #f5f0e7; border-color: #e7e0d5; color: #756b5f; }
"""


def label(text="", style=None):
    widget = Gtk.Label(label=text, xalign=0)
    if style:
        widget.get_style_context().add_class(style)
    return widget


def box(vertical=False, spacing=0, style=None):
    widget = Gtk.Box(orientation=Gtk.Orientation.VERTICAL if vertical else Gtk.Orientation.HORIZONTAL,
                     spacing=spacing)
    if style:
        widget.get_style_context().add_class(style)
    return widget


def button(text, handler, style=None):
    widget = Gtk.Button.new_with_label(text)
    widget.connect("clicked", handler)
    if style:
        widget.get_style_context().add_class(style)
    return widget


def show_state(widget, state):
    if widget.get_text() == state:
        return
    widget.set_text(state)
    context = widget.get_style_context()
    for style in ("live", "pending", "bad"):
        context.remove_class(style)
    if state in {"Ready", "Running", "Receiving", "Airborne", "Complete"}:
        context.add_class("live")
    elif state in {"Starting", "Connecting", "Calibrating", "Arming", "Taking off"}:
        context.add_class("pending")
    elif state in {"Failed", "Interrupted"}:
        context.add_class("bad")


class InstallationDialog(Gtk.Dialog):
    fields = (
        ("ardupilot", "ArduPilot checkout", True),
        ("ns3", "ns-3 checkout", True),
        ("qgroundcontrol", "QGroundControl executable", False),
        ("python", "UAVLnQ Python", False),
        ("mavproxy", "MAVProxy executable", False),
    )

    def __init__(self, parent, installation):
        super().__init__(title="Installation paths", transient_for=parent, modal=True)
        self.set_default_size(750, -1)
        self.add_buttons("Cancel", Gtk.ResponseType.CANCEL, "Apply", Gtk.ResponseType.OK)
        self.set_default_response(Gtk.ResponseType.OK)
        grid = Gtk.Grid(column_spacing=12, row_spacing=12, margin=20)
        self.get_content_area().add(grid)
        self.entries = {}
        for row, (key, title, is_directory) in enumerate(self.fields):
            entry = Gtk.Entry(text=str(getattr(installation, key)), hexpand=True)
            entry.set_activates_default(True)
            self.entries[key] = entry
            grid.attach(label(title, "field"), 0, row, 1, 1)
            grid.attach(entry, 1, row, 1, 1)
            grid.attach(button("Browse…", lambda _, e=entry, t=title, d=is_directory: self.browse(e, t, d)),
                        2, row, 1, 1)
        self.show_all()

    def browse(self, entry, title, is_directory):
        action = Gtk.FileChooserAction.SELECT_FOLDER if is_directory else Gtk.FileChooserAction.OPEN
        chooser = Gtk.FileChooserDialog(title=title, transient_for=self, action=action)
        chooser.add_buttons("Cancel", Gtk.ResponseType.CANCEL, "Select", Gtk.ResponseType.OK)
        path = Path(entry.get_text()).expanduser()
        chooser.set_current_folder(str(path if path.is_dir() else path.parent))
        if chooser.run() == Gtk.ResponseType.OK:
            entry.set_text(chooser.get_filename())
        chooser.destroy()

    def installation(self):
        paths = {key: Path(entry.get_text().strip()).expanduser().absolute() for key, entry in self.entries.items()}
        return Installation(**paths)


class Launcher(Gtk.ApplicationWindow):
    def __init__(self, application):
        super().__init__(application=application, title="UAVLnQ — Simulation Console")
        self.set_default_size(1180, 850)
        self.set_size_request(850, 580)
        self.installation = Installation.discover()
        self.run = None
        self.log_offsets = {}
        self.log_fragments = {}
        self.entries = deque(maxlen=3000)
        self.ns3_has_output = False
        self.closing = False
        self.connect("delete-event", self.on_close)

        outer = box(True)
        self.add(outer)
        self.pages = Gtk.Stack()
        self.pages.set_hhomogeneous(False)
        self.pages.set_transition_type(Gtk.StackTransitionType.CROSSFADE)
        outer.pack_start(self.header(), False, False, 0)

        outer.pack_start(self.pages, True, True, 0)
        scroll = Gtk.ScrolledWindow()
        scroll.set_policy(Gtk.PolicyType.NEVER, Gtk.PolicyType.AUTOMATIC)
        self.pages.add_titled(scroll, "simulation", "Simulation")
        content = box(True, 15)
        content.set_border_width(26)
        scroll.add(content)

        heading = box(True, 4)
        heading.add(label("Simulation", "intro"))
        heading.add(label("ArduCopter SITL · leader–follower Wi-Fi mesh", "muted"))
        content.pack_start(heading, False, False, 0)

        columns = box(spacing=15)
        size_group = Gtk.SizeGroup(mode=Gtk.SizeGroupMode.HORIZONTAL)
        for panel in (self.scenario(), self.services()):
            size_group.add_widget(panel)
            columns.pack_start(panel, True, True, 0)
        content.pack_start(columns, False, False, 0)
        consoles = Gtk.Paned(orientation=Gtk.Orientation.HORIZONTAL, wide_handle=True)
        consoles.pack1(self.ns3_panel(), True, False)
        consoles.pack2(self.logs_panel(), True, False)
        consoles.set_position(510)
        content.pack_start(consoles, True, True, 0)

        self.network_view = LiveNetwork()
        network_scroll = Gtk.ScrolledWindow()
        network_scroll.set_policy(Gtk.PolicyType.NEVER, Gtk.PolicyType.AUTOMATIC)
        network_scroll.add(self.network_view)
        self.pages.add_titled(network_scroll, "network", "Live network")

        self.results_view = ResultsView(DATA_ROOT)
        results_scroll = Gtk.ScrolledWindow()
        results_scroll.set_policy(Gtk.PolicyType.NEVER, Gtk.PolicyType.AUTOMATIC)
        results_scroll.add(self.results_view)
        self.pages.add_titled(results_scroll, "results", "Results")
        self.pages.connect("notify::visible-child-name", self.page_changed)

        self.show_all()
        self.change_topology(self.topology)
        self.refresh()
        GLib.timeout_add(200, self.tick)

    def header(self):
        header = box(spacing=12, style="masthead")
        emblem = label("UQ", "brand")
        emblem.set_xalign(0.5)
        name = box(True, 2)
        name.add(label("UAVLnQ", "wordmark"))
        name.add(label("Simulation console", "subtitle"))
        self.start_button = button("Start simulation", self.start, "start")
        self.stop_button = button("Stop", self.stop, "stop")
        for control in (self.start_button, self.stop_button):
            control.set_valign(Gtk.Align.CENTER)
        navigation = Gtk.StackSwitcher(stack=self.pages, valign=Gtk.Align.CENTER)
        navigation.get_style_context().add_class("navigation")
        header.set_center_widget(navigation)
        header.pack_start(emblem, False, False, 0)
        header.pack_start(name, True, True, 0)
        header.pack_end(self.start_button, False, False, 0)
        header.pack_end(self.stop_button, False, False, 0)
        return header

    def scenario(self):
        card = box(True, 12, "card")
        title = box(spacing=8)
        title.pack_start(label("Scenario", "section"), True, True, 0)
        self.install_button = button("Installation…", self.edit_installation)
        title.pack_end(self.install_button, False, False, 0)
        card.pack_start(title, False, False, 0)

        mesh, count = configured_fleet()
        topology_row = box(spacing=8)
        topology_row.pack_start(label("Topology", "field"), True, True, 0)
        self.topology = Gtk.ComboBoxText()
        self.topology.append(FIXED_MESH, "3-drone leader–follower")
        self.topology.append(MULTI_MESH, "Multi-drone leader–follower")
        self.topology.set_active_id(mesh)
        topology_row.pack_end(self.topology, False, False, 0)
        card.pack_start(topology_row, False, False, 0)

        fleet_row = box(spacing=8)
        fleet_row.pack_start(label("Drones", "field"), True, True, 0)
        self.fleet_size = Gtk.SpinButton.new_with_range(2, MAX_DRONES, 1)
        self.fleet_size.set_numeric(True)
        self.fleet_size.set_value(count)
        self.fleet_size.set_sensitive(mesh == MULTI_MESH)
        self.fleet_size.set_tooltip_text("System 1 is the leader. The remaining drones are followers.")
        self.topology.connect("changed", self.change_topology)
        fleet_row.pack_end(self.fleet_size, False, False, 0)
        card.pack_start(fleet_row, False, False, 0)

        self.mission_row = box(spacing=8)
        self.mission_row.set_no_show_all(True)
        self.mission_row.pack_start(label("Mission", "field"), True, True, 0)
        self.mission_profile = Gtk.ComboBoxText()
        self.mission_profile.append(COMPACT_MISSION, "Compact formation")
        self.mission_profile.append(ORIGINAL_MISSION, "Original routes")
        self.mission_profile.set_active_id(configured_mission_profile())
        self.mission_profile.set_tooltip_text("Compact formation keeps followers near the leader throughout the mission.")
        self.mission_row.pack_end(self.mission_profile, False, False, 0)
        for child in self.mission_row.get_children():
            child.show()
        card.pack_start(self.mission_row, False, False, 0)

        duration_row = box(spacing=8)
        duration_title = label("Simulation duration", "field")
        self.duration = Gtk.SpinButton.new_with_range(1, 2147483647, 1)
        self.duration.set_value(configured_duration())
        self.duration.set_numeric(True)
        self.duration.set_width_chars(7)
        self.duration.set_tooltip_text("The timer starts when the ns-3 simulation begins.")
        duration_title.set_mnemonic_widget(self.duration)
        duration_row.pack_start(duration_title, True, True, 0)
        duration_row.pack_start(self.duration, False, False, 0)
        duration_row.add(label("seconds", "muted"))
        card.pack_start(duration_row, False, False, 0)
        card.pack_start(Gtk.Separator(), False, False, 0)
        card.pack_start(label("Session", "field"), False, False, 0)
        state_row = box(spacing=8)
        self.status = label("Ready", "run-state")
        self.elapsed = label("", "muted")
        state_row.pack_start(self.status, True, True, 0)
        state_row.pack_end(self.elapsed, False, False, 0)
        card.pack_start(state_row, False, False, 0)
        self.progress = Gtk.ProgressBar()
        self.progress.get_style_context().add_class("progress")
        card.pack_start(self.progress, False, False, 0)
        self.message = label("Start a simulation to connect the fleet.", "muted")
        self.message.set_line_wrap(True)
        self.message.set_max_width_chars(44)
        card.pack_start(self.message, False, False, 0)
        self.change_topology(self.topology)
        return card

    def change_topology(self, _):
        topology = self.topology.get_active_id()
        is_multi = topology == MULTI_MESH
        if not is_multi:
            self.fleet_size.set_value(3)
        self.fleet_size.set_sensitive(is_multi)
        self.mission_row.set_visible(is_multi)
        if hasattr(self, "service_rows"):
            self.populate_services(vehicle_names(self.fleet_size.get_value_as_int()))
            self.populate_log_sources(vehicle_names(self.fleet_size.get_value_as_int()))

    def services(self):
        card = box(True, 7, "card")
        card.pack_start(label("Services", "section"), False, False, 3)
        scroller = Gtk.ScrolledWindow()
        scroller.set_policy(Gtk.PolicyType.NEVER, Gtk.PolicyType.AUTOMATIC)
        scroller.set_min_content_height(240)
        self.service_rows = box(True, 7)
        scroller.add(self.service_rows)
        card.pack_start(scroller, True, True, 0)
        self.populate_services(vehicle_names(self.fleet_size.get_value_as_int()))
        return card

    def populate_services(self, vehicles):
        for row in self.service_rows.get_children():
            row.destroy()
        self.service_labels = {}
        for name in (*vehicles.values(), *SERVICES):
            row = box(spacing=8, style="row")
            row.pack_start(label(name, "service-name"), True, True, 0)
            self.service_labels[name] = label("Waiting", "state")
            row.pack_end(self.service_labels[name], False, False, 0)
            self.service_rows.pack_start(row, False, False, 0)
        self.service_rows.show_all()

    def logs_panel(self):
        card = box(True, 9, "card")
        toolbar = box(spacing=8)
        toolbar.pack_start(label("Process logs", "section"), True, True, 0)
        self.source = Gtk.ComboBoxText()
        toolbar.pack_end(self.source, False, False, 0)
        card.pack_start(toolbar, False, False, 0)
        self.log_view, _ = self.log_area(card)
        self.source.connect("changed", lambda _: self.refresh_logs())
        self.populate_log_sources(vehicle_names(self.fleet_size.get_value_as_int()))
        return card

    def populate_log_sources(self, vehicles):
        self.source.remove_all()
        for key, name in (
            ("all", "All services"), ("qgroundcontrol", "QGroundControl"),
            ("controller", "Mission controller"), ("parser", "MAVLink parser"),
        ):
            self.source.append(key, name)
        for sid, name in vehicles.items():
            self.source.append(f"sitl-{sid - 1}", name)
        self.source.set_active_id("all")

    def ns3_panel(self):
        card = box(True, 9, "card")
        header = box(spacing=8)
        header.set_size_request(-1, 38)
        header.pack_start(label("ns-3 terminal", "section"), True, True, 0)
        self.ns3_state = label("Waiting", "state")
        self.ns3_state.set_valign(Gtk.Align.CENTER)
        header.pack_end(self.ns3_state, False, False, 0)
        card.pack_start(header, False, False, 0)
        self.ns3_view, self.ns3_scroll = self.log_area(card)
        self.ns3_view.get_buffer().set_text("Start a simulation to launch ns-3.")
        return card

    @staticmethod
    def log_area(card):
        shell = box(True, style="log-shell")
        scroll = Gtk.ScrolledWindow()
        scroll.set_min_content_height(150)
        view = Gtk.TextView(editable=False, cursor_visible=False, monospace=True, wrap_mode=Gtk.WrapMode.WORD_CHAR)
        view.get_style_context().add_class("log")
        scroll.add(view)
        shell.pack_start(scroll, True, True, 0)
        card.pack_start(shell, True, True, 0)
        return view, scroll

    def edit_installation(self, _):
        dialog = InstallationDialog(self, self.installation)
        if dialog.run() == Gtk.ResponseType.OK:
            self.installation = dialog.installation()
        dialog.destroy()

    def start(self, _):
        self.duration.update()
        self.fleet_size.update()
        self.run = Simulation(self.installation, self.duration.get_value_as_int(),
                              topology=self.topology.get_active_id(), count=self.fleet_size.get_value_as_int(),
                              mission_profile=self.mission_profile.get_active_id())
        self.log_offsets.clear()
        self.log_fragments.clear()
        self.entries.clear()
        self.populate_services(self.run.vehicles)
        self.populate_log_sources(self.run.vehicles)
        self.ns3_has_output = False
        self.refresh_logs()
        try:
            self.run.start()
        except (OSError, ValueError, RuntimeError, TypeError) as error:
            self.entries.append(("launcher", str(error)))
            self.run.stop("Failed", str(error).splitlines()[0])
            self.refresh_logs()
        else:
            self.pages.set_visible_child_name("network")
        self.network_view.update(self.run)
        self.refresh()

    def stop(self, _):
        if self.run and self.run.active:
            self.run.stop()
            self.refresh()

    def page_changed(self, pages, _):
        if pages.get_visible_child_name() == "results":
            live_dir = self.run.directory if self.run and self.run.active else None
            self.results_view.refresh_history(live_dir)

    def read_logs(self):
        changed = False
        for name, path in self.run.logs.items():
            try:
                with path.open("rb") as stream:
                    stream.seek(self.log_offsets.get(name, 0))
                    data = stream.read(65536)
                    self.log_offsets[name] = stream.tell()
            except FileNotFoundError:
                continue
            if not data:
                continue
            lines = (self.log_fragments.pop(name, b"") + data).split(b"\n")
            self.log_fragments[name] = lines.pop()[-65536:]
            decoded = []
            for raw in lines:
                line = TERMINAL_COLORS.sub("", raw.decode("utf-8", errors="replace")).strip()
                if line:
                    decoded.append(line)
                    self.entries.append((name, line))
                    self.run.observe(name, line)
                    changed = True
            if name == "ns-3" and decoded:
                self.append_ns3_output(decoded)
        if changed:
            self.refresh_logs()

    def append_ns3_output(self, lines):
        buffer = self.ns3_view.get_buffer()
        adjustment = self.ns3_scroll.get_vadjustment()
        follow = adjustment.get_upper() - adjustment.get_value() - adjustment.get_page_size() <= 5
        if not self.ns3_has_output:
            buffer.set_text("")
            self.ns3_has_output = True
            follow = True
        buffer.insert(buffer.get_end_iter(), "\n".join(lines) + "\n")
        excess = buffer.get_line_count() - 501
        if excess > 0:
            buffer.delete(buffer.get_start_iter(), buffer.get_iter_at_line(excess))
        if follow:
            self.ns3_view.scroll_to_iter(buffer.get_end_iter(), 0, False, 0, 0)

    def refresh_logs(self):
        if self.source.get_model() is None:
            return
        source = self.source.get_active_id() or "all"
        selected = {source}
        if source.startswith("sitl-"):
            selected.add(source.replace("sitl-", "mavproxy-"))
        lines = [f"[{name}] {line}" for name, line in self.entries if source == "all" or name in selected][-360:]
        buffer = self.log_view.get_buffer()
        buffer.set_text("\n".join(lines) if lines else "Process output will appear here.")
        self.log_view.scroll_to_iter(buffer.get_end_iter(), 0, False, 0, 0)

    def refresh(self):
        run = self.run
        active = bool(run and run.active)
        self.start_button.set_sensitive(not active)
        self.stop_button.set_sensitive(active and run.phase != "Stopping")
        self.duration.set_sensitive(not active)
        self.topology.set_sensitive(not active)
        self.fleet_size.set_sensitive(not active and self.topology.get_active_id() == MULTI_MESH)
        self.mission_profile.set_sensitive(not active)
        self.install_button.set_sensitive(not active)
        if run is None:
            return
        self.status.set_text(run.phase)
        taking_off = run.phase == "Starting" and run.startup_deadline is not None
        self.message.set_text(run.takeoff_detail if taking_off else run.message)
        for name, widget in self.service_labels.items():
            show_state(widget, run.states.get(name, "Waiting"))
        show_state(self.ns3_state, run.states["ns-3"])
        if not self.ns3_has_output:
            if run.phase == "Failed":
                terminal_message = f"ns-3 has no output for this run.\n{run.message}"
            elif run.phase == "Running":
                terminal_message = "Waiting for output from ns-3…"
            elif run.phase in {"Stopping", "Stopped"}:
                terminal_message = "The run stopped before ns-3 produced output."
            else:
                terminal_message = f"ns-3 starts after all {run.count} drones reach takeoff altitude."
            self.ns3_view.get_buffer().set_text(terminal_message)
        if run.network_started is None:
            if taking_off:
                self.elapsed.set_text(f"{run.airborne_count}/{run.count} airborne")
                self.progress.set_fraction(run.airborne_count / run.count)
            elif run.phase == "Starting":
                self.elapsed.set_text("")
                self.progress.pulse()
            else:
                self.elapsed.set_text("")
                self.progress.set_fraction(0)
        else:
            elapsed = min(run.duration, int(time.monotonic() - run.network_started))
            if run.network_completed:
                elapsed = run.duration
            if run.active or run.network_completed:
                self.elapsed.set_text(f"{elapsed} / {run.duration} s")
                self.progress.set_fraction(elapsed / run.duration)

    def tick(self):
        if self.run:
            self.read_logs()
            self.run.tick()
            self.network_view.update(self.run)
            self.refresh()
            if self.pages.get_visible_child_name() == "results":
                live_dir = self.run.directory if self.run.active else None
                if live_dir != self.results_view.active_run:
                    self.results_view.refresh_history(live_dir)
        if self.closing and not self.run.active:
            self.destroy()
            return GLib.SOURCE_REMOVE
        return GLib.SOURCE_CONTINUE

    def on_close(self, *_):
        if self.run and self.run.active:
            self.closing = True
            self.stop(None)
            return True
        return False


def main():
    if not Gtk.init_check()[0]:
        raise SystemExit("Open the UAVLnQ launcher from a Linux graphical desktop session.")
    css = Gtk.CssProvider()
    css.load_from_data(CSS.encode("utf-8"))
    Gtk.StyleContext.add_provider_for_screen(Gdk.Screen.get_default(), css, Gtk.STYLE_PROVIDER_PRIORITY_APPLICATION)
    app = Gtk.Application(application_id="org.uavlnq.Simulation")

    def activate(application):
        window = application.get_active_window() or Launcher(application)
        window.present()

    def close():
        window = app.get_active_window()
        if window:
            window.close()
        else:
            app.quit()
        return GLib.SOURCE_CONTINUE

    app.connect("activate", activate)
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        GLib.unix_signal_add(GLib.PRIORITY_DEFAULT, sig, close)
    return app.run(sys.argv)


if __name__ == "__main__":
    sys.exit(main())
