"""GTK view of archived run and per-drone outcomes."""

from concurrent.futures import ThreadPoolExecutor

from gi.repository import Gio, GLib, Gtk, Pango

from compact_mission import COMPACT_MISSION, ORIGINAL_MISSION
from launcher_runtime import ATTACKER_MESH, FIXED_MESH, MULTI_MESH
from live_network import text_label
from run_report import load_report, saved_runs


TOPOLOGY_NAMES = {
    FIXED_MESH: "3-drone mesh",
    MULTI_MESH: "Multi-drone mesh",
    ATTACKER_MESH: "3-drone mesh + attacker",
}
MISSION_NAMES = {COMPACT_MISSION: "Compact formation", ORIGINAL_MISSION: "Original routes"}
DASH = "—"
SELECT_DRONE = "Select a drone to see its recorded RTL timestamps."


class ResultsView(Gtk.Box):
    def __init__(self, root):
        super().__init__(orientation=Gtk.Orientation.VERTICAL, spacing=15, margin=26)
        self.root = root
        self.runs = {}
        self.report = None
        self.active_run = None
        self.loader = ThreadPoolExecutor(max_workers=1, thread_name_prefix="uavlnq-results")
        self.pending = None
        self.connect("destroy", self.close)

        heading = Gtk.Box(spacing=12)
        heading.pack_start(text_label("Run results", "intro"), True, True, 0)
        refresh = Gtk.Button(label="Refresh", valign=Gtk.Align.CENTER)
        refresh.set_tooltip_text("Reload the saved run list and the selected run")
        refresh.connect("clicked", lambda _: self.refresh_history(self.active_run))
        heading.pack_end(refresh, False, False, 0)
        self.pack_start(heading, False, False, 0)

        picker = Gtk.Box(spacing=8)
        title = text_label("Saved run", "field")
        picker.pack_start(title, False, False, 0)
        self.selector = Gtk.ComboBoxText(hexpand=True)
        title.set_mnemonic_widget(self.selector)
        for renderer in self.selector.get_cells():
            renderer.set_property("ellipsize", Pango.EllipsizeMode.END)
        self.selection_signal = self.selector.connect("changed", self.load_selected)
        picker.pack_start(self.selector, True, True, 0)
        self.open_captures = Gtk.Button(label="Open captures", sensitive=False)
        self.open_captures.connect("clicked", lambda _: self.open_directory(captures=True))
        picker.pack_start(self.open_captures, False, False, 0)
        self.open_logs = Gtk.Button(label="Open logs", sensitive=False)
        self.open_logs.connect("clicked", lambda _: self.open_directory(captures=False))
        picker.pack_start(self.open_logs, False, False, 0)
        self.pack_start(picker, False, False, 0)

        status_row = Gtk.Box(spacing=10)
        self.trace_status = text_label("No run selected", "state")
        status_row.pack_start(self.trace_status, False, False, 0)
        self.metadata = text_label("", "muted")
        self.metadata.set_line_wrap(True)
        self.metadata.set_max_width_chars(70)
        status_row.pack_start(self.metadata, True, True, 0)
        self.pack_start(status_row, False, False, 0)

        self.archived_effects = text_label("", "muted")
        self.archived_effects.set_line_wrap(True)
        self.archived_effects.set_max_width_chars(72)
        self.archived_effects.set_no_show_all(True)
        self.pack_start(self.archived_effects, False, False, 0)

        metrics = Gtk.Box(spacing=10, homogeneous=True)
        self.figures = []
        for name in ("Drones airborne", "Leader RTL attempts", "Followers with RTL RX", "Followers in RTL mode"):
            card = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=3)
            card.get_style_context().add_class("metric")
            caption = text_label(name, "muted")
            caption.set_line_wrap(True)
            caption.set_max_width_chars(24)
            figure = text_label(DASH, "metric-value")
            card.pack_start(caption, False, False, 0)
            card.pack_start(figure, False, False, 0)
            metrics.pack_start(card, True, True, 0)
            self.figures.append(figure)
        self.pack_start(metrics, False, False, 0)
        self.pack_start(self.outcomes_panel(), True, True, 0)

    def outcomes_panel(self):
        card = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=8)
        card.get_style_context().add_class("card")
        toolbar = Gtk.Box(spacing=8)
        toolbar.pack_start(text_label("Per-drone outcomes", "section"), True, True, 0)
        self.missed_only = Gtk.CheckButton(label="Only missing RTL receipts", sensitive=False)
        self.missed_only.set_tooltip_text("Show followers with a recorded RTL attempt and no recorded ns-3 receipt")
        self.missed_only.connect("toggled", lambda _: self.render_drones())
        toolbar.pack_end(self.missed_only, False, False, 0)
        card.pack_start(toolbar, False, False, 0)

        self.rows = Gtk.ListStore(int, str, str, str, str, str, str, str)
        table = Gtk.TreeView(model=self.rows, enable_search=False)
        table.get_style_context().add_class("result-table")
        table.set_grid_lines(Gtk.TreeViewGridLines.HORIZONTAL)
        for col, name in enumerate(("Drone", "Waypoints RX/TX", "RTL attempts", "ns-3 RTL RX",
                                    "Controller RX", "RTL mode", "Land complete"), 1):
            renderer = Gtk.CellRendererText(xpad=6, ypad=5)
            table.append_column(Gtk.TreeViewColumn(name, renderer, text=col))
        table.get_selection().connect("changed", self.show_drone)
        scroll = Gtk.ScrolledWindow(min_content_height=175)
        scroll.add(table)
        card.pack_start(scroll, True, True, 0)
        self.table_note = text_label("", "muted")
        self.table_note.set_line_wrap(True)
        self.table_note.set_max_width_chars(68)
        card.pack_start(self.table_note, False, False, 0)
        self.detail = text_label(SELECT_DRONE, "packet-list")
        self.detail.set_line_wrap(True)
        self.detail.set_max_width_chars(72)
        self.detail.set_selectable(True)
        card.pack_start(self.detail, False, False, 0)
        return card

    @property
    def selected_run(self):
        return self.runs.get(self.selector.get_active_id())

    def refresh_history(self, active_run=None):
        self.active_run = active_run
        previous = self.selector.get_active_id()
        paths = saved_runs(self.root)
        self.runs = {f"{path.parent.name}/{path.name}": path for path in paths}
        self.selector.handler_block(self.selection_signal)
        try:
            self.selector.remove_all()
            for key, path in self.runs.items():
                topology = TOPOLOGY_NAMES.get(path.parent.name, path.parent.name)
                self.selector.append(key, f"{path.name}  ·  {topology}")
            if previous in self.runs:
                self.selector.set_active_id(previous)
            elif self.runs:
                self.selector.set_active(0)
        finally:
            self.selector.handler_unblock(self.selection_signal)
        self.load_selected()

    def captures_dir(self, run):
        return self.root / "results" / run.parent.name / run.name

    def load_selected(self, *_):
        if self.pending:
            self.pending.cancel()
        self.pending = None
        self.report = None
        self.render_drones()
        self.archived_effects.hide()
        for figure in self.figures:
            figure.set_text(DASH)
        path = self.selected_run
        self.open_captures.set_sensitive(path is not None and self.captures_dir(path).is_dir())
        self.open_logs.set_sensitive(path is not None and (path / "process-logs").is_dir())
        self.missed_only.set_sensitive(False)
        if path is None:
            self.set_status("No saved runs", "Runs will appear here after a simulation is started.")
            return
        self.set_status("Loading", "Reading the network trace, controller log, and flight CSVs…", "pending")
        self.pending = self.loader.submit(load_report, path, self.captures_dir(path))
        self.pending.add_done_callback(lambda future: GLib.idle_add(self.show_report, future))

    def set_status(self, status, message, style=None):
        self.trace_status.set_text(status)
        context = self.trace_status.get_style_context()
        for name in ("live", "pending", "bad"):
            context.remove_class(name)
        if style:
            context.add_class(style)
        self.metadata.set_text(message)

    def show_report(self, future):
        if future is not self.pending:
            return GLib.SOURCE_REMOVE
        self.pending = None
        try:
            self.report = report = future.result()
        except (OSError, ValueError) as error:
            self.set_status("Run unavailable", str(error), "bad")
            return GLib.SOURCE_REMOVE

        topology = self.selected_run.parent.name
        fields = [TOPOLOGY_NAMES.get(topology, topology), f"{len(report.drones)} drones"]
        if report.mission in MISSION_NAMES:
            fields.append(MISSION_NAMES[report.mission])
        if report.trace_time is not None:
            elapsed = f"{report.trace_time:.1f}"
            if report.duration is not None:
                elapsed += f" / {report.duration}"
            fields.append(f"{elapsed} s of ns-3 trace")
        if report.viewer_skipped:
            fields.append(f"{report.viewer_skipped:,} live viewer events skipped")
        if self.selected_run == self.active_run:
            status, style = "Live snapshot", "pending"
        elif report.trace_time is None:
            status, style = "No network trace", None
        elif report.trace_complete:
            status, style = "Trace complete", "live"
        else:
            status, style = "Trace incomplete", "pending"
        self.set_status(status, "  ·  ".join(fields), style)

        if report.archived_effects:
            groups = "\n".join(f"{group}  ·  {', '.join(labels)}" for group, labels in report.archived_effects)
            self.archived_effects.set_text(f"Archived scenario settings (expected effects)\n{groups}")
            self.archived_effects.show()

        followers = report.followers
        figures = (
            f"{sum(drone.airborne for drone in report.drones)} / {len(report.drones)}" if report.controller_log else DASH,
            f"{sum(drone.rtl_attempts for drone in followers):,}" if report.trace_time is not None else DASH,
            f"{sum(drone.first_rtl_receive is not None for drone in followers)} / {len(followers)}"
            if followers and report.trace_time is not None else DASH,
            f"{sum(drone.first_rtl_sample is not None for drone in followers)} / {len(followers)}"
            if any(drone.flight_samples for drone in followers) else DASH,
        )
        for figure, value in zip(self.figures, figures):
            figure.set_text(value)
        self.missed_only.set_sensitive(report.trace_time is not None)
        self.render_drones()
        return GLib.SOURCE_REMOVE

    @staticmethod
    def observed(available, seen):
        return ("Seen" if seen else "Unseen") if available else DASH

    def render_drones(self):
        self.rows.clear()
        self.detail.set_text(SELECT_DRONE)
        if self.report is None:
            self.table_note.set_text("")
            return
        report = self.report
        filter_missing = self.missed_only.get_active() and report.trace_time is not None
        for drone in report.drones:
            if filter_missing and (not drone.rtl_attempts or drone.first_rtl_receive is not None):
                continue
            follower = drone.drone_id != 1
            network = follower and report.trace_time is not None
            self.rows.append((
                drone.drone_id, f"{drone.drone_id:02d} · {'Follower' if follower else 'Leader'}",
                f"{drone.waypoint_received} / {drone.waypoint_sent}" if network else DASH,
                str(drone.rtl_attempts) if network else DASH,
                self.observed(network, drone.first_rtl_receive is not None),
                self.observed(report.controller_log and follower, drone.controller_received),
                self.observed(drone.flight_samples, drone.first_rtl_sample is not None),
                self.observed(report.controller_log, drone.land_completed),
            ))
        note = "Unseen means no matching record. A dash indicates missing data or an inapplicable field."
        if not len(self.rows):
            note = "No attempted followers are missing an RTL receipt in this trace."
        self.table_note.set_text(note)

    def show_drone(self, selection):
        model, row = selection.get_selected()
        if row is None or self.report is None:
            self.detail.set_text(SELECT_DRONE)
            return
        drone = next(item for item in self.report.drones if item.drone_id == model[row][0])
        sent = f"{drone.first_rtl_send:.3f} s" if drone.first_rtl_send is not None else DASH
        received = f"{drone.first_rtl_receive:.3f} s" if drone.first_rtl_receive is not None else DASH
        self.detail.set_text(f"Drone {drone.drone_id:02d}  ·  First RTL send {sent}  ·  First RTL receipt {received}  (ns-3 clock)"
                             f"\nFirst sample in RTL  {drone.first_rtl_sample or DASH}  (flight CSV clock)")

    def open_directory(self, *, captures):
        run = self.selected_run
        if run is None:
            return
        path = self.captures_dir(run) if captures else run / "process-logs"
        try:
            Gio.AppInfo.launch_default_for_uri(path.as_uri(), None)
        except GLib.Error:
            self.detail.set_text(str(path))

    def close(self, *_):
        self.pending = None
        self.loader.shutdown(wait=False, cancel_futures=True)
