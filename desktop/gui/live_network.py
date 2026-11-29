"""Display baseline ns-3 MAVLink traffic in the native desktop launcher."""

import math
import sys
import time
from collections import Counter, deque
from dataclasses import dataclass
from itertools import combinations, permutations

import cairo
from gi.repository import GdkPixbuf, GLib, Gtk
from launcher_runtime import ATTACKER_MESH, FIXED_MESH, MULTI_MESH


MISSION_ITEM = 39
NAV_WAYPOINT = 16
NAV_RETURN_TO_LAUNCH = 20
PACKET_STYLES = {
    (0, None): ("Heartbeat", (0.12, 0.46, 0.34)),
    (1, None): ("System status", (0.24, 0.39, 0.62)),
    (24, None): ("GPS", (0.70, 0.35, 0.12)),
    (MISSION_ITEM, NAV_WAYPOINT): ("Waypoint", (0.56, 0.28, 0.51)),
    (MISSION_ITEM, NAV_RETURN_TO_LAUNCH): ("RTL command", (0.67, 0.24, 0.20)),
    (11, None): ("Attack mode", (0.78, 0.10, 0.08)),
    (33, None): ("Spoofed position", (0.78, 0.10, 0.08)),
    (76, None): ("Attack command", (0.78, 0.10, 0.08)),
    (147, None): ("Spoofed battery", (0.78, 0.10, 0.08)),
}
PULSE_SECONDS = 0.70


@dataclass(frozen=True)
class Delivery:
    at: float
    sender: int
    receiver: int
    message: int
    size: int
    command: int | None

    @property
    def style(self):
        return PACKET_STYLES[self.message, self.command]


class MeshTrace:
    def __init__(self, count=3, attacker=False):
        self.drone_count = count
        self.attacker = attacker
        self.nodes = tuple(range(1, count + 1)) + ((4,) if attacker else ())
        self.reported = False
        self.finished = False
        self.skipped_events = 0
        self.sent = Counter()
        self.received = Counter()
        self.recent = deque(maxlen=6)
        self.pulses = deque(maxlen=80)
        # The attacker process can start before the ns-3 position publisher.
        # Keep a stable preview layout so its red node and transmissions are
        # visible immediately; real ns-3 positions replace this on arrival.
        self.positions = ({1: (0.0, 0.0), 2: (30.0, 0.0), 3: (15.0, 25.0), 4: (50.0, 20.0)}
                          if attacker else {})
        self.at = 0.0

    def update(self, events, now):
        changed = False
        batch = []
        for row in events:
            try:
                event, timestamp, *values = row.decode("ascii").split(",")
                at = float(timestamp)
                if not math.isfinite(at) or at < 0:
                    continue
                if event == "positions":
                    coords = list(map(float, values))
                    expected = 2 * self.drone_count + (2 if self.attacker else 0)
                    if len(coords) not in {2 * self.drone_count, expected} or not all(map(math.isfinite, coords)):
                        continue
                    self.positions = dict(zip(range(1, self.drone_count + 1), zip(coords[::2], coords[1::2])))
                    if self.attacker:
                        self.positions[4] = (100.0, 100.0)
                        if len(coords) == expected:
                            self.positions[4] = (coords[-2], coords[-1])
                elif event == "links":
                    if len(values) % 4:
                        continue
                    fields = list(map(int, values))
                    for sender, receiver, sent, received in zip(fields[::4], fields[1::4], fields[2::4], fields[3::4]):
                        if self.valid_link(sender, receiver) and min(sent, received) >= 0:
                            self.sent[sender, receiver], self.received[sender, receiver] = sent, received
                elif event == "totals":
                    finished, skipped, *counts = map(int, values)
                    expected = 2 * self.drone_count * (self.drone_count - 1)
                    if finished not in (0, 1) or skipped < 0 or (counts and len(counts) != expected):
                        continue
                    if counts and min(counts) < 0:
                        continue
                    # The ns-3 totals packet reports the three normal drone
                    # links.  The attacker has its own event stream and is
                    # intentionally not included in that aggregate.
                    total_nodes = range(1, self.drone_count + 1)
                    for link, sent, received in zip(permutations(total_nodes, 2), counts[::2], counts[1::2]):
                        self.sent[link], self.received[link] = sent, received
                    self.finished = bool(finished)
                    self.skipped_events = skipped
                elif event in {"tx", "rx"}:
                    if len(values) not in (4, 5):
                        continue
                    sender, receiver, message, size, *commands = map(int, values)
                    command = commands[0] if commands else (NAV_WAYPOINT if message == MISSION_ITEM else None)
                    if (message, command) not in PACKET_STYLES and (message, None) in PACKET_STYLES:
                        command = None
                    link = (sender, receiver)
                    if not self.valid_link(sender, receiver) or (message, command) not in PACKET_STYLES or size < 1:
                        continue
                    delivery = Delivery(at, sender, receiver, message, size, command)
                    if event == "tx":
                        self.sent[link] += 1
                    else:
                        self.received[link] += 1
                    # Show both directions in the live feed. This is
                    # especially important for attacker transmissions, which
                    # may not produce an immediate reply packet.
                    self.recent.appendleft(delivery)
                    batch.append(delivery)
                else:
                    continue
                self.at = max(self.at, at)
                self.reported = True
                changed = True
            except (UnicodeDecodeError, ValueError):
                continue
        for delivery in batch:
            if self.at - delivery.at < PULSE_SECONDS:
                self.pulses.append((now - (self.at - delivery.at), delivery))
        return changed

    def valid_link(self, sender, receiver):
        allowed = set(self.nodes)
        return sender != receiver and sender in allowed and receiver in allowed

    def is_attacker(self, node_id):
        return self.attacker and node_id == 4


def text_label(text, style=None):
    widget = Gtk.Label(label=text, xalign=0)
    if style:
        widget.get_style_context().add_class(style)
    return widget


class LiveNetwork(Gtk.Box):
    def __init__(self):
        super().__init__(spacing=15, orientation=Gtk.Orientation.VERTICAL, margin=26)
        self.run = None
        self.trace = MeshTrace()
        self.dirty = True
        self.had_pulses = False
        self.surface = None

        heading = Gtk.Box(spacing=12)
        heading.pack_start(text_label("Live network", "intro"), True, True, 0)
        self.clock = text_label("", "timestamp")
        heading.pack_end(self.clock, False, False, 0)
        self.pack_start(heading, False, False, 0)
        self.status = text_label("Start a simulation to see live MAVLink traffic.", "muted")
        self.status.set_line_wrap(True)
        self.status.set_max_width_chars(72)
        self.pack_start(self.status, False, False, 0)
        self.pack_start(self.build_metrics(), False, False, 0)

        columns = Gtk.Box(spacing=15)
        columns.pack_start(self.build_graph(), True, True, 0)
        columns.pack_start(self.build_traffic(), False, False, 0)
        self.pack_start(columns, True, True, 0)
        timer = GLib.timeout_add(50, self.animate)
        self.connect("destroy", lambda _: GLib.source_remove(timer))

    def build_metrics(self):
        row = Gtk.Box(spacing=12, homogeneous=True)
        self.metrics = []
        for title, tone in (
            ("Sent", ""), ("Received", "success-text"),
            ("Unconfirmed", "warning-text"), ("Delivery rate", ""),
        ):
            card = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=3)
            card.get_style_context().add_class("metric")
            caption = text_label(title, "muted")
            figure = text_label("—", "metric-value")
            if tone:
                figure.get_style_context().add_class(tone)
            card.pack_start(caption, False, False, 0)
            card.pack_start(figure, False, False, 0)
            row.pack_start(card, True, True, 0)
            self.metrics.append((caption, figure))
        self.metrics[2][0].set_tooltip_text(
            "Packets without an ns-3 receive event. During the run, some may still be in flight."
        )
        return row

    def build_graph(self):
        card = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=12)
        card.get_style_context().add_class("card")
        card.pack_start(text_label("Local positions", "section"), False, False, 0)

        self.canvas = Gtk.Overlay()
        self.canvas.set_size_request(350, 340)
        self.canvas.add(Gtk.DrawingArea())
        self.image = Gtk.Image()
        self.canvas.add_overlay(self.image)
        self.canvas.connect("size-allocate", self.resize_canvas)
        card.pack_start(self.canvas, True, True, 0)

        legend = Gtk.FlowBox(selection_mode=Gtk.SelectionMode.NONE, column_spacing=8, row_spacing=3,
                            min_children_per_line=1)
        self.legend_items = {}
        for message, (title, color) in PACKET_STYLES.items():
            item = text_label("")
            swatch = "#%02x%02x%02x" % tuple(round(channel * 255) for channel in color)
            item.set_markup(f'<span foreground="{swatch}">●</span> {title}')
            legend.add(item)
            item.show()
            child = item.get_parent()
            child.set_can_focus(False)
            child.set_no_show_all(True)
            self.legend_items[message] = child
        self.configure_legend(FIXED_MESH)
        card.pack_start(legend, False, False, 0)
        return card

    def configure_legend(self, topology):
        for (message, _), item in self.legend_items.items():
            visible = (message == MISSION_ITEM or topology == ATTACKER_MESH
                       or (topology == FIXED_MESH and message in (0, 1, 24)))
            item.set_visible(visible)

    def build_traffic(self):
        card = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=10)
        card.get_style_context().add_class("card")
        card.set_size_request(345, -1)
        card.pack_start(text_label("Link delivery", "section"), False, False, 0)
        self.sender_filter = Gtk.ComboBoxText()
        self.sender_filter.set_no_show_all(True)
        card.pack_start(self.sender_filter, False, False, 0)

        self.link_model = Gtk.ListStore(str, str, str, str)
        table = Gtk.TreeView(model=self.link_model, enable_search=False)
        table.get_selection().set_mode(Gtk.SelectionMode.NONE)
        for col, name in enumerate(("Link", "Sent", "Received", "Unconfirmed")):
            renderer = Gtk.CellRendererText(xalign=float(col > 0), ypad=4)
            if col == 3:
                renderer.set_property("foreground", "#914321")
            column = Gtk.TreeViewColumn(name, renderer, text=col)
            column.set_expand(True)
            table.append_column(column)
            if col == 3:
                self.gap_heading = column

        scroller = Gtk.ScrolledWindow()
        scroller.set_policy(Gtk.PolicyType.NEVER, Gtk.PolicyType.AUTOMATIC)
        scroller.set_min_content_height(175)
        scroller.add(table)
        card.pack_start(scroller, True, True, 0)
        self.counts = {}
        card.pack_start(Gtk.Separator(), False, False, 0)

        card.pack_start(text_label("Latest traffic", "section"), False, False, 0)
        self.deliveries = Gtk.Label(label="Waiting for packets", xalign=0, yalign=0, selectable=True)
        self.deliveries.get_style_context().add_class("packet-list")
        card.pack_start(self.deliveries, False, False, 0)
        self.sender_filter.connect("changed", self.populate_links)
        self.configure_links()
        return card

    def configure_links(self):
        self.sender_filter.remove_all()
        for sid in self.trace.nodes:
            self.sender_filter.append(str(sid), "From attacker" if self.trace.is_attacker(sid) else f"From drone {sid}")
        self.sender_filter.set_active_id("1")
        self.sender_filter.set_visible(len(self.trace.nodes) > 3)

    def populate_links(self, _):
        sender = self.sender_filter.get_active_id()
        if sender is None:
            return
        self.link_model.clear()
        self.counts.clear()
        links = permutations(self.trace.nodes, 2)
        if len(self.trace.nodes) > 3:
            links = ((int(sender), receiver) for receiver in self.trace.nodes if receiver != int(sender))
        for source, destination in links:
            self.counts[source, destination] = self.link_model.append((f"{source} → {destination}", "0", "0", "0"))
        self.refresh_traffic()

    def update(self, run):
        changed = run is not self.run
        if changed:
            self.run = run
            self.trace = MeshTrace(run.count, run.topology == ATTACKER_MESH)
            self.configure_links()
            self.configure_legend(run.topology)
        if self.trace.update(run.read_network_events(), time.monotonic()):
            changed = True
        if changed:
            self.refresh_traffic()
            self.dirty = True
        if run.phase == "Starting" and run.startup_deadline is not None:
            status = f"{run.airborne_count}/{run.count} airborne. {run.takeoff_detail}"
        elif run.network_started is None:
            status = run.message
        elif self.trace.reported:
            status = f"Direct ns-3 stream · {run.states['ns-3']}"
            if run.topology == MULTI_MESH and run.phase == "Running" and self.trace.at < 20:
                status += " · First waypoint round at 20 s"
            if self.trace.skipped_events:
                status += f" · {self.trace.skipped_events:,} viewer events skipped"
        elif not run.active or time.monotonic() - run.network_started > 3:
            status = "Direct stream unavailable. Check the ns-3 terminal and the baseline build."
        else:
            status = "Connecting to the ns-3 trace stream…"
        if status != self.status.get_text():
            self.status.set_text(status)

    def refresh_traffic(self):
        total_sent = sum(self.trace.sent.values())
        total_received = sum(self.trace.received.values())
        total_gap = sum(max(0, count - self.trace.received[link]) for link, count in self.trace.sent.items())
        for link, row in self.counts.items():
            difference = max(0, self.trace.sent[link] - self.trace.received[link])
            values = [f"{count:,}" for count in (self.trace.sent[link], self.trace.received[link], difference)]
            if list(self.link_model[row])[1:] != values:
                self.link_model.set(row, [1, 2, 3], values)
        gap_title = "Undelivered" if self.trace.finished else "Unconfirmed"
        self.metrics[2][0].set_text(gap_title)
        self.gap_heading.set_title(gap_title)
        figures = (f"{total_sent:,}", f"{total_received:,}", f"{total_gap:,}",
                   f"{total_received / total_sent:.1%}" if total_sent else "—")
        for (_, figure), value in zip(self.metrics, figures):
            figure.set_text(value if self.trace.reported else "—")
        lines = [
            f"{packet.at:6.2f}s  {packet.sender} → {packet.receiver}  "
            f"{packet.style[0]}  {packet.size} B"
            for packet in self.trace.recent
        ]
        self.deliveries.set_text("\n".join(lines) or "Waiting for packets")
        self.clock.set_text(f"ns-3  ·  {self.trace.at:.1f} s" if self.trace.reported else "")

    def resize_canvas(self, _, allocation):
        if self.surface is None or (
            self.surface.get_width(), self.surface.get_height()
        ) != (allocation.width, allocation.height):
            self.dirty = True

    def animate(self):
        if not self.get_mapped():
            return GLib.SOURCE_CONTINUE
        now = time.monotonic()
        pulses = [(start, packet) for start, packet in self.trace.pulses if now - start < PULSE_SECONDS]
        if self.dirty or pulses or self.had_pulses:
            self.draw_positions(now, pulses)
            self.dirty = False
        self.had_pulses = bool(pulses)
        return GLib.SOURCE_CONTINUE

    def drone_points(self, width, height):
        positions = self.trace.positions
        if not positions:
            return {}, {}, None

        east, north = zip(*positions.values())
        mid_east, mid_north = (min(east) + max(east)) / 2, (min(north) + max(north)) / 2
        scale = min((width - 172) / max(50, max(east) - min(east)),
                    (height - 172) / max(50, max(north) - min(north)))
        anchors = {sid: (width / 2 + (e - mid_east) * scale, height / 2 - (n - mid_north) * scale)
                   for sid, (e, n) in positions.items()}
        groups = []
        _, spacing = self.marker_size(width, height)
        for sid, point in anchors.items():
            group = next((members for members in groups if math.dist(point, anchors[members[0]]) < spacing), None)
            if group is None:
                groups.append([sid])
            else:
                group.append(sid)

        points = anchors.copy()
        displaced = {}
        for group in groups:
            if len(group) == 1:
                continue
            columns = math.ceil(math.sqrt(len(group) * width / height))
            rows = math.ceil(len(group) / columns)
            step = min(spacing, (width - 80) / max(1, columns - 1), (height - 100) / max(1, rows - 1))
            box_width = (min(columns, len(group)) - 1) * step
            box_height = (rows - 1) * step
            center_x = sum(anchors[sid][0] for sid in group) / len(group)
            center_y = sum(anchors[sid][1] for sid in group) / len(group)
            left = min(max(center_x - box_width / 2, 39), width - 39 - box_width)
            top = min(max(center_y - box_height / 2, 30), height - 60 - box_height)
            for index, sid in enumerate(group):
                points[sid] = left + (index % columns) * step, top + (index // columns) * step
                displaced[sid] = anchors[sid]
        return points, displaced, scale

    def marker_size(self, width, height):
        scale = min(1.0, math.sqrt(width * height / (4600 * len(self.trace.nodes))))
        return scale, 65 * scale

    @staticmethod
    def line(ctx, first, last, color, width):
        ctx.set_source_rgba(*color)
        ctx.set_line_width(width)
        ctx.move_to(*first)
        ctx.line_to(*last)
        ctx.stroke()

    @staticmethod
    def canvas_text(ctx, x, y, text, size, color, centered=False):
        ctx.set_font_size(size)
        ctx.set_source_rgb(*color)
        if centered:
            x -= ctx.text_extents(text).x_advance / 2
        ctx.move_to(x, y)
        ctx.show_text(text)

    @staticmethod
    def draw_drone(ctx, x, y, leader, scale=1):
        ctx.save()
        ctx.translate(x, y)
        ctx.scale(scale, scale)
        outline = (0.62, 0.27, 0.15) if leader else (0.20, 0.18, 0.15)
        fill = (1.00, 0.96, 0.90) if leader else (1.00, 0.99, 0.96)
        ctx.set_line_width(2.4)
        ctx.set_line_cap(cairo.LINE_CAP_ROUND)
        ctx.set_line_join(cairo.LINE_JOIN_ROUND)
        ctx.set_source_rgb(*outline)

        # Two rotor silhouettes, with landing struts and a small payload below the body.
        ctx.new_path()
        for side in (-1, 1):
            hub = side * 19
            ctx.move_to(hub - 8, -16)
            ctx.line_to(hub + 8, -16)
            ctx.move_to(hub, -18)
            ctx.line_to(hub, -11)
            ctx.curve_to(hub + side * 3, -11, hub + side * 3, -9, hub + side * 4, -7)
            ctx.move_to(side * 11, 0)
            ctx.curve_to(side * 17, 5, side * 19, 11, side * 19, 16)
            ctx.line_to(side * 16, 16)
            ctx.curve_to(side * 15, 11, side * 14, 8, side * 9, 4)
        ctx.stroke()

        ctx.move_to(-9, -8)
        ctx.curve_to(-6, -14, 6, -14, 9, -8)
        ctx.stroke()
        ctx.move_to(-22, -8)
        ctx.line_to(22, -8)
        ctx.curve_to(26, -8, 26, -4, 22, -4)
        ctx.line_to(13, -2)
        ctx.curve_to(7, -1, 8, 5, 4, 5)
        ctx.line_to(-4, 5)
        ctx.curve_to(-8, 5, -7, -1, -13, -2)
        ctx.line_to(-22, -4)
        ctx.curve_to(-26, -4, -26, -8, -22, -8)
        ctx.close_path()
        ctx.set_source_rgb(*fill)
        ctx.fill_preserve()
        ctx.set_source_rgb(*outline)
        ctx.stroke()

        ctx.move_to(-3, 5)
        ctx.line_to(-4, 8)
        ctx.move_to(3, 5)
        ctx.line_to(4, 8)
        ctx.stroke()
        ctx.rectangle(-7, 8, 14, 11)
        ctx.set_source_rgb(*fill)
        ctx.fill_preserve()
        ctx.set_source_rgb(*outline)
        ctx.stroke()
        ctx.move_to(-2, 8)
        ctx.line_to(-2, 12)
        ctx.line_to(0, 11)
        ctx.line_to(2, 12)
        ctx.line_to(2, 8)
        ctx.stroke()
        ctx.restore()

    @staticmethod
    def draw_attacker(ctx, x, y, scale=1):
        ctx.save()
        ctx.translate(x, y)
        ctx.scale(scale, scale)
        ctx.set_line_width(2.4)
        ctx.set_line_join(cairo.LINE_JOIN_ROUND)
        ctx.set_source_rgb(0.48, 0.08, 0.07)
        ctx.move_to(0, -25)
        ctx.line_to(22, -5)
        ctx.line_to(16, 22)
        ctx.line_to(-16, 22)
        ctx.line_to(-22, -5)
        ctx.close_path()
        ctx.fill_preserve()
        ctx.set_source_rgb(0.96, 0.83, 0.74)
        ctx.stroke()
        ctx.set_source_rgb(0.98, 0.94, 0.88)
        ctx.arc(-7, -4, 4, 0, math.tau)
        ctx.arc(7, -4, 4, 0, math.tau)
        ctx.fill()
        ctx.restore()

    def draw_positions(self, now, pulses):
        width, height = self.canvas.get_allocated_width(), self.canvas.get_allocated_height()
        if width < 200 or height < 200:
            return
        if self.surface is None or (self.surface.get_width(), self.surface.get_height()) != (width, height):
            self.surface = cairo.ImageSurface(cairo.FORMAT_RGB24, width, height)
        ctx = cairo.Context(self.surface)
        ctx.set_source_rgb(0.963, 0.946, 0.914)
        ctx.paint()
        ctx.select_font_face("sans-serif")
        points, anchors, scale = self.drone_points(width, height)
        marker_scale, _ = self.marker_size(width, height)

        grid = (0.43, 0.38, 0.28, 0.15)
        for x in range(24, width, 24):
            self.line(ctx, (x, 0), (x, height), grid, 1)
        for y in range(24, height, 24):
            self.line(ctx, (0, y), (width, y), grid, 1)
        if not points:
            self.canvas_text(ctx, width / 2, height / 2, "Waiting for local positions",
                             14, (0.30, 0.25, 0.20), centered=True)
        for sid, anchor in anchors.items():
            self.line(ctx, points[sid], anchor, (0.39, 0.35, 0.28, 0.55), 1)
        ctx.set_dash([5, 6])
        visible_links = combinations(points, 2)
        if len(self.trace.nodes) > 3:
            visible_links = {tuple(sorted(link)) for link, sent in self.trace.sent.items() if sent}
        for a, b in visible_links:
            if a not in points or b not in points:
                continue
            delivered = self.trace.received[a, b] or self.trace.received[b, a]
            self.line(ctx, points[a], points[b], (0.40, 0.34, 0.25, 0.48 if delivered else 0.25), 1.4)
        ctx.set_dash([])

        for start, packet in pulses:
            if packet.sender not in points or packet.receiver not in points:
                continue
            a, b = points[packet.sender], points[packet.receiver]
            dx, dy = b[0] - a[0], b[1] - a[1]
            length = max(math.hypot(dx, dy), 1)
            ux, uy = dx / length, dy / length
            begin = min(length * 0.2, 28 * marker_scale)
            distance = begin + (length - 2 * begin) * max(0, (now - start) / PULSE_SECONDS)
            x, y = a[0] + ux * distance - 6 * uy, a[1] + uy * distance + 6 * ux
            color = packet.style[1]
            self.line(ctx, (x - 12 * ux, y - 12 * uy), (x, y), (*color, 0.55), 2)
            ctx.set_source_rgb(*color)
            ctx.arc(x, y, 3.8, 0, math.tau)
            ctx.fill()

        for sid, (x, y) in points.items():
            if self.trace.is_attacker(sid):
                role = "Attacker"
                self.draw_attacker(ctx, x, y, marker_scale)
            else:
                role = "Leader" if sid == 1 else "Follower"
                self.draw_drone(ctx, x, y, sid == 1, marker_scale)
            text = f"{sid} · {role}" if marker_scale >= 0.75 else str(sid)
            self.canvas_text(ctx, x, y + 35 * marker_scale, text, max(8, 11 * marker_scale),
                             (0.30, 0.25, 0.20), centered=True)

        if scale is not None:
            color = (0.42, 0.35, 0.26)
            self.line(ctx, (16, height - 27), (16 + 10 * scale, height - 27), (*color, 0.8), 2)
            self.canvas_text(ctx, 16, height - 12, "10 m", 11, color)
            origin = (width - 43, height - 16)
            self.line(ctx, origin, (origin[0] + 18, origin[1]), (*color, 0.8), 1.4)
            self.line(ctx, origin, (origin[0], origin[1] - 18), (*color, 0.8), 1.4)
            self.canvas_text(ctx, origin[0] + 23, origin[1] + 4, "E", 11, color)
            self.canvas_text(ctx, origin[0] - 4, origin[1] - 23, "N", 11, color)

        # Upload an RGB pixbuf without a Gtk/Cairo bridge or PNG compression.
        pixels = self.surface.get_data()
        rgb = bytearray(width * height * 3)
        order = (2, 1, 0) if sys.byteorder == "little" else (1, 2, 3)
        for target, channel in enumerate(order):
            rgb[target::3] = pixels[channel::4]
        pixbuf = GdkPixbuf.Pixbuf.new_from_bytes(GLib.Bytes.new(bytes(rgb)), GdkPixbuf.Colorspace.RGB,
                                                False, 8, width, height, width * 3)
        self.image.set_from_pixbuf(pixbuf)
