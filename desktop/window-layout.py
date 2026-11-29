"""Place the desktop bundle's main windows through the X11 window manager."""

import ctypes as C
import socket
import sys
from pathlib import Path

import gi

gi.require_version("Gdk", "3.0")
from gi.repository import Gdk, GLib


class ClientMessage(C.Structure):
    _fields_ = [
        ("type", C.c_int), ("serial", C.c_ulong), ("send_event", C.c_int),
        ("display", C.c_void_p), ("window", C.c_ulong), ("message_type", C.c_ulong),
        ("format", C.c_int), ("data", C.c_long * 5),
    ]


class XEvent(C.Union):
    _fields_ = [("client", ClientMessage), ("padding", C.c_long * 24)]


class X11:
    def __init__(self):
        library = C.CDLL("libX11.so.6")
        pointer, word, integer = C.c_void_p, C.c_ulong, C.c_int
        error_handler = C.CFUNCTYPE(integer, pointer, pointer)
        functions = (
            ("XOpenDisplay", pointer, C.c_char_p),
            ("XDefaultRootWindow", word, pointer),
            ("XInternAtom", word, pointer, C.c_char_p, integer),
            ("XGetWindowProperty", integer, pointer, word, word, C.c_long, C.c_long, integer,
             word, C.POINTER(word), C.POINTER(integer), C.POINTER(word), C.POINTER(word),
             C.POINTER(pointer)),
            ("XFree", integer, pointer),
            ("XSendEvent", integer, pointer, word, integer, C.c_long, C.POINTER(XEvent)),
            ("XFlush", integer, pointer),
            ("XSetErrorHandler", error_handler, error_handler),
        )
        for name, result, *arguments in functions:
            function = getattr(library, name)
            function.restype, function.argtypes = result, arguments
        self.library = library
        self.display = library.XOpenDisplay(None)
        if not self.display:
            raise RuntimeError("could not connect to the X11 display")
        self.root = library.XDefaultRootWindow(self.display)
        self.atoms = {}

        # A window can close between reading the client list and inspecting it.
        @error_handler
        def handle_error(display, event):
            if display == self.display:
                return 0
            return previous_handler(display, event)

        previous_handler = library.XSetErrorHandler(handle_error)
        self.handle_error = handle_error

    def atom(self, name):
        if name not in self.atoms:
            self.atoms[name] = self.library.XInternAtom(self.display, name.encode(), 0)
        return self.atoms[name]

    def property(self, window, name):
        actual_type, fmt = C.c_ulong(), C.c_int()
        count, remaining, data = C.c_ulong(), C.c_ulong(), C.c_void_p()
        self.library.XGetWindowProperty(
            self.display, window, self.atom(name), 0, 8192, 0, 0,
            C.byref(actual_type), C.byref(fmt), C.byref(count), C.byref(remaining), C.byref(data),
        )
        if not data:
            return ()
        try:
            if fmt.value == 32:
                return tuple(C.cast(data, C.POINTER(C.c_ulong))[:count.value])
            if fmt.value == 8:
                return C.string_at(data, count.value)
            return ()
        finally:
            self.library.XFree(data)

    def send(self, window, name, *data):
        event = XEvent()
        event.client = ClientMessage(
            33, 0, 1, self.display, window, self.atom(name), 32, (C.c_long * 5)(*data),
        )
        mask = (1 << 19) | (1 << 20)  # SubstructureNotifyMask | SubstructureRedirectMask
        self.library.XSendEvent(self.display, self.root, 0, mask, C.byref(event))
        self.library.XFlush(self.display)


def application(x11, window, hostname):
    window_types = x11.property(window, "_NET_WM_WINDOW_TYPE")
    if window_types and window_types[0] != x11.atom("_NET_WM_WINDOW_TYPE_NORMAL"):
        return None
    if x11.property(window, "WM_TRANSIENT_FOR"):
        return None
    pids = x11.property(window, "_NET_WM_PID")
    if not pids:
        return None
    machine = x11.property(window, "WM_CLIENT_MACHINE")
    if machine and machine not in (hostname, hostname + b"\0"):
        return None
    try:
        argv = Path(f"/proc/{pids[0]}/cmdline").read_bytes().split(b"\0")
    except OSError:
        return None
    if len(argv) > 1 and argv[1].rsplit(b"/", 1)[-1] == b"uavlnq_gui.py":
        return "right"
    if argv[0].rsplit(b"/", 1)[-1].lower() == b"qgroundcontrol":
        return "left"
    return None


def frame_extents(x11, window):
    extents = x11.property(window, "_NET_FRAME_EXTENTS")
    return extents if len(extents) == 4 else (0, 0, 0, 0)


def minimum_frame_width(x11, window):
    hints = x11.property(window, "WM_NORMAL_HINTS")
    if len(hints) < 7 or not hints[0] & (1 << 4):  # PMinSize
        return 0
    left, right, _, _ = frame_extents(x11, window)
    return hints[5] + left + right


def arrange():
    display = Gdk.Display.get_default()
    if display is None:
        raise RuntimeError("could not connect to the desktop display")
    x11 = X11()
    supported = x11.property(x11.root, "_NET_SUPPORTED")
    if x11.atom("_NET_MOVERESIZE_WINDOW") not in supported:
        raise RuntimeError("the window manager does not support X11 window placement")

    hostname = socket.gethostname().encode()
    _, pointer_x, pointer_y = display.get_default_seat().get_pointer().get_position()
    placed = {
        window for window in x11.property(x11.root, "_NET_CLIENT_LIST")
        if x11.property(window, "WM_CLIENT_MACHINE") not in (hostname, hostname + b"\0")
    }
    pending = {}
    right_minimum = 0
    maximized = (x11.atom("_NET_WM_STATE_MAXIMIZED_VERT"), x11.atom("_NET_WM_STATE_MAXIMIZED_HORZ"))
    fullscreen = x11.atom("_NET_WM_STATE_FULLSCREEN")

    def finish_qgroundcontrol_placement(window, geometry):
        if window in placed and not set(x11.property(window, "_NET_WM_STATE")).intersection(
            (*maximized, fullscreen)
        ):
            x11.send(window, "_NET_MOVERESIZE_WINDOW", *geometry)
        return GLib.SOURCE_REMOVE

    def place_new_windows():
        nonlocal right_minimum
        windows = set(x11.property(x11.root, "_NET_CLIENT_LIST"))
        placed.intersection_update(windows)
        for window in pending.keys() - windows:
            del pending[window]
        for window in windows - placed:
            side = application(x11, window, hostname)
            if not side:
                continue

            # Give the window manager time to restore remembered maximized windows.
            states = x11.property(window, "_NET_WM_STATE")
            if pending.get(window, 0) < 3 and any(state in states for state in (*maximized, fullscreen)):
                if fullscreen in states:
                    x11.send(window, "_NET_WM_STATE", 0, fullscreen, 0, 2)
                if any(state in states for state in maximized):
                    x11.send(window, "_NET_WM_STATE", 0, *maximized, 2)
                pending[window] = pending.get(window, 0) + 1
                continue

            monitor = display.get_monitor_at_point(pointer_x, pointer_y)
            area = monitor.get_workarea()
            if side == "right":
                right_minimum = minimum_frame_width(x11, window)
            right_width = min(max(area.width // 2, right_minimum), area.width - 1)
            left_width = area.width - right_width
            x, width = (area.x, left_width) if side == "left" else (area.x + left_width, right_width)
            left, right, top, bottom = frame_extents(x11, window)
            # NorthWest gravity, x/y/width/height supplied, pager source.
            flags = 1 | (0xF << 8) | (2 << 12)
            geometry = (
                flags, x, area.y, max(1, width - left - right), max(1, area.height - top - bottom),
            )
            x11.send(window, "_NET_MOVERESIZE_WINDOW", *geometry)
            if side == "left":
                # QGroundControl can restore its saved size just after mapping.
                GLib.timeout_add(650, finish_qgroundcontrol_placement, window, geometry)
            pending.pop(window, None)
            placed.add(window)
        return GLib.SOURCE_CONTINUE

    GLib.timeout_add(150, place_new_windows)
    GLib.MainLoop().run()


if __name__ == "__main__":
    try:
        arrange()
    except (OSError, RuntimeError) as error:
        print(f"UAVLnQ window layout: {error}", file=sys.stderr)
