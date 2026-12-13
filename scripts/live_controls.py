"""Small control strip for a sequential desktop SITL session."""

import sys
from pathlib import Path

import gi

gi.require_version("Gtk", "3.0")
from gi.repository import GLib, Gtk

out = Path(sys.argv[1])
window = Gtk.Window(title="EXPLAB live")
window.set_keep_above(True)
window.set_decorated(False)
window.set_position(Gtk.WindowPosition.CENTER)
box = Gtk.Box(spacing=10, margin=6)
label = Gtk.Label()
box.add(label)
window.add(box)
advance = Gtk.Button(label="Next planner")
stop = Gtk.Button(label="Stop all")
box.add(advance)
box.add(stop)


def request(button):
    if button == stop:
        (out / "stop").touch()
    if not (out / "current").exists():
        return
    folder = out / (out / "current").read_text().strip()
    if folder.is_dir():
        (folder / "stop").touch()


def poll():
    if (out / "done").exists():
        Gtk.main_quit()
        return False
    if (out / "current").exists():
        name = (out / "current").read_text().strip()
        log = out / (name + ".log")
        metrics = (
            [l.split("[")[0] for l in log.read_text().splitlines() if "%" in l]
            if log.exists()
            else []
        )
        label.set_text(
            "  " + name + "   " + (metrics[-1] if metrics else "Starting simulation…")
        )
        folder = out / name
        advance.set_sensitive(folder.is_dir() and not (folder / "stop").exists())
        if (out / "stop").exists() and folder.is_dir():
            (folder / "stop").touch()
    return True


advance.connect("clicked", request)
stop.connect("clicked", request)
window.connect("destroy", Gtk.main_quit)
GLib.timeout_add(500, poll)
window.show_all()
screen = window.get_screen()
window.move(screen.get_width() // 2 - 180, screen.get_height() - 65)
Gtk.main()
