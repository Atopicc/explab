#!/usr/bin/python3
"""Open a generated office replay in a native GTK window on Ubuntu."""

import argparse
from pathlib import Path

import gi

gi.require_version("WebKit2", "4.1")
gi.require_version("Gtk", "3.0")
from gi.repository import Gtk, WebKit2

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("root", nargs="?", type=Path, default=Path("runs/jazzy-comparison"))
root = parser.parse_args().root
page = root / "replay.html"
if not page.is_file():
    parser.error(
        f"Generate the replay with .cpu/bin/python -m examples.office_replay {root}"
    )

window = Gtk.Window(title="EXPLAB · Willow Garage replay")
view = WebKit2.WebView()
window.add(view)
window.connect("destroy", Gtk.main_quit)
view.load_uri(page.resolve().as_uri())
window.maximize()
window.show_all()
window.present()
Gtk.main()
