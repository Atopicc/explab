import time

from Xlib import X, display

d = display.Display()
screen = d.screen()
root = screen.root
w, h = screen.width_in_pixels // 2, screen.height_in_pixels
done = set()
for _ in range(80):
    for ident in root.get_full_property(
        d.intern_atom("_NET_CLIENT_LIST"), X.AnyPropertyType
    ).value:
        win = d.create_resource_object("window", ident)
        name = win.get_wm_name() or ""
        if name not in done and (
            name == "Gazebo Sim" or (name.startswith("EXPLAB ") and "RViz2" in name)
        ):
            win.configure(
                x=10 if name == "Gazebo Sim" else w + 10,
                y=80,
                width=w - 20,
                height=h - 210,
                stack_mode=X.Above,
            )
            d.sync()
            done.add(name)
    if len(done) == 2:
        break
    time.sleep(0.3)
