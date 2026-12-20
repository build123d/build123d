import os

from build123d import *
from ocp_viewer import *

working_path = os.path.dirname(os.path.abspath(__file__))
filedir = os.path.join(working_path, "..", "assets", "topology_selection")

with BuildSketch() as along_wire:
    Rectangle(48, 16, align=Align.MIN)
    Rectangle(16, 48, align=Align.MIN)
    Rectangle(32, 32, align=Align.MIN)

    corners = [Vector(v) for v in along_wire.vertices()]
    for i, corner in enumerate(corners):
        # A fillet rebuilds the sketch: select each vertex just before using it
        fillet(along_wire.vertices().sort_by_distance(corner)[0], i + 1)

show(along_wire)
save_screenshot(os.path.join(filedir, "sort_not_along_wire.png"))


with BuildSketch() as along_wire:
    Rectangle(48, 16, align=Align.MIN)
    Rectangle(16, 48, align=Align.MIN)
    Rectangle(32, 32, align=Align.MIN)

    sorted_verts = along_wire.vertices().sort_by(along_wire.wire())
    corners = [Vector(v) for v in sorted_verts]
    for i, corner in enumerate(corners):
        fillet(along_wire.vertices().sort_by_distance(corner)[0], i + 1)

show(along_wire)
save_screenshot(os.path.join(filedir, "sort_along_wire.png"))