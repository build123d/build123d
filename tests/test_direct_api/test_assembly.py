"""
build123d imports

name: test_assembly.py
by:   Gumyr
date: January 22, 2025

desc:
    This python module contains tests for the build123d project.

license:

    Copyright 2025 Gumyr

    Licensed under the Apache License, Version 2.0 (the "License");
    you may not use this file except in compliance with the License.
    You may obtain a copy of the License at

        http://www.apache.org/licenses/LICENSE-2.0

    Unless required by applicable law or agreed to in writing, software
    distributed on an "AS IS" BASIS,
    WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
    See the License for the specific language governing permissions and
    limitations under the License.

"""

import re
import unittest
from unittest.mock import patch

from anytree import LoopError, TreeError

from build123d.geometry import Location
from build123d.objects_part import Box
from build123d.topology import Compound, Solid


class TestAssembly(unittest.TestCase):
    @staticmethod
    def create_test_assembly() -> Compound:
        box = Solid.make_box(1, 1, 1)
        box.orientation = (45, 45, 0)
        box.label = "box"
        sphere = Solid.make_sphere(1)
        sphere.label = "sphere"
        sphere.position = (1, 2, 3)
        assembly = Compound(label="assembly", children=[box])
        sphere.parent = assembly
        return assembly

    def assertTopoEqual(self, actual_topo: str, expected_topo_lines: list[str]):
        actual_topo_lines = actual_topo.splitlines()
        self.assertEqual(len(actual_topo_lines), len(expected_topo_lines))
        for actual_line, expected_line in zip(actual_topo_lines, expected_topo_lines):
            start, end = re.split(r"at 0x[0-9a-f]+,", expected_line, maxsplit=2, flags=re.I)
            self.assertTrue(actual_line.startswith(start))
            self.assertTrue(actual_line.endswith(end))

    def test_attributes(self):
        box = Solid.make_box(1, 1, 1)
        box.label = "box"
        sphere = Solid.make_sphere(1)
        sphere.label = "sphere"
        assembly = Compound(label="assembly", children=[box])
        sphere.parent = assembly

        self.assertEqual(len(box.children), 0)
        self.assertEqual(box.label, "box")
        self.assertEqual(box.parent, assembly)
        self.assertEqual(sphere.parent, assembly)
        self.assertEqual(len(assembly.children), 2)

    def test_show_topology_compound(self):
        assembly = TestAssembly.create_test_assembly()
        expected = [
            "assembly   Compound at 0x7fced0fd1b50, Location((0, 0, 0), (0, 0, 0))",
            "├── box    Solid    at 0x7fced102d3a0, Location((0, 0, 0), (45, 45, 0))",
            "└── sphere Solid    at 0x7fced0fd1f10, Location((1, 2, 3), (0, 0, 0))",
        ]
        self.assertTopoEqual(assembly.show_topology("Solid"), expected)

    def test_show_topology_shape_location(self):
        assembly = TestAssembly.create_test_assembly()
        expected = [
            "Solid        at 0x7f3754501530, Position(1, 2, 3)",
            "└── Shell    at 0x7f3754501a70, Position(1, 2, 3)",
            "    └── Face at 0x7f3754501030, Position(1, 2, 3)",
        ]
        self.assertTopoEqual(
            assembly.children[1].show_topology("Face", show_center=False), expected
        )

    def test_show_topology_shape(self):
        assembly = TestAssembly.create_test_assembly()
        expected = [
            "Solid        at 0x7f6279043ab0, Center(1, 2, 3)",
            "└── Shell    at 0x7f62790438f0, Center(1, 2, 3)",
            "    └── Face at 0x7f62790439f0, Center(1, 2, 3)",
        ]
        self.assertTopoEqual(assembly.children[1].show_topology("Face"), expected)

    def test_remove_child(self):
        assembly = TestAssembly.create_test_assembly()
        self.assertEqual(len(assembly.children), 2)
        assembly.children = list(assembly.children)[1:]
        self.assertEqual(len(assembly.children), 1)

    def test_do_children_intersect(self):
        (
            overlap,
            pair,
            distance,
        ) = TestAssembly.create_test_assembly().do_children_intersect()
        self.assertFalse(overlap)
        box = Solid.make_box(1, 1, 1)
        box.orientation = (45, 45, 0)
        box.label = "box"
        sphere = Solid.make_sphere(1)
        sphere.label = "sphere"
        sphere.position = (0, 0, 0)
        assembly = Compound(label="assembly", children=[box])
        sphere.parent = assembly
        overlap, pair, distance = assembly.do_children_intersect()
        self.assertTrue(overlap)


class TestAssignChildren(unittest.TestCase):
    """The compound follows the children, and is rebuilt once per assignment.

    The children are Boxes, as only a child that is itself a Compound rebuilds
    its parent when it is attached or detached on its own.
    """

    def setUp(self):
        self.boxes = [Box(1, 1, 1).locate(Location((3 * i, 0, 0))) for i in range(5)]

    def assertInStep(self, assembly: Compound, children: list):
        """The tree and the OCCT compound both hold children, in order"""
        self.assertEqual(len(assembly.children), len(children))
        for actual, expected in zip(assembly.children, children):
            self.assertIs(actual, expected)
            self.assertIs(actual.parent, assembly)
        shapes = list(assembly)
        self.assertEqual(len(shapes), len(children))
        for shape, child in zip(shapes, children):
            placed = child.wrapped.Moved(assembly.wrapped.Location())
            self.assertTrue(shape.wrapped.IsSame(placed))

    def test_rebuilt_once(self):
        rebuild = Compound._rebuild_from_children
        with patch.object(
            Compound, "_rebuild_from_children", autospec=True, side_effect=rebuild
        ) as rebuilds:
            assembly = Compound(children=self.boxes)
            self.assertEqual(rebuilds.call_count, 1)
            assembly.children = self.boxes[:2]  # once to detach, once to attach
            self.assertEqual(rebuilds.call_count, 3)
            del assembly.children
            self.assertEqual(rebuilds.call_count, 4)
        self.assertInStep(assembly, [])

    def test_replace_children(self):
        assembly = Compound(children=self.boxes[:3])
        assembly.locate(Location((0, 0, 5)))
        assembly.children = reversed(self.boxes)
        self.assertInStep(assembly, self.boxes[::-1])
        self.assertAlmostEqual(assembly.position.Z, 5, 5)
        assembly.children = []
        self.assertInStep(assembly, [])

    def test_single_child_after_assignment(self):
        assembly = Compound(children=self.boxes[:3])
        self.boxes[3].parent = assembly
        self.assertInStep(assembly, self.boxes[:4])
        self.boxes[0].parent = None
        self.assertInStep(assembly, self.boxes[1:4])

    def test_children_taken_from_another_assembly(self):
        source = Compound(children=self.boxes)
        target = Compound(children=self.boxes[1:3])
        self.assertInStep(target, self.boxes[1:3])
        self.assertInStep(source, [self.boxes[0], *self.boxes[3:]])

    def test_refused_children(self):
        """A refused assignment restores the children, and later ones work"""
        assembly = Compound(children=self.boxes[:2])
        outer = Compound(children=[assembly])
        for error, refused in (
            (LoopError, [self.boxes[2], outer]),
            (TreeError, [self.boxes[2], self.boxes[2]]),
            (ValueError, [self.boxes[2], Compound._DisplayNode()]),
        ):
            with self.subTest(error=error):
                with self.assertRaises(error):
                    assembly.children = refused
                self.assertInStep(assembly, self.boxes[:2])
                self.assertIsNone(self.boxes[2].parent)
                self.boxes[3].parent = assembly
                self.assertInStep(assembly, self.boxes[:2] + [self.boxes[3]])
                self.boxes[3].parent = None

    def test_refused_children_of_empty_assembly(self):
        assembly = Compound()
        with self.assertRaises(LoopError):
            assembly.children = [self.boxes[0], assembly]
        self.assertInStep(assembly, [])
        self.boxes[1].parent = assembly
        self.assertInStep(assembly, [self.boxes[1]])


if __name__ == "__main__":
    unittest.main()
