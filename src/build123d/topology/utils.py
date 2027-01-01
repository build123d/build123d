"""
build123d topology

name: utils.py
by:   Gumyr
date: January 07, 2025

desc:

This module provides utility functions and helper classes for the build123d CAD library, enabling
advanced geometric operations and facilitating the use of the OpenCascade CAD kernel. It complements
the core library by offering reusable and modular tools for manipulating shapes, performing Boolean
operations, and validating geometry.

Key Features:
- **Geometric Utilities**:
  - `polar`: Converts polar coordinates to Cartesian.
  - `tuplify`: Normalizes inputs into consistent tuples.
  - `find_max_dimension`: Computes the maximum bounding dimension of shapes.

- **Shape Creation**:
  - `_make_loft`: Creates lofted shapes from wires and vertices.
  - `_make_topods_compound_from_shapes`: Constructs compounds from multiple shapes.
  - `_make_topods_face_from_wires`: Generates planar faces with optional holes.

- **Boolean Operations**:
  - `new_edges`: Identifies newly created edges from combined shapes.

- **Enhanced Math**:
  - `isclose_b`: Overrides `math.isclose` with a stricter absolute tolerance.

This module is a critical component of build123d, supporting complex CAD workflows and geometric
transformations while maintaining a clean, extensible API.

license:

    Copyright 2025 Gumyr

    Licensed under the Apache License, Version 2.0 (the "License");
    you may not use this file except in compliance with the License.
    You may obtain a copy of the License at

        http://www.apache.org/licenses/LICENSE-2.0

    Unless required by applicable law or agreed to in writing, software
    distributed under the License is distributed on an "AS IS" BASIS,
    WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
    See the License for the specific language governing permissions and
    limitations under the License.

"""

from __future__ import annotations

from math import radians, sin, cos, isclose, ulp
from typing import Any, TYPE_CHECKING

from collections.abc import Iterable

from nanocct.BRep import BRep_Builder, BRep_Tool
from nanocct.BRepAdaptor import BRepAdaptor_Curve, BRepAdaptor_Surface
from nanocct.BRepCheck import BRepCheck_Analyzer
from nanocct.BRepAlgoAPI import BRepAlgoAPI_Cut
from nanocct.BRepBuilderAPI import (
    BRepBuilderAPI_Copy,
    BRepBuilderAPI_MakeEdge,
    BRepBuilderAPI_MakeFace,
)
from nanocct.BRepClass3d import BRepClass3d_SolidClassifier
from nanocct.BRepGProp import BRepGProp, BRepGProp_Face
from nanocct.BRepTools import BRepTools, BRepTools_ReShape
from nanocct.BRepLib import BRepLib, BRepLib_FindSurface
from nanocct.BRepOffsetAPI import BRepOffsetAPI_ThruSections
from nanocct.BRepPrimAPI import BRepPrimAPI_MakePrism
from nanocct.Geom import Geom_Plane
from nanocct.GeomAbs import (
    GeomAbs_BSplineCurve,
    GeomAbs_BSplineSurface,
    GeomAbs_BezierCurve,
    GeomAbs_BezierSurface,
    GeomAbs_Line,
    GeomAbs_Plane,
)
from nanocct.GProp import GProp_GProps
from nanocct.gp import gp_Dir, gp_Lin, gp_Pln, gp_Pnt, gp_Vec
from nanocct.ShapeAnalysis import ShapeAnalysis_CanonicalRecognition
from nanocct.ShapeFix import ShapeFix_Edge, ShapeFix_Face, ShapeFix_Shape
from nanocct.TopAbs import TopAbs_Orientation, TopAbs_ShapeEnum
from nanocct.TopExp import TopExp, TopExp_Explorer
from nanocct.NCollection import (
    NCollection_IndexedDataMap,
    NCollection_List,
    NCollection_Map,
)
from nanocct.TopoDS import (
    TopoDS_Compound,
    TopoDS_Edge,
    TopoDS_Face,
    TopoDS_Iterator,
    TopoDS_Shape,
    TopoDS_Shell,
    TopoDS_Vertex,
    TopoDS_Wire,
)
from nanocct.TopTools import TopTools_ShapeMapHasher
from nanocct import TopoDS
from build123d.geometry import TOLERANCE, BoundBox, Vector, VectorLike

from .history import ShapeHistory, tracked_subshapes

from .shape_core import (
    Shape,
    ShapeList,
    downcast,
    shapetype,
    _make_topods_compound_from_shapes,
    _sew_topods_faces,
    _topods_face_normal_at,
)

if TYPE_CHECKING:  # pragma: no cover
    from .zero_d import Vertex  # pylint: disable=R0801
    from .one_d import Edge, Wire  # pylint: disable=R0801


def _topods_face_position(face: TopoDS_Face, u: float, v: float) -> Vector:
    """The point of a face at normalized (u, v), each from 0 to 1 across the
    face's own parameter range."""
    u_min, u_max, v_min, v_max = BRepTools.UVBounds_s(face)
    surface = BRep_Tool.Surface_s(face)
    return Vector(
        surface.Value(u_min + u * (u_max - u_min), v_min + v * (v_max - v_min))
    )


def _topods_face_normal(face: TopoDS_Face, u: float = 0.5, v: float = 0.5) -> Vector:
    """The unit normal of a face at normalized (u, v), with the face's own
    orientation: reversed faces point the other way from their surface."""
    u_min, u_max, v_min, v_max = BRepTools.UVBounds_s(face)
    point, normal = gp_Pnt(), gp_Vec()
    BRepGProp_Face(face).Normal(
        u_min + u * (u_max - u_min), v_min + v * (v_max - v_min), point, normal
    )
    return Vector(normal).normalized()


def _topods_face_center(face: TopoDS_Face) -> Vector:
    """The centre of mass of a face's area."""
    properties = GProp_GProps()
    BRepGProp.SurfaceProperties_s(face, properties)
    return Vector(properties.CentreOfMass())


def _topods_point_on_face(
    face: TopoDS_Face, point: VectorLike, tolerance: float = TOLERANCE
) -> bool:
    """Whether a point lies on a face, its boundary included, within a
    tolerance."""
    classifier = BRepClass3d_SolidClassifier(face)
    classifier.Perform(gp_Pnt(*Vector(point)), tolerance)
    return classifier.IsOnAFace()


def _make_topods_shell(
    faces: Iterable[TopoDS_Face], tolerance: float = TOLERANCE
) -> TopoDS_Shell:
    """One shell from faces: a single face held in a shell of its own, or
    several sewn together.

    Args:
        faces (Iterable[TopoDS_Face]): the faces of the shell
        tolerance (float, optional): largest gap between edges that are sewn
            as one. Defaults to TOLERANCE.

    Raises:
        ValueError: no faces, or faces that do not sew into one shell
    """
    faces = list(faces)
    if not faces:
        raise ValueError("a shell needs at least one face")
    if len(faces) == 1:
        shell = TopoDS_Shell()
        builder = BRep_Builder()
        builder.MakeShell(shell)
        builder.Add(shell, faces[0])
        return shell
    sewn = _sew_topods_faces(faces, tolerance)
    if not isinstance(sewn, TopoDS_Shell):
        raise ValueError("the faces do not sew into one connected shell")
    return sewn


def _topods_material_side(face: TopoDS_Face, edge: TopoDS_Edge) -> Vector:
    """The direction into a face's material across one of its edges.

    A valid face keeps its material on the left of every wire as it walks
    it, holes included, so the face's normal crossed with the edge's tangent,
    both taken at the edge's middle and the tangent as the face walks the
    edge, points into the material. The edge is read as it occurs in the
    face, whatever orientation, or moved copy, of it was given.

    Raises:
        ValueError: the edge is not an edge of the face
    """
    occurrence = None
    explorer = TopExp_Explorer(face, TopAbs_ShapeEnum.TopAbs_EDGE)
    while explorer.More():
        if explorer.Current().IsSame(edge):
            occurrence = TopoDS.Edge(explorer.Current())
            break
        if occurrence is None and explorer.Current().IsPartner(edge):
            occurrence = TopoDS.Edge(explorer.Current())
        explorer.Next()
    if occurrence is None:
        raise ValueError("the edge is not an edge of the face")
    curve = BRepAdaptor_Curve(occurrence)
    point, tangent = gp_Pnt(), gp_Vec()
    curve.D1((curve.FirstParameter() + curve.LastParameter()) / 2, point, tangent)
    if occurrence.Orientation() == TopAbs_Orientation.TopAbs_REVERSED:
        tangent.Reverse()
    return _topods_face_normal_at(face, point).cross(Vector(tangent).normalized())


def _extrude_topods_shape(obj: TopoDS_Shape, direction: VectorLike) -> TopoDS_Shape:
    """extrude

    Extrude a Shape in the provided direction.
    * Vertices generate Edges
    * Edges generate Faces
    * Wires generate Shells
    * Faces generate Solids
    * Shells generate Compounds

    Args:
        direction (VectorLike): direction and magnitude of extrusion

    Raises:
        ValueError: Unsupported class
        RuntimeError: Generated invalid result

    Returns:
        TopoDS_Shape: extruded shape
    """
    direction = Vector(direction)

    if obj is None or not isinstance(
        obj,
        (TopoDS_Vertex, TopoDS_Edge, TopoDS_Wire, TopoDS_Face, TopoDS_Shell),
    ):
        raise ValueError(f"extrude not supported for {type(obj)}")

    prism_builder = BRepPrimAPI_MakePrism(obj, direction.wrapped)
    extrusion = downcast(prism_builder.Shape())
    shape_type = extrusion.ShapeType()
    if shape_type == TopAbs_ShapeEnum.TopAbs_COMPSOLID:
        solids = []
        explorer = TopExp_Explorer(extrusion, TopAbs_ShapeEnum.TopAbs_SOLID)
        while explorer.More():
            solids.append(downcast(explorer.Current()))
            explorer.Next()
        extrusion = _make_topods_compound_from_shapes(solids)
    return extrusion


def _loft_curve_poles(curve: BRepAdaptor_Curve) -> list[gp_Pnt]:
    """Bound the entire curve by its convex hull, in model coordinates."""
    kind = curve.GetType()
    if kind == GeomAbs_Line:
        return [curve.Value(curve.FirstParameter()), curve.Value(curve.LastParameter())]
    if kind not in (GeomAbs_BSplineCurve, GeomAbs_BezierCurve):
        return []

    # The adaptor already applies the edge location to the returned spline.
    spline = curve.BSpline() if kind == GeomAbs_BSplineCurve else curve.Bezier()
    indices = range(1, spline.NbPoles() + 1)
    if any(spline.Weight(i) <= 0 for i in indices):
        return []
    return [spline.Pole(i) for i in indices]


def _loft_roundoff(points: Iterable[gp_Pnt]) -> float:
    """Allow only floating-point noise at the model's coordinate scale.

    Topological tolerances allow gaps at joins. Using them alone to decide
    planarity can erase a small but representable twist. Allow a margin for
    the transforms, plane fit and distance calculations instead.
    """
    scale = max(p.XYZ().Modulus() for p in points)
    return 64 * ulp(max(1.0, scale))


def _is_face_within_plane(
    face: TopoDS_Face, surface: BRepAdaptor_Surface, plane: gp_Pln, limit: float
) -> bool:
    """Verify the spline and its independently stored boundaries against a plane.

    IsPlane can succeed with a gap larger than requested, and the reported gap
    can miss corners. Positive weights bound the entire patch by its poles.
    """
    spline = (
        surface.BSpline()
        if surface.GetType() == GeomAbs_BSplineSurface
        else surface.Bezier()
    )
    surface_poles = []
    for u in range(1, spline.NbUPoles() + 1):
        for v in range(1, spline.NbVPoles() + 1):
            if spline.Weight(u, v) <= 0:
                return False
            surface_poles.append(spline.Pole(u, v))
    limit = min(limit, _loft_roundoff(surface_poles))
    if any(plane.Distance(p) > limit for p in surface_poles):
        return False

    vertices = TopExp_Explorer(face, TopAbs_ShapeEnum.TopAbs_VERTEX)
    while vertices.More():
        vertex = TopoDS.Vertex(vertices.Current())
        if plane.Distance(BRep_Tool.Pnt_s(vertex)) > limit:
            return False
        vertices.Next()

    edges = TopExp_Explorer(face, TopAbs_ShapeEnum.TopAbs_EDGE)
    while edges.More():
        edge = TopoDS.Edge(edges.Current())
        if not BRep_Tool.Degenerated_s(edge):
            poles = _loft_curve_poles(BRepAdaptor_Curve(edge))
            if not poles or any(plane.Distance(p) > limit for p in poles):
                return False
        edges.Next()
    return True


def _planar_loft_sides(
    shape: TopoDS_Shape, caps: tuple[TopoDS_Shape, TopoDS_Shape], tolerance: float
) -> list[tuple[TopoDS_Face, gp_Pln | None]]:
    """Find flat sides. A None plane marks an already planar side."""
    sides: list[tuple[TopoDS_Face, gp_Pln | None]] = []
    faces = TopExp_Explorer(shape, TopAbs_ShapeEnum.TopAbs_FACE)
    while faces.More():
        face = TopoDS.Face(faces.Current())
        faces.Next()
        # A planar cap alone must not change the edges of a smooth loft.
        if any(face.IsSame(cap) for cap in caps):
            continue
        surface_adaptor = BRepAdaptor_Surface(face)
        kind = surface_adaptor.GetType()
        if kind == GeomAbs_Plane:
            sides.append((face, None))
            continue
        if kind not in (GeomAbs_BSplineSurface, GeomAbs_BezierSurface):
            continue

        plane = gp_Pln()
        if not ShapeAnalysis_CanonicalRecognition(face).IsPlane(tolerance, plane):
            continue
        limit = min(tolerance, BRep_Tool.Tolerance_s(face))
        if not _is_face_within_plane(face, surface_adaptor, plane, limit):
            continue

        fwd_face = TopoDS.Face(face.Oriented(TopAbs_Orientation.TopAbs_FORWARD))
        u_min = surface_adaptor.FirstUParameter()
        u_max = surface_adaptor.LastUParameter()
        v_min = surface_adaptor.FirstVParameter()
        v_max = surface_adaptor.LastVParameter()
        sample_point = gp_Pnt()
        sample_normal = gp_Vec()
        gprop = BRepGProp_Face(fwd_face)
        for fu, fv in ((0.5, 0.5), (0.25, 0.25), (0.75, 0.75)):
            gprop.Normal(
                u_min + fu * (u_max - u_min),
                v_min + fv * (v_max - v_min),
                sample_point,
                sample_normal,
            )
            if sample_normal.Magnitude() > 1e-12:
                break
        if sample_normal.Magnitude() <= 1e-12:
            continue
        if gp_Vec(plane.Axis().Direction()).Dot(sample_normal) < 0:
            plane = gp_Pln(plane.Location(), plane.Axis().Direction().Reversed())

        sides.append((fwd_face, plane))
    return sides


def _canonicalize_loft_shape(
    shape: TopoDS_Shape,
    caps: tuple[TopoDS_Shape, TopoDS_Shape],
    tolerance: float = TOLERANCE,
) -> tuple[TopoDS_Shape, ShapeHistory | None]:
    """Convert planar loft sides and their straight edges, keeping the raw
    loft intact as a fallback if the rebuilt shape is invalid.
    """
    if shape.IsNull() or not BRepCheck_Analyzer(shape).IsValid():
        return shape, None
    sides = _planar_loft_sides(shape, caps, tolerance)
    if not sides:
        return shape, None

    # Repairing pcurves and SameParameter can mutate shared edges and vertices.
    copier = BRepBuilderAPI_Copy(shape)
    working_shape = copier.Shape()
    candidate_faces = NCollection_Map[TopoDS_Shape, TopTools_ShapeMapHasher]()
    planar_candidates: list[tuple[TopoDS_Face, gp_Pln]] = []
    for face, plane in sides:
        copied_face = TopoDS.Face(copier.ModifiedShape(face))
        candidate_faces.Add(copied_face)
        if plane is not None:
            planar_candidates.append((copied_face, plane))

    edge_face_map = NCollection_IndexedDataMap[
        TopoDS_Shape, NCollection_List[TopoDS_Shape], TopTools_ShapeMapHasher
    ]()
    TopExp.MapShapesAndAncestors_s(
        working_shape,
        TopAbs_ShapeEnum.TopAbs_EDGE,
        TopAbs_ShapeEnum.TopAbs_FACE,
        edge_face_map,
    )

    reshaper = BRepTools_ReShape()
    builder = BRep_Builder()
    replaced_edges = NCollection_Map[TopoDS_Shape, TopTools_ShapeMapHasher]()
    replaced_faces = NCollection_Map[TopoDS_Shape, TopTools_ShapeMapHasher]()

    # Replace each shared edge only once, leaving seams and degeneracies alone.
    for i in range(1, edge_face_map.Extent() + 1):
        edge = TopoDS.Edge(edge_face_map.FindKey(i))
        if BRep_Tool.Degenerated_s(edge):
            continue
        incident_faces = edge_face_map.FindFromIndex(i)
        if not any(candidate_faces.Contains(f) for f in incident_faces):
            continue
        if any(BRep_Tool.IsClosed_s(edge, TopoDS.Face(f)) for f in incident_faces):
            continue

        curve_adaptor = BRepAdaptor_Curve(edge)
        if curve_adaptor.GetType() not in (GeomAbs_BSplineCurve, GeomAbs_BezierCurve):
            continue

        orig_edge_tol = BRep_Tool.Tolerance_s(edge)

        fwd_edge = TopoDS.Edge(edge.Oriented(TopAbs_Orientation.TopAbs_FORWARD))
        v1, v2 = TopoDS_Vertex(), TopoDS_Vertex()
        TopExp.Vertices_s(fwd_edge, v1, v2, True)
        if v1.IsNull() or v2.IsNull() or v1.IsSame(v2):
            continue
        p1, p2 = BRep_Tool.Pnt_s(v1), BRep_Tool.Pnt_s(v2)
        if p1.Distance(p2) <= max(tolerance, orig_edge_tol):
            continue

        exact_line = gp_Lin(p1, gp_Dir(gp_Vec(p1, p2)))
        poles = _loft_curve_poles(curve_adaptor)
        edge_limit = min(tolerance, orig_edge_tol, _loft_roundoff((p1, p2)))
        if not poles or any(exact_line.Distance(p) > edge_limit for p in poles):
            continue
        # Reject a collinear spline which doubles back or extends past an end.
        direction = gp_Vec(exact_line.Direction())
        projections = [gp_Vec(p1, p).Dot(direction) for p in poles]
        if (
            projections[0] < -edge_limit
            or projections[-1] > p1.Distance(p2) + edge_limit
            or any(a > b for a, b in zip(projections, projections[1:]))
        ):
            continue

        edge_maker = BRepBuilderAPI_MakeEdge(exact_line, v1, v2)
        if not edge_maker.IsDone():
            continue
        new_edge = edge_maker.Edge()
        builder.UpdateEdge(new_edge, orig_edge_tol)
        reshaper.Replace(fwd_edge, new_edge)
        replaced_edges.Add(new_edge)

    if not planar_candidates and replaced_edges.IsEmpty():
        return shape, None

    # Rebuild each flat face on its plane using the reshaped wires.
    for fwd_face, plane in planar_candidates:
        new_face = TopoDS_Face()
        builder.MakeFace(new_face, Geom_Plane(plane), BRep_Tool.Tolerance_s(fwd_face))
        wire_iter = TopoDS_Iterator(fwd_face)
        while wire_iter.More():
            builder.Add(new_face, reshaper.Apply(wire_iter.Value()))
            wire_iter.Next()

        reshaper.Replace(fwd_face, new_face)
        replaced_faces.Add(new_face)

    result = reshaper.Apply(working_shape)
    if result.IsNull() or result.ShapeType() != shape.ShapeType():
        return shape, None

    edge_fixer = ShapeFix_Edge()
    seen_result_faces = NCollection_Map[TopoDS_Shape, TopTools_ShapeMapHasher]()
    res_face_exp = TopExp_Explorer(result, TopAbs_ShapeEnum.TopAbs_FACE)
    while res_face_exp.More():
        res_face = TopoDS.Face(res_face_exp.Current())
        res_face_exp.Next()
        if not seen_result_faces.Add(res_face):
            continue
        is_replaced_face = replaced_faces.Contains(res_face)
        res_edge_exp = TopExp_Explorer(res_face, TopAbs_ShapeEnum.TopAbs_EDGE)
        while res_edge_exp.More():
            res_edge = TopoDS.Edge(res_edge_exp.Current())
            res_edge_exp.Next()
            if BRep_Tool.Degenerated_s(res_edge):
                continue
            if is_replaced_face or replaced_edges.Contains(res_edge):
                edge_fixer.FixAddPCurve(res_edge, res_face, False)

    BRepLib.SameParameter_s(result, tolerance, True)
    if not BRepCheck_Analyzer(result).IsValid():
        return shape, None

    copy_history = ShapeHistory.from_algorithm(copier, [shape], working_shape)
    copy_history.merge(ShapeHistory(reshaper.History()))
    return result, copy_history


def _make_loft(
    objs: Iterable[Vertex | Wire],
    filled: bool,
    ruled: bool = False,
) -> tuple[TopoDS_Shape, ShapeHistory]:
    """make loft

    Makes a loft from a list of wires and vertices. Vertices can appear only at the
    beginning or end of the list, but cannot appear consecutively within the list
    nor between wires.

    Args:
        objs (Iterable[Vertex | Wire]): section perimeters, optionally starting or
            ending with a vertex
        filled (bool): make a Solid rather than a Shell
        ruled (bool, optional): stepped or smooth. Defaults to False (smooth).

    Raises:
        ValueError: Too few wires

    Returns:
        tuple[TopoDS_Shape, ShapeHistory]: Lofted shape and its history
    """
    objs = list(objs)  # To determine its length
    if len(objs) < 2:
        raise ValueError("More than one wire is required")
    vertices = [obj for obj in objs if isinstance(obj.wrapped, TopoDS_Vertex)]
    vertex_count = len(vertices)

    if vertex_count > 2:
        raise ValueError("Only two vertices are allowed")

    if vertex_count == 1 and not (
        isinstance(objs[0].wrapped, TopoDS_Vertex)
        or isinstance(objs[-1].wrapped, TopoDS_Vertex)
    ):
        raise ValueError(
            "The vertex must be either at the beginning or end of the list"
        )

    if vertex_count == 2:
        if len(objs) == 2:
            raise ValueError(
                "You can't have only 2 vertices to loft; try adding some wires"
            )
        if not (
            isinstance(objs[0].wrapped, TopoDS_Vertex)
            and isinstance(objs[-1].wrapped, TopoDS_Vertex)
        ):
            raise ValueError(
                "The vertices must be at the beginning and end of the list"
            )

    # ThruSections may modify the profiles even when there is nothing to
    # canonicalize. Copy them together to retain shared topology and a mapping
    # back to each original edge (SetMutableInput(False) omits that mapping).
    inputs = [obj.wrapped for obj in objs]
    copier = BRepBuilderAPI_Copy(_make_topods_compound_from_shapes(inputs))
    sections = [copier.ModifiedShape(obj) for obj in inputs]
    loft_builder = BRepOffsetAPI_ThruSections(filled, ruled)
    for section in sections:
        if section.ShapeType() == TopAbs_ShapeEnum.TopAbs_VERTEX:
            loft_builder.AddVertex(TopoDS.Vertex(section))
        else:
            loft_builder.AddWire(TopoDS.Wire(section))
    loft_builder.Build()
    raw_shape = loft_builder.Shape()

    # A split section edge may disappear and still generate several faces.
    # Merging the copy first would lose those generated descendants.
    loft_history = ShapeHistory.from_algorithm(loft_builder, sections, raw_shape)
    history = ShapeHistory(brought=inputs)
    for original in tracked_subshapes(inputs):
        copied = copier.ModifiedShape(original)
        for generated in loft_history.generated(copied):
            history.wrapped.AddGenerated(original, generated)
        if loft_history.is_removed(copied):
            history.wrapped.Remove(original)
        else:
            for modified in loft_history.modified(copied) or [copied]:
                history.add_modified(original, modified)

    caps = (loft_builder.FirstShape(), loft_builder.LastShape())
    canonical_shape, canonical_history = _canonicalize_loft_shape(raw_shape, caps)
    history.merge(canonical_history)
    return canonical_shape, history


def _make_topods_face_from_wires(
    outer_wire: TopoDS_Wire, inner_wires: Iterable[TopoDS_Wire] | None = None
) -> TopoDS_Face:
    """_make_topods_face_from_wires

    Makes a planar face from one or more wires

    Args:
        outer_wire (TopoDS_Wire): closed perimeter wire
        inner_wires (Iterable[TopoDS_Wire], optional): holes. Defaults to None.

    Raises:
        ValueError: outer wire not closed
        ValueError: wires not planar
        ValueError: inner wire not closed
        ValueError: internal error

    Returns:
        TopoDS_Face: planar face potentially with holes
    """
    if inner_wires and not BRep_Tool.IsClosed_s(outer_wire):
        raise ValueError("Cannot build face(s): outer wire is not closed")
    inner_wires = list(inner_wires) if inner_wires else []

    # check if wires are coplanar
    verification_compound = _make_topods_compound_from_shapes(
        [outer_wire] + inner_wires
    )
    if not BRepLib_FindSurface(verification_compound, OnlyPlane=True).Found():
        raise ValueError("Cannot build face(s): wires not planar")

    # fix outer wire
    sf_s = ShapeFix_Shape(outer_wire)
    sf_s.Perform()
    topo_wire = TopoDS.Wire(sf_s.Shape())

    face_builder = BRepBuilderAPI_MakeFace(topo_wire, True)

    for inner_wire in inner_wires:
        if not BRep_Tool.IsClosed_s(inner_wire):
            raise ValueError("Cannot build face(s): inner wire is not closed")
        sf_s = ShapeFix_Shape(inner_wire)
        sf_s.Perform()
        fixed_inner_wire = TopoDS.Wire(sf_s.Shape())
        face_builder.Add(fixed_inner_wire)

    face_builder.Build()

    if not face_builder.IsDone():
        raise ValueError(f"Cannot build face(s): {face_builder.Error()}")

    face = face_builder.Face()

    sf_f = ShapeFix_Face(face)
    sf_f.FixOrientation()
    sf_f.Perform()

    return TopoDS.Face(sf_f.Result())


def _make_topods_face_on_surface(
    surface_face: TopoDS_Face,
    outer_wire: TopoDS_Wire,
    inner_wires: Iterable[TopoDS_Wire] | None = None,
) -> TopoDS_Face:
    """A face on the surface of ``surface_face`` bounded by wires lying on it.

    The surface is taken untrimmed and where the face places it, so the extent
    of ``surface_face`` does not matter. The wires' curves are projected onto
    it, and the face is fixed afterwards, which supplies the seam of a periodic
    surface that the wires wrap around.

    Raises:
        ValueError: the wires do not bound a face on the surface
        RuntimeError: the face built is not valid, as when the wires do not
            lie on the surface
    """
    surface = BRep_Tool.Surface_s(surface_face)
    face_builder = BRepBuilderAPI_MakeFace(surface, outer_wire, True)
    for inner_wire in inner_wires or []:
        face_builder.Add(inner_wire)
    if not face_builder.IsDone():
        raise ValueError(f"Cannot build face(s): {face_builder.Error()}")

    sf_s = ShapeFix_Shape(face_builder.Face())
    sf_s.Perform()
    fixed = sf_s.Shape()
    if fixed.ShapeType() != TopAbs_ShapeEnum.TopAbs_FACE:
        raise RuntimeError("Cannot build face(s): the wires do not bound one face")
    face = TopoDS.Face(fixed)
    if not BRepCheck_Analyzer(face).IsValid():
        raise RuntimeError("Cannot build face(s): the wires do not lie on the surface")
    return face


def delta(shapes_one: Iterable[Shape], shapes_two: Iterable[Shape]) -> list[Shape]:
    """Compare the OCCT objects of each list and return the differences"""
    shapes_one = list(shapes_one)
    shapes_two = list(shapes_two)
    occt_one = {shape.wrapped for shape in shapes_one}
    occt_two = {shape.wrapped for shape in shapes_two}
    occt_delta = list(occt_one - occt_two)

    all_shapes = []
    for shapes in [shapes_one, shapes_two]:
        all_shapes.extend(shapes if isinstance(shapes, list) else [*shapes])
    shape_delta = [shape for shape in all_shapes if shape.wrapped in occt_delta]
    return shape_delta


def find_max_dimension(shapes: Shape | Iterable[Shape]) -> float:
    """Return the maximum dimension of one or more shapes"""
    shapes = shapes if isinstance(shapes, Iterable) else [shapes]
    composite = _make_topods_compound_from_shapes([s.wrapped for s in shapes])
    bbox = BoundBox.from_topo_ds(composite, tolerance=TOLERANCE, optimal=True)
    return bbox.diagonal


def isclose_b(x: float, y: float, rel_tol=1e-9, abs_tol=1e-14) -> bool:
    """Determine whether two floating point numbers are close in value.
    Overridden abs_tol default for the math.isclose function.

    Args:
        x (float): First value to compare
        y (float): Second value to compare
        rel_tol (float, optional): Maximum difference for being considered "close",
            relative to the magnitude of the input values. Defaults to 1e-9.
        abs_tol (float, optional): Maximum difference for being considered "close",
            regardless of the magnitude of the input values. Defaults to 1e-14
            (unlike math.isclose which defaults to zero).

    Returns: True if a is close in value to b, and False otherwise.
    """
    return isclose(x, y, rel_tol=rel_tol, abs_tol=abs_tol)


def new_edges(*objects: Shape, combined: Shape) -> ShapeList[Edge]:
    """new_edges

    Given a sequence of shapes and the combination of those shapes, find the newly added edges

    Args:
        objects (Shape): sequence of shapes
        combined (Shape): result of the combination of objects

    Returns:
        ShapeList[Edge]: new edges
    """
    # Create a list of combined object edges
    combined_topo_edges = NCollection_List[TopoDS_Shape]()
    for edge in combined.edges():
        if not edge.is_empty:
            combined_topo_edges.Append(edge.wrapped)

    # Create a list of original object edges
    original_topo_edges = NCollection_List[TopoDS_Shape]()
    for edge in [e for obj in objects for e in obj.edges()]:
        if not edge.is_empty:
            original_topo_edges.Append(edge.wrapped)

    # Cut the original edges from the combined edges
    operation = BRepAlgoAPI_Cut()
    operation.SetArguments(combined_topo_edges)
    operation.SetTools(original_topo_edges)
    operation.SetRunParallel(True)
    operation.Build()

    edges = []
    explorer = TopExp_Explorer(operation.Shape(), TopAbs_ShapeEnum.TopAbs_EDGE)
    while explorer.More():
        found_edge = combined.__class__.cast(downcast(explorer.Current()))
        found_edge.topo_parent = combined
        edges.append(found_edge)
        explorer.Next()

    return ShapeList(edges)


def polar(length: float, angle: float) -> tuple[float, float]:
    """Convert polar coordinates into cartesian coordinates"""
    return (length * cos(radians(angle)), length * sin(radians(angle)))


def tuplify(obj: Any, dim: int) -> tuple | None:
    """Create a size tuple"""
    if obj is None:
        result = None
    elif isinstance(obj, (tuple, list)):
        result = tuple(obj)
    else:
        result = tuple([obj] * dim)
    return result


def unwrapped_shapetype(obj: Shape) -> TopAbs_ShapeEnum:
    """Return Shape's TopAbs_ShapeEnum"""
    if isinstance(obj.wrapped, TopoDS_Compound):
        shapetypes = {shapetype(o.wrapped) for o in obj}
        if len(shapetypes) == 1:
            result = shapetypes.pop()
        else:
            result = shapetype(obj.wrapped)
    else:
        result = shapetype(obj.wrapped)
    return result
