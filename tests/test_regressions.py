"""Maya 2026 assertions for affected indices, evaluation, and collision."""
import math
from pathlib import Path

import maya.standalone

maya.standalone.initialize(name="python")
import maya.api.OpenMaya as om
import maya.cmds as cmds
import maya.mel as mel

cmds.loadPlugin(str(Path(__file__).resolve().parents[1] / "x64/Release/JiggleDeformer.mll"))
from __main__ import jiggle_deformer as jd


def points(shape):
    selection = om.MSelectionList()
    selection.add(shape)
    return om.MFnMesh(selection.getDagPath(0)).getPoints(om.MSpace.kWorld)


def same_points(a, b, tolerance=1e-5):
    assert len(a) == len(b)
    assert all(math.isfinite((p - q).length()) and (p - q).length() <= tolerance
               for p, q in zip(a, b))


def contact_scene():
    cmds.file(new=True, force=True)
    floor = cmds.polyCube(width=20, height=10, depth=20)[0]
    cmds.move(0, -5, 0, floor)
    ball = cmds.polySphere(subdivisionsAxis=20, subdivisionsHeight=20)[0]
    cmds.move(0, 0.6, 0, ball)
    return floor, ball


def sparse_membership():
    floor, ball = contact_scene()
    shape = cmds.listRelatives(ball, shapes=True)[0]
    original = points(shape)
    bottom = min(range(len(original)), key=lambda i: original[i].y)
    neighbor = sorted(range(len(original)), key=lambda i: original[i].y)[1]
    node = cmds.deformer(f"{shape}.vtx[{bottom}]", type="jiggleDeformer")[0]
    index = cmds.deformer(node, query=True, geometryIndices=True)[0]
    cmds.setAttr(f"{node}.jiggleEnable", False)
    cmds.setAttr(f"{node}.perGeometry[{index}].contactBulge", 0)
    cmds.setAttr(f"{node}.perGeometry[{index}].contactMap[{bottom}]", 0.5)
    jd.add_colliders(node, [floor])
    result = points(shape)
    assert math.isclose(result[bottom].y, original[bottom].y * 0.5, abs_tol=1e-6)
    same_points([result[neighbor]], [original[neighbor]])


def driven_paint_map(mode):
    floor, ball = contact_scene()
    cmds.evaluationManager(mode=mode)
    cmds.select(ball)
    node = mel.eval("createJiggleDeformer()")
    jd.add_colliders(node, [floor])
    cmds.setAttr(f"{node}.jiggleEnable", False)
    cmds.setAttr(f"{ball}.contactBulge", 0)
    shape = cmds.listRelatives(ball, shapes=True, noIntermediate=True)[0]
    cmds.setAttr(f"{node}.enable", False)
    initial = points(shape)
    cmds.setAttr(f"{node}.enable", True)
    bottom = min(range(len(initial)), key=lambda i: initial[i].y)
    entry = f"{node}.perGeometry[0].contactMap[{bottom}]"
    cmds.setKeyframe(entry, time=1, value=0.5)
    cmds.setKeyframe(entry, time=2, value=0)
    for frame, expected in ((1, -0.2), (2, -0.4), (1, -0.2)):
        cmds.currentTime(frame)
        actual = points(shape)[bottom].y
        assert math.isclose(actual, expected, abs_tol=1e-6), (mode, frame, actual, expected, cmds.getAttr(entry))


def history(extra_requests):
    cmds.file(new=True, force=True)
    cmds.evaluationManager(mode="off")
    ball = cmds.polySphere()[0]
    cmds.select(ball)
    node = mel.eval("createJiggleDeformer()")
    cmds.setAttr(f"{ball}.collision", False)
    cmds.setAttr(f"{ball}.directionalBias", 1)
    cmds.setKeyframe(ball, attribute="translateX", time=1, value=0)
    cmds.setKeyframe(ball, attribute="translateX", time=5, value=40)
    shape = cmds.listRelatives(ball, shapes=True, noIntermediate=True)[0]
    for frame in range(1, 8):
        cmds.currentTime(frame)
        result = points(shape)
        if extra_requests and frame == 5:
            selection = om.MSelectionList()
            selection.add(f"{node}.outputGeometry[0]")
            off_time = om.MDGContext(om.MTime(2, om.MTime.uiUnit()))
            assert not selection.getPlug(0).asMObject(off_time).isNull()
            cmds.currentTime(5.5)
            points(shape)
    cmds.setAttr(f"{node}.enable", False)
    goal = points(shape)
    assert max((p - q).length() for p, q in zip(result, goal)) <= 3.00001
    return result


def masked_bulge():
    floor, ball = contact_scene()
    cmds.select(ball)
    node = mel.eval("createJiggleDeformer()")
    jd.add_colliders(node, [floor])
    cmds.setAttr(f"{node}.jiggleEnable", False)
    shape = cmds.listRelatives(ball, shapes=True, noIntermediate=True)[0]
    cmds.setAttr(f"{ball}.contactBulge", 0)
    count = cmds.polyEvaluate(ball, vertex=True)
    cmds.setAttr(f"{node}.perGeometry[0].contactMap[0:{count - 1}]", *([0.5] * count), size=count)
    before = points(shape)
    bottom = min(range(count), key=lambda i: before[i].y)
    cmds.setAttr(f"{ball}.contactBulge", 1)
    after = points(shape)
    assert math.isclose(before[bottom].y, -0.2, abs_tol=1e-6)
    assert math.isclose(after[bottom].y, before[bottom].y, abs_tol=1e-6)
    assert max((a - b).length() for a, b in zip(after, before)) > 1e-4


def bulge_contact_transition():
    floor, ball = contact_scene()
    cmds.select(ball)
    node = mel.eval("createJiggleDeformer()")
    jd.add_colliders(node, [floor])
    cmds.setAttr(f"{node}.jiggleEnable", False)
    shape = cmds.listRelatives(ball, shapes=True, noIntermediate=True)[0]
    cmds.setAttr(f"{ball}.contactBulge", 0)
    contact_only = points(shape)
    first_ring_height = min(p.y for p in contact_only if p.y > 1e-5)

    cmds.setAttr(f"{ball}.contactBulge", 1)
    bulged = points(shape)
    radial_changes = [math.hypot(a.x, a.z) - math.hypot(b.x, b.z)
                      for a, b in zip(bulged, contact_only)]
    first_ring = max(radial_changes[i] for i, p in enumerate(contact_only)
                     if abs(p.y - first_ring_height) < 1e-5)
    peak = max(radial_changes)
    assert peak > 1e-4
    assert 0 < first_ring < 0.7 * peak, (first_ring, peak)
    assert min(p.y for p in bulged) > -1e-6


def bulge_on_uneven_topology():
    floor, ball = contact_scene()
    shape = cmds.listRelatives(ball, shapes=True, noIntermediate=True)[0]
    selection = om.MSelectionList()
    selection.add(shape)
    mesh = om.MFnMesh(selection.getDagPath(0))
    original = mesh.getPoints(om.MSpace.kObject)
    probe_y = math.cos(13 * math.pi / 20)
    probes = [i for i, p in enumerate(original) if abs(p.y - probe_y) < 1e-5]
    assert len(probes) == 20
    # Move alternate sectors' rows around the contact line while leaving the
    # probe latitude and the underlying spherical surface intact.
    for i, p in enumerate(original):
        theta = math.acos(max(-1.0, min(1.0, p.y)))
        phi = math.atan2(p.z, p.x)
        warp = max(0.0, 1.0 - abs(theta - 2.2) / 0.23)
        theta += 0.09 * warp * math.cos(5 * phi)
        original[i] = om.MPoint(math.sin(theta) * math.cos(phi), math.cos(theta),
                               math.sin(theta) * math.sin(phi))
    mesh.setPoints(original)
    cmds.select(ball)
    node = mel.eval("createJiggleDeformer()")
    jd.add_colliders(node, [floor])
    cmds.setAttr(f"{node}.jiggleEnable", False)
    cmds.setAttr(f"{ball}.contactBulge", 1)
    result = points(shape)
    radii = [math.hypot(result[i].x, result[i].z) for i in probes]
    assert min(radii) > math.sin(13 * math.pi / 20)
    assert max(radii) - min(radii) < 0.06, radii
    assert min(p.y for p in result) > -1e-6


def sequential_collider_bounds():
    cmds.file(new=True, force=True)
    first = cmds.polyCube(width=2.2, height=4, depth=4)[0]
    cmds.move(-0.9, 0, 0, first)
    second = cmds.polyCube(width=0.6, height=4, depth=4)[0]
    cmds.move(0.48, 0, 0, second)
    sample = cmds.polySphere(radius=0.02)[0]
    cmds.select(sample)
    node = mel.eval("createJiggleDeformer()")
    cmds.setAttr(f"{node}.jiggleEnable", False)
    cmds.setAttr(f"{sample}.contactBulge", 0)
    cmds.setAttr(f"{sample}.collisionOffset", 0.1)
    shape = cmds.listRelatives(sample, shapes=True, noIntermediate=True)[0]
    jd.add_colliders(node, [first])
    assert all(math.isclose(p.x, 0.3, abs_tol=1e-6) for p in points(shape))
    jd.add_colliders(node, [second])
    assert all(math.isclose(p.x, 0.08, abs_tol=1e-6) for p in points(shape))


def topology_change():
    cmds.file(new=True, force=True)
    ground = cmds.polyCube(width=20, height=10, depth=20)[0]
    cmds.move(0, -5, 0, ground)
    ball = cmds.polySphere(subdivisionsAxis=12, subdivisionsHeight=10)[0]
    triangulate = cmds.polyTriangulate(ball, constructionHistory=True)[0]
    cmds.setAttr(f"{triangulate}.nodeState", 1)
    cmds.move(0, 0.65, 0, ball)
    cmds.select(ball)
    node = mel.eval("createJiggleDeformer()")
    cmds.setAttr(f"{node}.jiggleEnable", False)
    cmds.setAttr(f"{ball}.meshEditMode", True)
    cmds.setAttr(f"{ball}.bulgeSpread", 1)
    jd.add_colliders(node, [ground])
    shape = cmds.listRelatives(ball, shapes=True, noIntermediate=True)[0]
    quads = points(shape)
    cmds.setAttr(f"{triangulate}.nodeState", 0)
    triangles = points(shape)
    assert len(quads) == len(triangles)
    assert max((p - q).length() for p, q in zip(quads, triangles)) > 1e-4
    cmds.setAttr(f"{triangulate}.nodeState", 1)
    same_points(quads, points(shape))


def collider_instance():
    floor, ball = contact_scene()
    cmds.move(100, -5, 0, floor)
    instance = cmds.instance(floor)[0]
    cmds.move(0, -5, 0, instance)
    cmds.select(ball)
    node = mel.eval("createJiggleDeformer()")
    cmds.setAttr(f"{node}.jiggleEnable", False)
    cmds.setAttr(f"{ball}.contactBulge", 0)
    assert len(jd.add_colliders(node, [instance])) == 1
    assert not jd.add_colliders(node, [instance])
    shape = cmds.listRelatives(ball, shapes=True, noIntermediate=True)[0]
    assert math.isclose(min(p.y for p in points(shape)), 0, abs_tol=1e-6)
    jd.remove_colliders(node, [instance])
    assert math.isclose(min(p.y for p in points(shape)), -0.4, abs_tol=1e-6)


def transformed_collider():
    cmds.file(new=True, force=True)
    collider = cmds.polyCube(width=10, height=6, depth=5)[0]
    cmds.xform(collider, translation=(4, -2, 1), rotation=(26, -15, 34), scale=(1.3, 0.8, 1.1))
    matrix = om.MMatrix(cmds.xform(collider, query=True, worldSpace=True, matrix=True))
    sample = cmds.polySphere(radius=0.1)[0]
    center = om.MPoint(0.4, 2.8, -0.5) * matrix
    cmds.move(center.x, center.y, center.z, sample)
    baked = cmds.duplicate(collider)[0]
    cmds.makeIdentity(baked, apply=True, translate=True, rotate=True, scale=True)
    cmds.select(sample)
    node = mel.eval("createJiggleDeformer()")
    cmds.setAttr(f"{node}.jiggleEnable", False)
    cmds.setAttr(f"{sample}.contactBulge", 0)
    shape = cmds.listRelatives(sample, shapes=True, noIntermediate=True)[0]
    before = points(shape)
    jd.add_colliders(node, [collider])
    transformed = points(shape)
    assert max((a - b).length() for a, b in zip(transformed, before)) > 0.1
    jd.remove_colliders(node, [collider])
    jd.add_colliders(node, [baked])
    same_points(transformed, points(shape))


sparse_membership()
for evaluation_mode in ("off", "serial", "parallel"):
    driven_paint_map(evaluation_mode)
same_points(history(False), history(True))
masked_bulge()
bulge_contact_transition()
bulge_on_uneven_topology()
sequential_collider_bounds()
topology_change()
collider_instance()
transformed_collider()
print("JiggleDeformer regression assertions passed.")
