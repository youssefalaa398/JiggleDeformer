import maya.standalone
maya.standalone.initialize(name="python")
import maya.cmds as cmds
import maya.mel as mel
import maya.api.OpenMaya as om
import math

# The Release build, found relative to this file:  <repo>/x64/Release/JiggleDeformer.mll
import os
PLUGIN = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "x64", "Release", "JiggleDeformer.mll")
cmds.loadPlugin(os.path.normpath(PLUGIN))


def measure(shape, node):
    sel = om.MSelectionList()
    sel.add(shape)
    fn = om.MFnMesh(sel.getDagPath(0))
    cmds.setAttr(node + ".envelope", 0)
    goal = fn.getPoints(om.MSpace.kWorld)
    normals = fn.getVertexNormals(False, om.MSpace.kWorld)
    cmds.setAttr(node + ".envelope", 1)
    result = fn.getPoints(om.MSpace.kWorld)
    most_in = 0.0
    most_out = 0.0
    most_moved = 0.0
    for i in range(len(goal)):
        offset = result[i] - goal[i]
        along = offset * om.MVector(normals[i])
        if math.isnan(along):
            return float("nan"), float("nan"), float("nan")
        most_in = min(most_in, along)
        most_out = max(most_out, along)
        most_moved = max(most_moved, offset.length())
    return most_in, most_out, most_moved


def run(label, attrs, node_attrs):
    cmds.file(new=True, force=True)
    obj = cmds.polySphere(name="ball")[0]
    cmds.select(obj)
    node = mel.eval("createJiggleDeformer()")
    for name in attrs:
        cmds.setAttr(obj + "." + name, attrs[name])
    for name in node_attrs:
        cmds.setAttr(node + "." + name, node_attrs[name])
    cmds.setKeyframe(obj, attribute="translateX", time=1, value=0)
    cmds.setKeyframe(obj, attribute="translateX", time=5, value=10)
    rows = []
    for f in range(1, 31):
        cmds.currentTime(f)
        cmds.pointPosition(obj + ".vtx[0]", world=True)
        if f in (8, 30):
            rows.append(measure("ballShape", node))
    a, b = rows
    print(f"{label:24s} frame 8: sink {a[0]:+.3f} bulge {a[1]:+.3f} largest {a[2]:.3f}"
          f"   | frame 30: largest {b[2]:.3f}")


print("node attrs:", "maxDisplacement" in cmds.listAttr(cmds.createNode("jiggleDeformer")))
run("defaults", {}, {})
run("volumePreservation 1", {"volumePreservation": 1.0}, {})
run("volumePreservation 0.5", {"volumePreservation": 0.5}, {})
run("directionalBias +1", {"directionalBias": 1.0}, {})
run("directionalBias -1", {"directionalBias": -1.0}, {})
run("maxDisplacement 0.5", {"maxDisplacement": 0.5}, {})
run("fold: iter 3, corr 0.5", {}, {"foldIterations": 3, "foldCorrection": 0.5})
run("fold: iter 3, corr 0", {}, {"foldIterations": 3, "foldCorrection": 0.0})
run("everything + fold fix", {"volumePreservation": 0.5, "directionalBias": 0.5, "maxDisplacement": 1.0},
    {"foldIterations": 3, "foldCorrection": 0.5})
print("DONE")

