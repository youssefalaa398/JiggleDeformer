import maya.standalone
maya.standalone.initialize(name="python")
import maya.cmds as cmds
import maya.mel as mel
import maya.api.OpenMaya as om

# The Release build, found relative to this file:  <repo>/x64/Release/JiggleDeformer.mll
import os
PLUGIN = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "x64", "Release", "JiggleDeformer.mll")
cmds.loadPlugin(os.path.normpath(PLUGIN))

node_check = cmds.createNode("jiggleDeformer")
print("global directionalBias gone:", not cmds.attributeQuery("directionalBias", node=node_check, exists=True)
      or cmds.attributeQuery("directionalBias", node=node_check, listParent=True) is not None)
print("parent of directionalBias:", cmds.attributeQuery("directionalBias", node=node_check, listParent=True))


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
    for i in range(len(goal)):
        along = (result[i] - goal[i]) * om.MVector(normals[i])
        most_in = min(most_in, along)
        most_out = max(most_out, along)
    return most_in, most_out


cmds.file(new=True, force=True)
a = cmds.polySphere(name="ballA")[0]
b = cmds.polySphere(name="ballB")[0]
c = cmds.polySphere(name="ballC")[0]
cmds.select(a, b, c)
node = mel.eval("createJiggleDeformer()")

print("ballA attrs:", [x for x in cmds.listAttr(a, userDefined=True)])
cmds.setAttr(a + ".directionalBias", 1.0)
cmds.setAttr(b + ".directionalBias", -1.0)
# ballC stays at 0

for obj in [a, b, c]:
    cmds.setKeyframe(obj, attribute="translateX", time=1, value=0)
    cmds.setKeyframe(obj, attribute="translateX", time=5, value=10)
for f in range(1, 9):
    cmds.currentTime(f)
    for obj in [a, b, c]:
        cmds.pointPosition(obj + ".vtx[0]", world=True)

for obj, shape, label in [(a, "ballAShape", "+1"), (b, "ballBShape", "-1"), (c, "ballCShape", " 0")]:
    most_in, most_out = measure(shape, node)
    print(f"{obj} bias {label}:  deepest sink {most_in:+.4f}   biggest bulge {most_out:+.4f}")

print("foldIterations default:", cmds.getAttr(node + ".foldIterations"))

# fold fix turned on: must still run without errors
cmds.setAttr(node + ".foldIterations", 3)
cmds.setAttr(node + ".foldCorrection", 0.5)
for f in range(1, 9):
    cmds.currentTime(f)
    cmds.pointPosition(a + ".vtx[0]", world=True)
most_in, most_out = measure("ballAShape", node)
print(f"fold on, ballA bias +1:  deepest sink {most_in:+.4f}   biggest bulge {most_out:+.4f}")
print("DONE")

