import maya.standalone
maya.standalone.initialize(name="python")
import maya.cmds as cmds
import maya.mel as mel
import maya.api.OpenMaya as om

# The Release build, found relative to this file:  <repo>/x64/Release/JiggleDeformer.mll
import os
PLUGIN = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "x64", "Release", "JiggleDeformer.mll")
cmds.loadPlugin(os.path.normpath(PLUGIN))


def largest_offset(shape, node):
    sel = om.MSelectionList()
    sel.add(shape)
    fn = om.MFnMesh(sel.getDagPath(0))
    cmds.setAttr(node + ".envelope", 0)
    goal = fn.getPoints(om.MSpace.kWorld)
    cmds.setAttr(node + ".envelope", 1)
    result = fn.getPoints(om.MSpace.kWorld)
    most = 0.0
    for i in range(len(goal)):
        most = max(most, (result[i] - goal[i]).length())
    return most


cmds.file(new=True, force=True)
a = cmds.polySphere(name="limited")[0]
b = cmds.polySphere(name="unlimited")[0]
c = cmds.polySphere(name="default")[0]
cmds.select(a, b, c)
node = mel.eval("createJiggleDeformer()")

print("on deformer (global) gone:", cmds.attributeQuery("maxDisplacement", node=node, listParent=True))
print("object attrs:", cmds.listAttr(a, userDefined=True))
print("object default:", cmds.getAttr(c + ".maxDisplacement"))
print("connection:", cmds.listConnections(a + ".maxDisplacement", plugs=True))

cmds.setAttr(a + ".maxDisplacement", 0.3)
cmds.setAttr(b + ".maxDisplacement", 0.0)
for obj in [a, b, c]:
    cmds.setKeyframe(obj, attribute="translateX", time=1, value=0)
    cmds.setKeyframe(obj, attribute="translateX", time=5, value=10)

worst = {a: 0.0, b: 0.0, c: 0.0}
for f in range(1, 16):
    cmds.currentTime(f)
    for obj in [a, b, c]:
        cmds.pointPosition(obj + ".vtx[0]", world=True)
    for obj in [a, b, c]:
        worst[obj] = max(worst[obj], largest_offset(cmds.listRelatives(obj, shapes=True, noIntermediate=True)[0], node))

print(f"limited 0.3   largest offset over 15 frames: {worst[a]:.3f}")
print(f"unlimited 0   largest offset over 15 frames: {worst[b]:.3f}")
print(f"default 3     largest offset over 15 frames: {worst[c]:.3f}")
print("DONE")

