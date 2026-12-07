import maya.standalone
maya.standalone.initialize(name="python")
import maya.cmds as cmds
import maya.mel as mel

# The Release build, found relative to this file:  <repo>/x64/Release/JiggleDeformer.mll
import os
PLUGIN = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "x64", "Release", "JiggleDeformer.mll")
cmds.loadPlugin(os.path.normpath(PLUGIN))


def run(edit_mode):
    cmds.file(new=True, force=True)
    sphere = cmds.polySphere(name="ball")[0]
    cube = cmds.polyCube(name="box")[0]
    cmds.select(sphere, cube)
    node = mel.eval("createJiggleDeformer()")
    cmds.setAttr(sphere + ".meshEditMode", edit_mode)
    for obj in [sphere, cube]:
        cmds.setKeyframe(obj, attribute="translateX", time=1, value=0)
        cmds.setKeyframe(obj, attribute="translateX", time=5, value=10)
    for f in range(1, 12):
        cmds.currentTime(f)
        cmds.pointPosition(sphere + ".vtx[0]", world=True)
        cmds.pointPosition(cube + ".vtx[0]", world=True)
    return node, sphere, cmds.pointPosition(sphere + ".vtx[0]", world=True)


node, sphere, off = run(False)
print("global attr gone:", not cmds.attributeQuery("checkVertexIds", node=node, exists=True))
print("parent of meshEditMode:", cmds.attributeQuery("meshEditMode", node=node, listParent=True))
print("object attrs:", cmds.listAttr(sphere, userDefined=True))
print("connection:", cmds.listConnections(sphere + ".meshEditMode", plugs=True))
node, sphere, on = run(True)
print("edit mode off vtx0:", off)
print("edit mode on  vtx0:", on)
print("same result:", off == on)
print("DONE")
