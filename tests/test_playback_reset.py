import maya.standalone
maya.standalone.initialize(name="python")
import maya.cmds as cmds
import maya.mel as mel

# The Release build, found relative to this file:  <repo>/x64/Release/JiggleDeformer.mll
import os
PLUGIN = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "x64", "Release", "JiggleDeformer.mll")
cmds.loadPlugin(os.path.normpath(PLUGIN))


def build():
    cmds.file(new=True, force=True)
    sphere = cmds.polySphere(name="ball")[0]
    cmds.select(sphere)
    node = mel.eval("createJiggleDeformer()")
    cmds.setKeyframe(sphere, attribute="translateX", time=1, value=0)
    cmds.setKeyframe(sphere, attribute="translateX", time=5, value=10)
    return sphere, node


def offset_from_goal(sphere, node):
    # jiggle offset of vtx[0]: deformed position minus where it would be with envelope 0
    p = cmds.pointPosition(sphere + ".vtx[0]", world=True)
    cmds.setAttr(node + ".envelope", 0)
    g = cmds.pointPosition(sphere + ".vtx[0]", world=True)
    cmds.setAttr(node + ".envelope", 1)
    return abs(p[0] - g[0]) + abs(p[1] - g[1]) + abs(p[2] - g[2])


# 1. Normal playback unchanged
sphere, node = build()
for f in range(1, 12):
    cmds.currentTime(f)
    cmds.pointPosition(sphere + '.vtx[0]', world=True)
print("1. sequential vtx0:", cmds.pointPosition(sphere + ".vtx[0]", world=True))

# 2. Skipped frame, toggle OFF -> reset (no jiggle offset right after the jump)
sphere, node = build()
for f in [1, 2, 3, 4]:
    cmds.currentTime(f)
    cmds.pointPosition(sphere + '.vtx[0]', world=True)
cmds.currentTime(6)
print("2. off, skip 4->6, offset:", offset_from_goal(sphere, node))

print('DONE')

