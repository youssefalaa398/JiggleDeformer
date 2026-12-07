import maya.standalone
maya.standalone.initialize(name="python")
import maya.cmds as cmds
import maya.mel as mel
import maya.api.OpenMaya as om

# The Release build, found relative to this file:  <repo>/x64/Release/JiggleDeformer.mll
import os
PLUGIN = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "x64", "Release", "JiggleDeformer.mll")
cmds.loadPlugin(os.path.normpath(PLUGIN))
import __main__
jd = __main__.jiggle_deformer


def lowest_y(shape):
    sel = om.MSelectionList()
    sel.add(shape)
    points = om.MFnMesh(sel.getDagPath(0)).getPoints(om.MSpace.kWorld)
    lowest = 1e9
    for p in points:
        lowest = min(lowest, p.y)
    return lowest


def build(jiggle_on):
    cmds.file(new=True, force=True)
    # Ground: a big flat box whose top is at y = 0
    ground = cmds.polyCube(name="ground", width=20, height=10, depth=20)[0]
    cmds.move(0, -5, 0, ground)
    # Ball, radius 1, starting above the ground and pushed 0.5 into it at frame 10
    ball = cmds.polySphere(name="ball", radius=1, subdivisionsAxis=40, subdivisionsHeight=30)[0]
    cmds.select(ball)
    node = mel.eval("createJiggleDeformer()")
    cmds.setAttr(node + ".jiggleEnable", jiggle_on)
    cmds.setKeyframe(ball, attribute="translateY", time=1, value=3)
    cmds.setKeyframe(ball, attribute="translateY", time=10, value=0.5)
    # Far away collider: must be skipped by the bounding-box check
    far = cmds.polyCube(name="farBox")[0]
    cmds.move(100, 0, 0, far)
    cmds.select(ground, far, ball)
    added = jd.add_colliders()
    return node, ball, added


# 1. Contact only (jiggle off)
node, ball, added = build(False)
print("added colliders:", [a.split("|")[-1] for a in added])
print("object attrs:", cmds.listAttr(ball, userDefined=True))
for f in range(1, 11):
    cmds.currentTime(f)
    cmds.pointPosition(ball + ".vtx[0]", world=True)
print(f"1. jiggle off, collision on : lowest point at frame 10 = {lowest_y('ballShape'):+.4f}  (would be -0.5 without collision)")

cmds.setAttr(ball + ".collisionOffset", 0.1)
print(f"   collision offset 0.1      : lowest point = {lowest_y('ballShape'):+.4f}")

cmds.setAttr(ball + ".collision", False)
print(f"   collision off on object   : lowest point = {lowest_y('ballShape'):+.4f}")

# scrubbing backwards works (stateless)
cmds.setAttr(ball + ".collision", True)
cmds.setAttr(ball + ".collisionOffset", 0.0)
cmds.currentTime(9)
cmds.currentTime(10)
print(f"   scrub 10 -> 9 -> 10       : lowest point = {lowest_y('ballShape'):+.4f}")

# 2. Jiggle on + collision
node, ball, added = build(True)
worst = 1e9
for f in range(1, 31):
    cmds.currentTime(f)
    worst = min(worst, lowest_y("ballShape"))
print(f"2. jiggle on,  collision on : lowest point over 30 frames = {worst:+.4f}")

# 3. Remove the colliders
cmds.select(cmds.ls("ground"), ball)
jd.remove_colliders()
print("3. colliders left after remove:", cmds.getAttr(node + ".colliderMeshes", multiIndices=True))
cmds.currentTime(1)
cmds.currentTime(2)
print("DONE")

