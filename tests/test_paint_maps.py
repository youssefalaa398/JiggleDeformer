"""
Checks that each painted map / slider controls only its own effect:
    weights (Maya's)  -> everything
    contactMap        -> only the collision
    jiggleMap         -> only the jiggle
    Jiggle Weight     -> only the jiggle (it used to weaken the collision too)
"""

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


def world_points(shape):
    sel = om.MSelectionList()
    sel.add(shape)
    return om.MFnMesh(sel.getDagPath(0)).getPoints(om.MSpace.kWorld)


def lowest(shape):
    return min(p.y for p in world_points(shape))


def paint(node, attribute, count, value):
    """Sets every vertex of a painted map to 'value'."""
    values = [value] * count
    cmds.setAttr(f"{node}.{attribute}[0:{count - 1}]", *values, size=count)


def build():
    cmds.file(new=True, force=True)
    ground = cmds.polyCube(name="ground", width=20, height=10, depth=20)[0]
    cmds.move(0, -5, 0, ground)
    ball = cmds.polySphere(name="ball", radius=1, subdivisionsAxis=40, subdivisionsHeight=30)[0]
    cmds.select(ball)
    node = mel.eval("createJiggleDeformer()")
    cmds.select(ground, ball)
    jd.add_colliders()
    count = cmds.polyEvaluate(ball, vertex=True)
    return node, ball, count


# ---- Contact map: only the collision (jiggle off) ----

node, ball, count = build()
cmds.setAttr(node + ".jiggleEnable", False)
cmds.setAttr(ball + ".contactBulge", 0.0)
cmds.move(0, 0.6, 0, ball)                       # bottom 0.4 into the ground

print(f"contact map 1   : lowest {lowest('ballShape'):+.4f}   (expected  0.0: pushed out)")
paint(node, "perGeometry[0].contactMap", count, 0.5)
print(f"contact map 0.5 : lowest {lowest('ballShape'):+.4f}   (expected -0.2: half way)")
paint(node, "perGeometry[0].contactMap", count, 0.0)
print(f"contact map 0   : lowest {lowest('ballShape'):+.4f}   (expected -0.4: goes through)")
paint(node, "perGeometry[0].contactMap", count, 1.0)

# ---- Jiggle Weight slider no longer weakens the collision ----

cmds.setAttr(ball + ".jiggleWeight", 0.0)
print(f"jiggle weight 0 : lowest {lowest('ballShape'):+.4f}   (expected  0.0: collision unaffected)")
cmds.setAttr(ball + ".jiggleWeight", 1.0)

# ---- Maya's weights: everything ----

paint(node, "weightList[0].weights", count, 0.0)
print(f"weights 0       : lowest {lowest('ballShape'):+.4f}   (expected -0.4: deformer does nothing)")
paint(node, "weightList[0].weights", count, 1.0)

# ---- Jiggle map: only the jiggle (ball moving sideways, no ground contact) ----

def largest_jiggle(jiggle_map_value):
    node, ball, count = build()
    cmds.setAttr(ball + ".collision", False)
    paint(node, "perGeometry[0].jiggleMap", count, jiggle_map_value)
    cmds.setKeyframe(ball, attribute="translateX", time=1, value=0)
    cmds.setKeyframe(ball, attribute="translateX", time=5, value=10)
    cmds.setKeyframe(ball, attribute="translateY", time=1, value=3)
    for f in range(1, 9):
        cmds.currentTime(f)
        cmds.pointPosition(ball + ".vtx[0]", world=True)
    result = world_points("ballShape")
    cmds.setAttr(node + ".envelope", 0)
    rest = world_points("ballShape")
    cmds.setAttr(node + ".envelope", 1)
    return max((result[k] - rest[k]).length() for k in range(len(rest)))

print(f"jiggle map 1    : largest jiggle {largest_jiggle(1.0):.4f}")
print(f"jiggle map 0.5  : largest jiggle {largest_jiggle(0.5):.4f}   (expected half of the above)")
print(f"jiggle map 0    : largest jiggle {largest_jiggle(0.0):.4f}   (expected 0)")
print("DONE")
