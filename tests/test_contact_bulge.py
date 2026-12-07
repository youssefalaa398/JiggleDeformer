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


def measure(shape):
    sel = om.MSelectionList()
    sel.add(shape)
    fn = om.MFnMesh(sel.getDagPath(0))
    points = fn.getPoints(om.MSpace.kWorld)
    # volume of a closed mesh: sum of signed tetrahedra (origin, triangle)
    counts, verts = fn.getTriangles()
    volume = 0.0
    for t in range(0, len(verts), 3):
        a = om.MVector(points[verts[t]])
        b = om.MVector(points[verts[t + 1]])
        c = om.MVector(points[verts[t + 2]])
        volume += a * (b ^ c) / 6.0
    lowest = min(p.y for p in points)
    widest = max((p.x * p.x + p.z * p.z) ** 0.5 for p in points)
    return abs(volume), lowest, widest


cmds.file(new=True, force=True)
ground = cmds.polyCube(name="ground", width=20, height=10, depth=20)[0]
cmds.move(0, -5, 0, ground)
ball = cmds.polySphere(name="ball", radius=1, subdivisionsAxis=60, subdivisionsHeight=40)[0]
cmds.move(0, 0.6, 0, ball)          # bottom 0.4 into the ground
cmds.select(ball)
node = mel.eval("createJiggleDeformer()")
cmds.setAttr(node + ".jiggleEnable", False)
cmds.select(ground, ball)
jd.add_colliders()
print("object attrs:", cmds.listAttr(ball, userDefined=True))

cmds.setAttr(ball + ".collision", False)
v, low, wide = measure("ballShape")
print(f"no collision        : volume {v:.4f}  lowest {low:+.4f}  widest {wide:.4f}")

cmds.setAttr(ball + ".collision", True)
cmds.setAttr(ball + ".contactBulge", 0.0)
v, low, wide = measure("ballShape")
print(f"collision, bulge 0  : volume {v:.4f}  lowest {low:+.4f}  widest {wide:.4f}")

for amount, spread in [(1.0, 10), (1.0, 3), (1.0, 25), (0.5, 10)]:
    cmds.setAttr(ball + ".contactBulge", amount)
    cmds.setAttr(ball + ".bulgeSpread", spread)
    v, low, wide = measure("ballShape")
    print(f"bulge {amount} spread {spread:2d} : volume {v:.4f}  lowest {low:+.4f}  widest {wide:.4f}")

# jiggle on + collision + bulge: runs without errors
cmds.setAttr(node + ".jiggleEnable", True)
cmds.setKeyframe(ball, attribute="translateY", time=1, value=3)
cmds.setKeyframe(ball, attribute="translateY", time=10, value=0.6)
for f in range(1, 21):
    cmds.currentTime(f)
    cmds.pointPosition(ball + ".vtx[0]", world=True)
v, low, wide = measure("ballShape")
print(f"jiggle on, frame 20 : volume {v:.4f}  lowest {low:+.4f}  widest {wide:.4f}")
print("DONE")
