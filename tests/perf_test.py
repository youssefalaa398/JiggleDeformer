import os
import sys
import json
import maya.standalone
maya.standalone.initialize(name="python")
import maya.cmds as cmds
import maya.mel as mel
import maya.api.OpenMaya as om

tag = os.environ.get("JIGGLE_TAG", "run")
# The Release build, found relative to this file:  <repo>/x64/Release/JiggleDeformer.mll
import os
PLUGIN = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "x64", "Release", "JiggleDeformer.mll")
cmds.loadPlugin(os.path.normpath(PLUGIN))


def run(label, object_attrs, node_attrs):
    cmds.file(new=True, force=True)
    # 400 x 250 subdivisions = about 100,000 vertices
    sphere = cmds.polySphere(name="ball", subdivisionsAxis=400, subdivisionsHeight=250)[0]
    cmds.select(sphere)
    node = mel.eval("createJiggleDeformer()")
    for name in object_attrs:
        cmds.setAttr(sphere + "." + name, object_attrs[name])
    for name in node_attrs:
        cmds.setAttr(node + "." + name, node_attrs[name])

    cmds.setKeyframe(sphere, attribute="translateX", time=1, value=0)
    cmds.setKeyframe(sphere, attribute="translateX", time=20, value=10)
    cmds.setKeyframe(sphere, attribute="translateX", time=40, value=0)

    print(f"=== CONFIG {label} vertices {cmds.polyEvaluate(sphere, vertex=True)} ===")
    sys.stdout.flush()
    for f in range(1, 102):
        cmds.currentTime(f)
        cmds.pointPosition(sphere + ".vtx[0]", world=True)   # pull the mesh so deform() runs

    sel = om.MSelectionList()
    sel.add("ballShape")
    points = om.MFnMesh(sel.getDagPath(0)).getPoints(om.MSpace.kWorld)
    flat = []
    for p in points:
        flat.append([p.x, p.y, p.z])
    path = os.path.join(os.environ["TEMP"], f"jiggle_perf_{label}_{tag}.json")
    with open(path, "w") as f:
        json.dump(flat, f)


run("defaults", {}, {})
run("features", {"volumePreservation": 0.5, "directionalBias": 0.5, "maxDisplacement": 1.0},
    {"foldIterations": 3, "foldCorrection": 0.5})
print("DONE")
