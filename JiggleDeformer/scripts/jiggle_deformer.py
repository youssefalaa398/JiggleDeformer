"""
Python tools for the jiggleDeformer node.

The plug-in loads this file automatically (see pluginMain.cpp),
and the build copies it next to JiggleDeformer.mll.

Use in Maya:
    Create the deformer:   select the objects to deform, then
        Python:  jiggle_deformer.create_jiggle_deformer()
        MEL:     createJiggleDeformer();

    Add colliders:         select the colliders (and the deformer, or an object it deforms), then
        Python:  jiggle_deformer.add_colliders()

    Collide with every mesh in the scene:
        Python:  jiggle_deformer.add_all_scene_meshes("jiggleDeformer1")

    Remove colliders:      select the colliders, then
        Python:  jiggle_deformer.remove_colliders()
"""

import maya.cmds as cmds
import maya.api.OpenMaya as om


# Transform control, node attribute, Maya type, and creation options.
_CONTROLS = (
    ("jiggleWeight", "weight", "float", dict(minValue=0.0, maxValue=1.0, defaultValue=1.0)),
    ("jiggleStiffness", "stiffness", "float", dict(minValue=0.0, maxValue=1.0, defaultValue=0.5)),
    ("jiggleDamping", "damping", "float", dict(minValue=0.0, maxValue=1.0, defaultValue=0.3)),
    ("directionalBias", "directionalBias", "float", dict(minValue=-1.0, maxValue=1.0, defaultValue=0.0)),
    ("volumePreservation", "volumePreservation", "float", dict(minValue=0.0, maxValue=1.0, defaultValue=0.0)),
    ("maxDisplacement", "maxDisplacement", "float", dict(minValue=0.0, softMaxValue=10.0, defaultValue=3.0)),
    ("meshEditMode", "meshEditMode", "bool", dict(defaultValue=False)),
    ("collision", "collision", "bool", dict(defaultValue=True)),
    ("collisionOffset", "collisionOffset", "float", dict(minValue=0.0, softMaxValue=1.0, defaultValue=0.0)),
    ("contactBulge", "contactBulge", "float", dict(minValue=0.0, softMaxValue=2.0, defaultValue=1.0)),
    ("bulgeSpread", "bulgeSpread", "long", dict(minValue=1, softMaxValue=50, defaultValue=10)),
)


def _dag_path(name):
    selection = om.MSelectionList()
    selection.add(name)
    return selection.getDagPath(0)


def _shapes(item, mesh_only=False):
    if cmds.objectType(item, isAType="shape"):
        if not mesh_only or cmds.nodeType(item) == "mesh":
            return cmds.ls(item, long=True) or []
        return []
    options = {"type": "mesh"} if mesh_only else {}
    return cmds.listRelatives(item, shapes=True, noIntermediate=True, fullPath=True, **options) or []


def create_jiggle_deformer():
    """
    Creates a jiggleDeformer on the selected objects and returns its name.

    For every selected object it also:
      - connects the object's world matrix, so moving the object updates the jiggle
      - adds  Jiggle Weight / Jiggle Stiffness / Jiggle Damping / Directional Bias /
        Volume Preservation / Max Displacement / Mesh Edit Mode / Collision /
        Collision Offset / Contact Bulge / Bulge Spread  to the object's Channel Box.
        Each one drives that object's own  perGeometry[i]  value on the deformer.
    """

    # ---- 1. Check the selection ----

    selection = cmds.ls(selection=True, long=True, objectsOnly=True)
    if not selection:
        cmds.warning("Select one or more objects first.")
        return ""

    selected_paths = {}
    for item in selection:
        for shape in _shapes(item):
            path = _dag_path(shape)
            transform = path.fullPathName().rsplit("|", 1)[0]
            key = om.MFnDependencyNode(path.node()).uuid().asString()
            if key in selected_paths and selected_paths[key].fullPathName() != path.fullPathName():
                cmds.warning("Select one instance per shape when creating JiggleDeformer.")
                return ""
            selected_paths[key] = path
            for control, _, kind, _ in _CONTROLS:
                if (cmds.attributeQuery(control, node=transform, exists=True)
                        and cmds.getAttr(f"{transform}.{control}", type=True) != kind):
                    cmds.warning(f"{transform}.{control} must be of type {kind}.")
                    return ""

    cmds.undoInfo(openChunk=True, chunkName="Create JiggleDeformer")
    try:
        node = cmds.deformer(type="jiggleDeformer")[0]
        cmds.connectAttr("time1.outTime", f"{node}.time", force=True)
        shapes = cmds.deformer(node, query=True, geometry=True)
        indices = cmds.deformer(node, query=True, geometryIndices=True)

        for shape, index in zip(shapes, indices):
            query_path = _dag_path(shape)
            key = om.MFnDependencyNode(query_path.node()).uuid().asString()
            path = selected_paths.get(key, query_path)
            shape = path.fullPathName()
            transform = shape.rsplit("|", 1)[0]
            entry = f"{node}.perGeometry[{index}]"
            cmds.connectAttr(f"{shape}.worldMatrix[{path.instanceNumber()}]", f"{entry}.worldMatrix")
            # Stacked deformers deliberately share compatible controls on the transform.
            for control, attribute, kind, options in _CONTROLS:
                if not cmds.attributeQuery(control, node=transform, exists=True):
                    cmds.addAttr(transform, longName=control, attributeType=kind, keyable=True, **options)
                cmds.connectAttr(f"{transform}.{control}", f"{entry}.{attribute}")

        cmds.select(node, replace=True)
        return node
    finally:
        cmds.undoInfo(closeChunk=True)


def add_colliders(node="", colliders=None):
    """
    Adds collider meshes to a jiggleDeformer.  Returns the colliders that were added.

    node       the jiggleDeformer.  If empty, it is found from the selection: a selected
               jiggleDeformer, or the jiggleDeformer of a selected object it deforms.
    colliders  the objects to collide against.  If None, every other selected object.

    Each collider's  worldMesh[instance]  is connected to the next free  colliderMeshes[i],
    so the node gets it already in world space, updated every frame.
    Objects the deformer deforms are never added (they would depend on themselves).
    """

    # ---- 1. Find the deformer and the colliders from the selection ----

    selection = cmds.ls(selection=True, long=True)

    if node == "":
        node = find_jiggle_deformer(selection)
        if node == "":
            cmds.warning("Select a jiggleDeformer, or an object it deforms, with the colliders.")
            return []

    if colliders is None:
        colliders = selection

    # ---- 2. Shapes the deformer deforms: these can not be colliders ----

    deformed_shapes = cmds.deformer(node, query=True, geometry=True) or []
    deformed_long = cmds.ls(deformed_shapes, long=True)

    # ---- 3. Shapes already connected, and the next free index ----

    deformed_ids = {om.MFnDependencyNode(_dag_path(shape).node()).uuid().asString()
                    for shape in deformed_long}

    used_indices = cmds.getAttr(f"{node}.colliderMeshes", multiIndices=True) or []
    next_index = 0
    for index in used_indices:
        if index >= next_index:
            next_index = index + 1

    # ---- 4. Connect each collider ----

    added = []
    for collider in colliders:
        if cmds.nodeType(collider) == "jiggleDeformer":
            continue

        # The visible mesh shape of this object (not the hidden "Orig" shape)
        for shape in _shapes(collider, mesh_only=True):
            path = _dag_path(shape)
            if om.MFnDependencyNode(path.node()).uuid().asString() in deformed_ids:
                continue
            source = f"{shape}.worldMesh[{path.instanceNumber()}]"
            if any(cmds.isConnected(source, f"{node}.colliderMeshes[{i}]") for i in used_indices):
                continue

            cmds.connectAttr(source, f"{node}.colliderMeshes[{next_index}]")
            used_indices.append(next_index)
            added.append(shape)
            next_index = next_index + 1

    print(f"{node}: added {len(added)} collider(s).")
    return added


def add_all_scene_meshes(node):
    """
    Adds every mesh in the scene as a collider of the jiggleDeformer 'node',
    except the objects it deforms.  Returns the colliders that were added.

    Colliders far away from the deformed objects cost almost nothing (the node skips
    them with a bounding box check), but every connected mesh is still evaluated by
    Maya each frame, so avoid this on very heavy scenes.
    """

    all_meshes = cmds.ls(type="mesh", noIntermediate=True, long=True) or []
    return add_colliders(node, all_meshes)


def remove_colliders(node="", colliders=None):
    """
    Disconnects colliders from a jiggleDeformer.  Same selection rules as add_colliders().
    """

    # ---- 1. Find the deformer and the colliders from the selection ----

    selection = cmds.ls(selection=True, long=True)

    if node == "":
        node = find_jiggle_deformer(selection)
        if node == "":
            cmds.warning("Select a jiggleDeformer, or an object it deforms, with the colliders.")
            return

    if colliders is None:
        colliders = selection

    # ---- 2. The shapes to remove ----

    sources = []
    for collider in colliders:
        for shape in _shapes(collider, mesh_only=True):
            path = _dag_path(shape)
            sources.append(f"{shape}.worldMesh[{path.instanceNumber()}]")

    for index in cmds.getAttr(f"{node}.colliderMeshes", multiIndices=True) or []:
        plug = f"{node}.colliderMeshes[{index}]"
        if any(cmds.isConnected(source, plug) for source in sources):
            cmds.removeMultiInstance(plug, b=True)


def find_jiggle_deformer(selection):
    """
    Returns the jiggleDeformer among the selection: a selected jiggleDeformer node,
    or the jiggleDeformer in the history of a selected object.  "" if none.
    """

    for item in selection:
        if cmds.nodeType(item) == "jiggleDeformer":
            return item

    for item in selection:
        history = cmds.listHistory(item, pruneDagObjects=True) or []
        for node in history:
            if cmds.nodeType(node) == "jiggleDeformer":
                return node

    return ""
