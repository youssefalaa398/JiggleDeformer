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

    selection = cmds.ls(selection=True)
    if len(selection) == 0:
        cmds.warning("Select one or more objects first.")
        return ""

    # ---- 2. Create the deformer and connect the scene time ----

    node = cmds.deformer(type="jiggleDeformer")[0]
    cmds.connectAttr("time1.outTime", f"{node}.time", force=True)

    # ---- 3. Connect every object to its own perGeometry[i] ----
    # shapes[k] goes into the deformer through  input[indices[k]],
    # so its settings live in  perGeometry[indices[k]].

    shapes  = cmds.deformer(node, query=True, geometry=True)
    indices = cmds.deformer(node, query=True, geometryIndices=True)

    for k in range(len(shapes)):
        shape = shapes[k]
        entry = f"{node}.perGeometry[{indices[k]}]"

        # World matrix: moving the object makes the deformer evaluate again
        cmds.connectAttr(f"{shape}.worldMatrix[0]", f"{entry}.worldMatrix", force=True)

        # The object you select in the viewport is the shape's parent (the transform)
        transform = cmds.listRelatives(shape, parent=True, fullPath=True)[0]

        # Add the attribute to the object (unless it already has it from another deformer),
        # then let it drive the value inside perGeometry[i].
        # Default values match the C++ defaults
        # (kDefaultWeight, kDefaultStiffness, kDefaultDamping, kDefaultDirectionalBias,
        #  kDefaultVolumePreservation, kDefaultMaxDisplacement).

        # Weight
        if not cmds.attributeQuery("jiggleWeight", node=transform, exists=True):
            cmds.addAttr(transform, longName="jiggleWeight", attributeType="float",
                         minValue=0.0, maxValue=1.0, defaultValue=1.0, keyable=True)
        cmds.connectAttr(f"{transform}.jiggleWeight", f"{entry}.weight", force=True)

        # Stiffness
        if not cmds.attributeQuery("jiggleStiffness", node=transform, exists=True):
            cmds.addAttr(transform, longName="jiggleStiffness", attributeType="float",
                         minValue=0.0, maxValue=1.0, defaultValue=0.5, keyable=True)
        cmds.connectAttr(f"{transform}.jiggleStiffness", f"{entry}.stiffness", force=True)

        # Damping
        if not cmds.attributeQuery("jiggleDamping", node=transform, exists=True):
            cmds.addAttr(transform, longName="jiggleDamping", attributeType="float",
                         minValue=0.0, maxValue=1.0, defaultValue=0.3, keyable=True)
        cmds.connectAttr(f"{transform}.jiggleDamping", f"{entry}.damping", force=True)

        # Directional bias:  + resists sinking in,  - resists bulging out,  0 = no bias
        if not cmds.attributeQuery("directionalBias", node=transform, exists=True):
            cmds.addAttr(transform, longName="directionalBias", attributeType="float",
                         minValue=-1.0, maxValue=1.0, defaultValue=0.0, keyable=True)
        cmds.connectAttr(f"{transform}.directionalBias", f"{entry}.directionalBias", force=True)

        # Volume preservation:  0 = unchanged,  1 = no in/out motion (the surface only slides)
        if not cmds.attributeQuery("volumePreservation", node=transform, exists=True):
            cmds.addAttr(transform, longName="volumePreservation", attributeType="float",
                         minValue=0.0, maxValue=1.0, defaultValue=0.0, keyable=True)
        cmds.connectAttr(f"{transform}.volumePreservation", f"{entry}.volumePreservation", force=True)

        # Max displacement: the furthest a point may get from its goal (scene units), 0 = no limit
        if not cmds.attributeQuery("maxDisplacement", node=transform, exists=True):
            cmds.addAttr(transform, longName="maxDisplacement", attributeType="float",
                         minValue=0.0, softMaxValue=10.0, defaultValue=3.0, keyable=True)
        cmds.connectAttr(f"{transform}.maxDisplacement", f"{entry}.maxDisplacement", force=True)

        # Mesh edit mode: turn on while editing this object's mesh / deformer membership
        if not cmds.attributeQuery("meshEditMode", node=transform, exists=True):
            cmds.addAttr(transform, longName="meshEditMode", attributeType="bool",
                         defaultValue=False, keyable=True)
        cmds.connectAttr(f"{transform}.meshEditMode", f"{entry}.meshEditMode", force=True)

        # Collision: on = this object collides with every collider of the deformer
        if not cmds.attributeQuery("collision", node=transform, exists=True):
            cmds.addAttr(transform, longName="collision", attributeType="bool",
                         defaultValue=True, keyable=True)
        cmds.connectAttr(f"{transform}.collision", f"{entry}.collision", force=True)

        # Collision offset: how far the surface stays from the colliders (a thickness)
        if not cmds.attributeQuery("collisionOffset", node=transform, exists=True):
            cmds.addAttr(transform, longName="collisionOffset", attributeType="float",
                         minValue=0.0, softMaxValue=1.0, defaultValue=0.0, keyable=True)
        cmds.connectAttr(f"{transform}.collisionOffset", f"{entry}.collisionOffset", force=True)

        # Contact bulge: how much of the volume pushed in comes back out around the contact
        if not cmds.attributeQuery("contactBulge", node=transform, exists=True):
            cmds.addAttr(transform, longName="contactBulge", attributeType="float",
                         minValue=0.0, softMaxValue=2.0, defaultValue=1.0, keyable=True)
        cmds.connectAttr(f"{transform}.contactBulge", f"{entry}.contactBulge", force=True)

        # Bulge spread: how far the bulge spreads from the contact (rings of neighbours)
        if not cmds.attributeQuery("bulgeSpread", node=transform, exists=True):
            cmds.addAttr(transform, longName="bulgeSpread", attributeType="long",
                         minValue=1, softMaxValue=50, defaultValue=10, keyable=True)
        cmds.connectAttr(f"{transform}.bulgeSpread", f"{entry}.bulgeSpread", force=True)

    # ---- 4. Select the new deformer so its global settings show up ----

    cmds.select(node, replace=True)
    return node


def add_colliders(node="", colliders=None):
    """
    Adds collider meshes to a jiggleDeformer.  Returns the colliders that were added.

    node       the jiggleDeformer.  If empty, it is found from the selection: a selected
               jiggleDeformer, or the jiggleDeformer of a selected object it deforms.
    colliders  the objects to collide against.  If None, every other selected object.

    Each collider's  worldMesh[0]  is connected to the next free  colliderMeshes[i],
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

    connected = cmds.listConnections(f"{node}.colliderMeshes", source=True, destination=False,
                                     shapes=True) or []
    connected_long = cmds.ls(connected, long=True)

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
        shapes = cmds.listRelatives(collider, shapes=True, noIntermediate=True,
                                    type="mesh", fullPath=True) or []
        if cmds.nodeType(collider) == "mesh":
            shapes = cmds.ls(collider, long=True)

        for shape in shapes:
            # Deformed by this node (often selected just to find the deformer): skip it
            if shape in deformed_long:
                continue
            if shape in connected_long:
                continue

            cmds.connectAttr(f"{shape}.worldMesh[0]", f"{node}.colliderMeshes[{next_index}]")
            connected_long.append(shape)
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

    shapes_to_remove = []
    for collider in colliders:
        shapes = cmds.listRelatives(collider, shapes=True, noIntermediate=True,
                                    type="mesh", fullPath=True) or []
        if cmds.nodeType(collider) == "mesh":
            shapes = cmds.ls(collider, long=True)
        for shape in shapes:
            shapes_to_remove.append(shape)

    # ---- 3. Disconnect them and remove their element ----

    used_indices = cmds.getAttr(f"{node}.colliderMeshes", multiIndices=True) or []
    for index in used_indices:
        plug = f"{node}.colliderMeshes[{index}]"
        sources = cmds.listConnections(plug, source=True, destination=False, shapes=True) or []
        sources_long = cmds.ls(sources, long=True)
        for source in sources_long:
            if source in shapes_to_remove:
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
