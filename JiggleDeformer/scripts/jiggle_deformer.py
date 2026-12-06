"""
Python tools for the jiggleDeformer node.

The plug-in loads this file automatically (see pluginMain.cpp),
and the build copies it next to JiggleDeformer.mll.

Use in Maya:
    Python:  jiggle_deformer.create_jiggle_deformer()
    MEL:     createJiggleDeformer();
"""

import maya.cmds as cmds


def create_jiggle_deformer():
    """
    Creates a jiggleDeformer on the selected objects and returns its name.

    For every selected object it also:
      - connects the object's world matrix, so moving the object updates the jiggle
      - adds  Jiggle Weight / Jiggle Stiffness / Jiggle Damping / Directional Bias /
        Volume Preservation / Max Displacement / Mesh Edit Mode  to the object's Channel Box.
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

    # ---- 4. Select the new deformer so its global settings show up ----

    cmds.select(node, replace=True)
    return node
