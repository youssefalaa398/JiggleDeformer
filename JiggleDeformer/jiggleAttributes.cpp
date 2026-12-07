#include "jiggleDeformer.h"

#include "constants.h"

#include <maya/MFnNumericAttribute.h>
#include <maya/MFnUnitAttribute.h>
#include <maya/MFnMatrixAttribute.h>
#include <maya/MFnCompoundAttribute.h>
#include <maya/MFnTypedAttribute.h>


// =============================================================================
//  Attributes of the node: definitions and setup (initialize)
// =============================================================================

MObject JiggleDeformer::aEnable;
MObject JiggleDeformer::aJiggleEnable;
MObject JiggleDeformer::aColliderMeshes;
MObject JiggleDeformer::aTime;
MObject JiggleDeformer::aStartFrame;
MObject JiggleDeformer::aStiffnessMagnitude;
MObject JiggleDeformer::aDampingMagnitude;
MObject JiggleDeformer::aFoldCorrection;
MObject JiggleDeformer::aFoldIterations;
MObject JiggleDeformer::aPerGeometry;
MObject JiggleDeformer::aWeight;
MObject JiggleDeformer::aStiffness;
MObject JiggleDeformer::aDamping;
MObject JiggleDeformer::aDirectionalBias;
MObject JiggleDeformer::aVolumePreservation;
MObject JiggleDeformer::aMaxDisplacement;
MObject JiggleDeformer::aMeshEditMode;
MObject JiggleDeformer::aCollision;
MObject JiggleDeformer::aCollisionOffset;
MObject JiggleDeformer::aContactBulge;
MObject JiggleDeformer::aBulgeSpread;
MObject JiggleDeformer::aStiffnessMap;
MObject JiggleDeformer::aDampingMap;
MObject JiggleDeformer::aJiggleMap;
MObject JiggleDeformer::aContactMap;
MObject JiggleDeformer::aWorldMatrix;


MStatus JiggleDeformer::initialize()
{
    MFnNumericAttribute  nAttr;
    MFnUnitAttribute     uAttr;
    MFnMatrixAttribute   mAttr;
    MFnCompoundAttribute cAttr;
    MFnTypedAttribute    tAttr;

    // ---- Global attributes ----

    aEnable = nAttr.create("enable", "ena", MFnNumericData::kBoolean, true);
    nAttr.setKeyable(true);
    CHECK_MSTATUS_AND_RETURN_IT(addAttribute(aEnable));
    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(aEnable, outputGeom));

    // The jiggle simulation on/off.  Off: no simulation and no time needed; with collision
    // on, the node works as a pure contact deformer.  The jiggle starts fresh when turned back on.
    aJiggleEnable = nAttr.create("jiggleEnable", "jen", MFnNumericData::kBoolean, true);
    nAttr.setKeyable(true);
    CHECK_MSTATUS_AND_RETURN_IT(addAttribute(aJiggleEnable));
    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(aJiggleEnable, outputGeom));

    // The meshes to collide against, one per element, connected from each collider's
    // worldMesh[0] (so they are already in world space).  Set up by the Python tool.
    // Hidden: internal connections, no need to show them in the Attribute Editor.
    aColliderMeshes = tAttr.create("colliderMeshes", "cmsh", MFnData::kMesh);
    tAttr.setArray(true);
    tAttr.setHidden(true);
    CHECK_MSTATUS_AND_RETURN_IT(addAttribute(aColliderMeshes));
    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(aColliderMeshes, outputGeom));

    aTime = uAttr.create("time", "tm", MFnUnitAttribute::kTime, 0.0);
    CHECK_MSTATUS_AND_RETURN_IT(addAttribute(aTime));
    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(aTime, outputGeom));

    aStartFrame = nAttr.create("startFrame", "sf", MFnNumericData::kDouble, 1.0);
    nAttr.setKeyable(true);
    CHECK_MSTATUS_AND_RETURN_IT(addAttribute(aStartFrame));
    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(aStartFrame, outputGeom));

    // Overall multipliers on top of every geometry's stiffness / damping.
    // The slider goes 0-1, but higher values can be typed in.
    aStiffnessMagnitude = nAttr.create("stiffnessMagnitude", "stfm", MFnNumericData::kFloat, 1.0);
    nAttr.setKeyable(true);
    nAttr.setMin(0.0);
    nAttr.setSoftMax(1.0);
    CHECK_MSTATUS_AND_RETURN_IT(addAttribute(aStiffnessMagnitude));
    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(aStiffnessMagnitude, outputGeom));

    aDampingMagnitude = nAttr.create("dampingMagnitude", "dmpm", MFnNumericData::kFloat, 1.0);
    nAttr.setKeyable(true);
    nAttr.setMin(0.0);
    nAttr.setSoftMax(1.0);
    CHECK_MSTATUS_AND_RETURN_IT(addAttribute(aDampingMagnitude));
    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(aDampingMagnitude, outputGeom));

    // How strongly a folded (flipped) face is pulled back toward the goal, per iteration.
    aFoldCorrection = nAttr.create("foldCorrection", "fcor", MFnNumericData::kFloat, 0.0);
    nAttr.setKeyable(true);
    nAttr.setMin(0.0);
    nAttr.setMax(1.0);
    CHECK_MSTATUS_AND_RETURN_IT(addAttribute(aFoldCorrection));
    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(aFoldCorrection, outputGeom));

    // How many times per frame the folds are checked and fixed.
    // 0 = off (the default): turn it on only if faces flip on a mesh.
    aFoldIterations = nAttr.create("foldIterations", "fitr", MFnNumericData::kInt, 0);
    nAttr.setKeyable(true);
    nAttr.setMin(0);
    nAttr.setSoftMax(10);
    CHECK_MSTATUS_AND_RETURN_IT(addAttribute(aFoldIterations));
    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(aFoldIterations, outputGeom));

    // ---- Per geometry: sliders ----

    aWeight = nAttr.create("weight", "pgw", MFnNumericData::kFloat, kDefaultWeight);
    nAttr.setKeyable(true);
    nAttr.setMin(0.0);
    nAttr.setMax(1.0);

    aStiffness = nAttr.create("stiffness", "stf", MFnNumericData::kFloat, kDefaultStiffness);
    nAttr.setKeyable(true);
    nAttr.setMin(0.0);
    nAttr.setMax(1.0);

    aDamping = nAttr.create("damping", "dmp", MFnNumericData::kFloat, kDefaultDamping);
    nAttr.setKeyable(true);
    nAttr.setMin(0.0);
    nAttr.setMax(1.0);

    // Which way this object's surface resists the jiggle, along its normal:
    //   + = resists sinking in,   - = resists bulging out,   0 = no bias.
    // The further a point moves the resisted way, the harder it is held back.
    aDirectionalBias = nAttr.create("directionalBias", "dbia", MFnNumericData::kFloat, kDefaultDirectionalBias);
    nAttr.setKeyable(true);
    nAttr.setMin(-1.0);
    nAttr.setMax(1.0);

    // How much of the in/out motion (along the normal) is removed from this object's jiggle,
    // every simulation step:
    //   0 = none (unchanged),   1 = all: the surface only slides, it never inflates or deflates.
    aVolumePreservation = nAttr.create("volumePreservation", "vprs", MFnNumericData::kFloat, kDefaultVolumePreservation);
    nAttr.setKeyable(true);
    nAttr.setMin(0.0);
    nAttr.setMax(1.0);

    // The furthest a point of this object may get from its goal, in scene units (cm by default).
    // 0 = no limit.  A safety for very fast motion.
    aMaxDisplacement = nAttr.create("maxDisplacement", "mxd", MFnNumericData::kFloat, kDefaultMaxDisplacement);
    nAttr.setKeyable(true);
    nAttr.setMin(0.0);
    nAttr.setSoftMax(10.0);

    // Mesh edit mode: turn it on while editing this object's mesh or which of its vertices
    // the deformer affects, off again when done.  While on, every vertex id is checked on
    // every evaluation, to catch edits that keep the same number of vertices.  Default off.
    aMeshEditMode = nAttr.create("meshEditMode", "mem", MFnNumericData::kBoolean, false);
    nAttr.setKeyable(true);

    // Collision on/off for this object: on = it collides with every collider of the
    // deformer, off = it ignores them all.
    aCollision = nAttr.create("collision", "col", MFnNumericData::kBoolean, true);
    nAttr.setKeyable(true);

    // How far this object's surface stays from the colliders (a thickness), in scene units.
    aCollisionOffset = nAttr.create("collisionOffset", "coff", MFnNumericData::kFloat, kDefaultCollisionOffset);
    nAttr.setKeyable(true);
    nAttr.setMin(0.0);
    nAttr.setSoftMax(1.0);

    // Squash around the contact: how much of the volume pushed in by the collision
    // comes back out around it.  1 = all of it (the volume stays the same), 0 = none.
    // Only costs anything on frames where something touches.
    aContactBulge = nAttr.create("contactBulge", "cblg", MFnNumericData::kFloat, kDefaultContactBulge);
    nAttr.setKeyable(true);
    nAttr.setMin(0.0);
    nAttr.setSoftMax(2.0);

    // How far the bulge spreads from the contact: each pass reaches one ring of
    // neighbouring vertices further.  More passes = wider, softer bulge.
    aBulgeSpread = nAttr.create("bulgeSpread", "bspr", MFnNumericData::kInt, kDefaultBulgeSpread);
    nAttr.setKeyable(true);
    nAttr.setMin(1);
    nAttr.setSoftMax(50);

    // ---- Per geometry: paintable maps (one float per vertex) ----

    aStiffnessMap = nAttr.create("stiffnessMap", "smap", MFnNumericData::kFloat, 1.0);
    nAttr.setArray(true);
    nAttr.setUsesArrayDataBuilder(true);
    nAttr.setMin(0.0);
    nAttr.setMax(1.0);

    aDampingMap = nAttr.create("dampingMap", "dmap", MFnNumericData::kFloat, 1.0);
    nAttr.setArray(true);
    nAttr.setUsesArrayDataBuilder(true);
    nAttr.setMin(0.0);
    nAttr.setMax(1.0);

    // How much jiggle each vertex shows (only the jiggle, not the collision).
    // Multiplies the object's Jiggle Weight.
    aJiggleMap = nAttr.create("jiggleMap", "jmap", MFnNumericData::kFloat, 1.0);
    nAttr.setArray(true);
    nAttr.setUsesArrayDataBuilder(true);
    nAttr.setMin(0.0);
    nAttr.setMax(1.0);

    // Where collision (and the contact bulge) may move each vertex:
    // 1 = fully pushed out of colliders, 0 = goes through them.
    aContactMap = nAttr.create("contactMap", "cmap", MFnNumericData::kFloat, 1.0);
    nAttr.setArray(true);
    nAttr.setUsesArrayDataBuilder(true);
    nAttr.setMin(0.0);
    nAttr.setMax(1.0);

    // ---- Per geometry: world matrix of the object ----
    // Connected from  shape.worldMatrix[0]  so that moving the object
    // makes Maya call deform(), even when the frame does not change.

    aWorldMatrix = mAttr.create("worldMatrix", "pgwm");
    mAttr.setHidden(true);   // internal connection; also avoids a Maya 2026 Attribute Editor bug with matrices in compound arrays

    // ---- Per geometry: the parent compound ----
    // Only the compound is added with addAttribute(), its children are added with it.

    aPerGeometry = cAttr.create("perGeometry", "pg");
    cAttr.setArray(true);
    cAttr.setUsesArrayDataBuilder(true);
    cAttr.addChild(aWeight);
    cAttr.addChild(aStiffness);
    cAttr.addChild(aDamping);
    cAttr.addChild(aDirectionalBias);
    cAttr.addChild(aVolumePreservation);
    cAttr.addChild(aMaxDisplacement);
    cAttr.addChild(aMeshEditMode);
    cAttr.addChild(aCollision);
    cAttr.addChild(aCollisionOffset);
    cAttr.addChild(aContactBulge);
    cAttr.addChild(aBulgeSpread);
    cAttr.addChild(aStiffnessMap);
    cAttr.addChild(aDampingMap);
    cAttr.addChild(aJiggleMap);
    cAttr.addChild(aContactMap);
    cAttr.addChild(aWorldMatrix);
    CHECK_MSTATUS_AND_RETURN_IT(addAttribute(aPerGeometry));

    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(aPerGeometry,        outputGeom));
    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(aWeight,             outputGeom));
    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(aStiffness,          outputGeom));
    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(aDamping,            outputGeom));
    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(aDirectionalBias,    outputGeom));
    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(aVolumePreservation, outputGeom));
    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(aMaxDisplacement,    outputGeom));
    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(aMeshEditMode,       outputGeom));
    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(aCollision,          outputGeom));
    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(aCollisionOffset,    outputGeom));
    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(aContactBulge,       outputGeom));
    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(aBulgeSpread,        outputGeom));
    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(aStiffnessMap,       outputGeom));
    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(aDampingMap,         outputGeom));
    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(aJiggleMap,          outputGeom));
    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(aContactMap,         outputGeom));
    CHECK_MSTATUS_AND_RETURN_IT(attributeAffects(aWorldMatrix,        outputGeom));

    return MS::kSuccess;
}
