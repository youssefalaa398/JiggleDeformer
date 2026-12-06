#include "jiggleDeformer.h"

#include <maya/MFnNumericAttribute.h>
#include <maya/MFnUnitAttribute.h>
#include <maya/MFnMatrixAttribute.h>
#include <maya/MFnCompoundAttribute.h>
#include <maya/MFnMesh.h>
#include <maya/MItGeometry.h>
#include <maya/MDataBlock.h>
#include <maya/MDataHandle.h>
#include <maya/MArrayDataHandle.h>
#include <maya/MMatrix.h>
#include <maya/MTime.h>
#include <maya/MPlug.h>
#include <maya/MPlugArray.h>

#include <algorithm>
#include <cmath>
// TIMING (performance test): uncomment every "TIMING" line in this file to measure again
// #include <chrono>
// #include <cstdio>

// Write  clamp, map ...  instead of  std::clamp, std::map ...
using namespace std;


// 0x00000 - 0x7ffff is Autodesk's range for local/internal plugins.
// Register a unique block with Autodesk before distributing the plugin.
const MTypeId JiggleDeformer::kTypeId(0x00070001);

MObject JiggleDeformer::aEnable;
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
MObject JiggleDeformer::aStiffnessMap;
MObject JiggleDeformer::aDampingMap;
MObject JiggleDeformer::aWorldMatrix;


// Default slider values
const float kDefaultWeight             = 1.0f;
const float kDefaultStiffness          = 0.5f;
const float kDefaultDamping            = 0.3f;
const float kDefaultDirectionalBias    = 0.0f;
const float kDefaultVolumePreservation = 0.0f;
const float kDefaultMaxDisplacement    = 3.0f;

// Multithreading (OpenMP): per-vertex loops are split across CPU cores only when the
// mesh has at least this many vertices.  Below that, starting the threads costs more
// than the work itself.
const unsigned int kParallelMinVertices = 2000;


// =============================================================================
//  Node setup
// =============================================================================

void* JiggleDeformer::creator()
{
    return new JiggleDeformer();
}

MStatus JiggleDeformer::initialize()
{
    MFnNumericAttribute  nAttr;
    MFnUnitAttribute     uAttr;
    MFnMatrixAttribute   mAttr;
    MFnCompoundAttribute cAttr;

    // ---- Global attributes ----

    aEnable = nAttr.create("enable", "ena", MFnNumericData::kBoolean, true);
    nAttr.setKeyable(true);
    addAttribute(aEnable);
    attributeAffects(aEnable, outputGeom);

    aTime = uAttr.create("time", "tm", MFnUnitAttribute::kTime, 0.0);
    addAttribute(aTime);
    attributeAffects(aTime, outputGeom);

    aStartFrame = nAttr.create("startFrame", "sf", MFnNumericData::kDouble, 1.0);
    nAttr.setKeyable(true);
    addAttribute(aStartFrame);
    attributeAffects(aStartFrame, outputGeom);

    // Overall multipliers on top of every geometry's stiffness / damping.
    // The slider goes 0-1, but higher values can be typed in.
    aStiffnessMagnitude = nAttr.create("stiffnessMagnitude", "stfm", MFnNumericData::kFloat, 1.0);
    nAttr.setKeyable(true);
    nAttr.setMin(0.0);
    nAttr.setSoftMax(1.0);
    addAttribute(aStiffnessMagnitude);
    attributeAffects(aStiffnessMagnitude, outputGeom);

    aDampingMagnitude = nAttr.create("dampingMagnitude", "dmpm", MFnNumericData::kFloat, 1.0);
    nAttr.setKeyable(true);
    nAttr.setMin(0.0);
    nAttr.setSoftMax(1.0);
    addAttribute(aDampingMagnitude);
    attributeAffects(aDampingMagnitude, outputGeom);

    // How strongly a folded (flipped) face is pulled back toward the goal, per iteration.
    aFoldCorrection = nAttr.create("foldCorrection", "fcor", MFnNumericData::kFloat, 0.0);
    nAttr.setKeyable(true);
    nAttr.setMin(0.0);
    nAttr.setMax(1.0);
    addAttribute(aFoldCorrection);
    attributeAffects(aFoldCorrection, outputGeom);

    // How many times per frame the folds are checked and fixed.
    // 0 = off (the default): turn it on only if faces flip on a mesh.
    aFoldIterations = nAttr.create("foldIterations", "fitr", MFnNumericData::kInt, 0);
    nAttr.setKeyable(true);
    nAttr.setMin(0);
    nAttr.setSoftMax(10);
    addAttribute(aFoldIterations);
    attributeAffects(aFoldIterations, outputGeom);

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
    cAttr.addChild(aStiffnessMap);
    cAttr.addChild(aDampingMap);
    cAttr.addChild(aWorldMatrix);
    addAttribute(aPerGeometry);

    attributeAffects(aPerGeometry,        outputGeom);
    attributeAffects(aWeight,             outputGeom);
    attributeAffects(aStiffness,          outputGeom);
    attributeAffects(aDamping,            outputGeom);
    attributeAffects(aDirectionalBias,    outputGeom);
    attributeAffects(aVolumePreservation, outputGeom);
    attributeAffects(aMaxDisplacement,    outputGeom);
    attributeAffects(aMeshEditMode,       outputGeom);
    attributeAffects(aStiffnessMap,       outputGeom);
    attributeAffects(aDampingMap,         outputGeom);
    attributeAffects(aWorldMatrix,        outputGeom);

    return MS::kSuccess;
}


// =============================================================================
//  Dirty tracking
// =============================================================================

MStatus JiggleDeformer::setDependentsDirty(const MPlug& plug, MPlugArray& affectedPlugs)
{
    MObject attribute = plug.attribute();

    // ---- A painted map value changed ----
    // The plug looks like:  perGeometry[i].stiffnessMap[v]   or   weightList[i].weights[v]
    if (attribute == aStiffnessMap || attribute == aDampingMap || attribute == weights)
    {
        // Go up from  stiffnessMap[v]  to  stiffnessMap
        MPlug mapPlug = plug;
        if (plug.isElement())
            mapPlug = plug.array();

        // Go up from  stiffnessMap  to  perGeometry[i]  and read i
        if (mapPlug.isChild() && mapPlug.parent().isElement())
        {
            unsigned int geometryIndex = mapPlug.parent().logicalIndex();

            if (attribute == aStiffnessMap) stiffnessMapDirty_[geometryIndex] = true;
            if (attribute == aDampingMap)   dampingMapDirty_[geometryIndex]   = true;
            if (attribute == weights)       weightMapDirty_[geometryIndex]    = true;
        }
    }

    // ---- A whole perGeometry[i] or weightList[i] was set ----
    else if (attribute == aPerGeometry || attribute == weightList)
    {
        if (plug.isElement())
        {
            // Only geometry i
            markAllMapsDirty(plug.logicalIndex());
        }
        else
        {
            // The whole array: every geometry
            for (auto it = currentPoints_.begin(); it != currentPoints_.end(); ++it)
                markAllMapsDirty(it->first);
        }
    }

    return MPxDeformerNode::setDependentsDirty(plug, affectedPlugs);
}

void JiggleDeformer::markAllMapsDirty(unsigned int geometryIndex)
{
    weightMapDirty_[geometryIndex]    = true;
    stiffnessMapDirty_[geometryIndex] = true;
    dampingMapDirty_[geometryIndex]   = true;
}


// =============================================================================
//  Helpers
// =============================================================================

// From a mesh and the vertices the deformer affects, builds the face list used by
// computeNormals() and the fold fix:
//   faceVertexCounts    one per face: how many vertices it has
//   faceVertexIndices   every face's vertices, one face after another
// Only faces whose vertices are ALL deformed are kept, and they are stored as positions
// in our arrays (iteration index i), not as vertex ids.
//   membership[i]  = the vertex id at position i
//   maxVertexId    = the biggest vertex id in membership
// A null mesh (lattice, curves...) gives an empty list, so the normal-based features do nothing.
// The output arrays are cleared here, so they can be passed in with old data.
void JiggleDeformer::buildFaceList(const MObject&   mesh,
                                   const MIntArray& membership,
                                   int              maxVertexId,
                                   MIntArray&       faceVertexCounts,
                                   MIntArray&       faceVertexIndices)
{
    // ---- 1. Start empty ----

    faceVertexCounts.clear();
    faceVertexIndices.clear();

    if (mesh.isNull())
        return;


    // ---- 2. All faces of the mesh, as vertex ids ----

    MFnMesh meshFn(mesh);
    MIntArray polygonCounts;
    MIntArray polygonVertexIds;
    meshFn.getVertices(polygonCounts, polygonVertexIds);


    // ---- 3. Vertex id -> position in our arrays  (-1 = not affected by the deformer) ----

    MIntArray indexById(maxVertexId + 1, -1);
    for (unsigned int i = 0; i < membership.length(); ++i)
        indexById[membership[i]] = i;


    // ---- 4. Keep the faces whose vertices are all deformed ----
    // Faces are stored back to back in polygonVertexIds;
    // 'offset' is where the current face starts.

    unsigned int offset = 0;
    for (unsigned int f = 0; f < polygonCounts.length(); ++f)
    {
        int count = polygonCounts[f];

        bool allAffected = true;
        for (int j = 0; j < count; ++j)
        {
            int vertexId = polygonVertexIds[offset + j];
            if (vertexId > maxVertexId || indexById[vertexId] == -1)
                allAffected = false;
        }

        if (allAffected)
        {
            faceVertexCounts.append(count);
            for (int j = 0; j < count; ++j)
                faceVertexIndices.append(indexById[polygonVertexIds[offset + j]]);
        }

        offset += count;
    }
}


// From any set of points and the face list, computes:
//   faceNormals     one per face.  Sum of cross products over a fan from the first vertex.
//                   Not normalized: its length grows with the face area, so big faces
//                   count more when they are added together into the vertex normals.
//   vertexNormals   one per point.  Sum of the normals of its faces, then normalized.
//                   Points without faces keep a zero normal.
// The output arrays are resized and cleared here, so they can be passed in empty.
void JiggleDeformer::computeNormals(const MPointArray& points,
                                    const MIntArray&   faceVertexCounts,
                                    const MIntArray&   faceVertexIndices,
                                    MVectorArray&      faceNormals,
                                    MVectorArray&      vertexNormals)
{
    unsigned int pointCount = points.length();
    unsigned int faceCount  = faceVertexCounts.length();


    // ---- 1. Start every sum at zero ----

    faceNormals   = MVectorArray(faceCount,  MVector::zero);
    vertexNormals = MVectorArray(pointCount, MVector::zero);


    // ---- 2. Go over every face ----
    // Faces are stored back to back in faceVertexIndices;
    // 'offset' is where the current face starts.

    unsigned int offset = 0;
    for (unsigned int f = 0; f < faceCount; ++f)
    {
        int count = faceVertexCounts[f];
        int first = faceVertexIndices[offset];

        // Face normal: a fan of triangles (first, a, b)
        for (int j = 1; j < count - 1; ++j)
        {
            int a = faceVertexIndices[offset + j];
            int b = faceVertexIndices[offset + j + 1];
            faceNormals[f] += (points[a] - points[first]) ^ (points[b] - points[first]);
        }

        // Add the face normal to each of its vertices
        for (int j = 0; j < count; ++j)
        {
            int a = faceVertexIndices[offset + j];
            vertexNormals[a] += faceNormals[f];
        }

        offset += count;
    }


    // ---- 3. Vertex normals: keep only the direction ----

    for (unsigned int i = 0; i < pointCount; ++i)
    {
        if (vertexNormals[i].length() > 0.0)
            vertexNormals[i].normalize();
    }
}


// =============================================================================
//  Deform
// =============================================================================

MStatus JiggleDeformer::deform(MDataBlock& data, MItGeometry& itGeo,
                               const MMatrix& localToWorld, unsigned int geometryIndex)
{
    // Disabled: leave the geometry untouched, start fresh when enabled again.
    bool enable = data.inputValue(aEnable).asBool();
    if (!enable)
    {
        initialized_[geometryIndex] = false;
        return MS::kSuccess;
    }

    // TIMING (performance test): a stopwatch at each section boundary
    // auto timeStart = chrono::high_resolution_clock::now();

    float  envelopeValue = data.inputValue(envelope).asFloat();
    double frame         = data.inputValue(aTime).asTime().as(MTime::uiUnit());
    double startFrame    = data.inputValue(aStartFrame).asDouble();

    float stiffnessMagnitude = data.inputValue(aStiffnessMagnitude).asFloat();
    float dampingMagnitude   = data.inputValue(aDampingMagnitude).asFloat();

    float foldCorrection = data.inputValue(aFoldCorrection).asFloat();
    int   foldIterations = data.inputValue(aFoldIterations).asInt();


    // ---- References to this geometry's stored arrays ----
    // Each name below is the SAME array as the member with the "_" (not a copy):
    //   currentPoints  is  currentPoints_[geometryIndex]
    // The map is searched once here, instead of on every vertex inside the loops.

    MPointArray& currentPoints     = currentPoints_[geometryIndex];
    MPointArray& previousPoints    = previousPoints_[geometryIndex];
    MPointArray& lastGoal          = lastGoal_[geometryIndex];
    MIntArray&   membership        = membership_[geometryIndex];
    MIntArray&   faceVertexCounts  = faceVertexCounts_[geometryIndex];
    MIntArray&   faceVertexIndices = faceVertexIndices_[geometryIndex];
    MFloatArray& weightMap         = weightMap_[geometryIndex];
    MFloatArray& stiffnessMap      = stiffnessMap_[geometryIndex];
    MFloatArray& dampingMap        = dampingMap_[geometryIndex];


    // ---- 1. Read the per-geometry settings ----
    // Read first, because step 3 already needs meshEditMode.
    // perGeometry[geometryIndex] may not exist yet if the user never touched it.

    float weight             = kDefaultWeight;
    float stiffness          = kDefaultStiffness;
    float damping            = kDefaultDamping;
    float directionalBias    = kDefaultDirectionalBias;
    float volumePreservation = kDefaultVolumePreservation;
    float maxDisplacement    = kDefaultMaxDisplacement;
    bool  meshEditMode       = false;

    MArrayDataHandle perGeometryHandle = data.inputArrayValue(aPerGeometry);
    bool hasPerGeometry = (perGeometryHandle.jumpToElement(geometryIndex) == MS::kSuccess);

    if (hasPerGeometry)
    {
        MDataHandle geometryHandle = perGeometryHandle.inputValue();
        weight             = geometryHandle.child(aWeight).asFloat();
        stiffness          = geometryHandle.child(aStiffness).asFloat();
        damping            = geometryHandle.child(aDamping).asFloat();
        directionalBias    = geometryHandle.child(aDirectionalBias).asFloat();
        volumePreservation = geometryHandle.child(aVolumePreservation).asFloat();
        maxDisplacement    = geometryHandle.child(aMaxDisplacement).asFloat();
        meshEditMode       = geometryHandle.child(aMeshEditMode).asBool();
    }


    // ---- 2. Goal: the incoming shape, in world space ----
    // World space so that moving the transform also makes it jiggle.

    MPointArray goal;
    itGeo.allPositions(goal);

    unsigned int vertexCount = goal.length();

    // Multithreaded: each vertex only writes its own goal[i], so the vertices can be
    // split across CPU cores.  (OpenMP in Visual Studio needs a signed int counter.)
    #pragma omp parallel for if (vertexCount >= kParallelMinVertices)
    for (int i = 0; i < (int)vertexCount; ++i)
        goal[i] = goal[i] * localToWorld;


    // auto timeGoal = chrono::high_resolution_clock::now();   // TIMING


    // ---- 3. Check if the deformed vertices changed ----
    // Count check, every evaluation (free):
    //   a different number of vertices would make our arrays the wrong size.
    // ID check, only while this object's  meshEditMode  is on (it walks every vertex):
    //   catches the rare "same count, other vertices" edit, e.g. while editing which
    //   vertices the deformer affects.  Off: those vertices keep using the old stored
    //   values (nothing breaks, the array sizes still match).
    // A new geometry has no stored membership yet, so this also runs the first time.

    bool verticesChanged = false;

    if (membership.length() != vertexCount)
    {
        verticesChanged = true;
    }
    else if (meshEditMode)
    {
        unsigned int i = 0;
        for (itGeo.reset(); !itGeo.isDone(); itGeo.next())
        {
            if (itGeo.index() != membership[i])
            {
                verticesChanged = true;
                break;
            }
            ++i;
        }
    }

    // Rebuild the stored membership
    if (verticesChanged)
    {
        membership.setLength(vertexCount);
        maxVertexId_[geometryIndex] = 0;

        unsigned int i = 0;
        for (itGeo.reset(); !itGeo.isDone(); itGeo.next())
        {
            membership[i] = itGeo.index();

            if (itGeo.index() > maxVertexId_[geometryIndex])
                maxVertexId_[geometryIndex] = itGeo.index();

            ++i;
        }
        
        MArrayDataHandle inputHandle = data.outputArrayValue(input);
        inputHandle.jumpToElement(geometryIndex);
        MObject inputMesh = inputHandle.outputValue().child(inputGeom).asMesh();

        buildFaceList(inputMesh, membership, maxVertexId_[geometryIndex], faceVertexCounts, faceVertexIndices);

        // Different vertices: the maps must be re-read and the simulation restarted (step 4).
        markAllMapsDirty(geometryIndex);
        initialized_[geometryIndex] = false;
    }


    // auto timeCheck = chrono::high_resolution_clock::now();   // TIMING


    // ---- 4. Time difference since the last evaluation, and reset when needed ----
    //   0           -> same frame: no step, the simulation follows the object (see step 7)
    //   1           -> next frame: simulate one step
    //   > 1 or < 0  -> skipped frames or went backward: reset
    //   at or before startFrame -> reset
    // The simulation also resets when it is not initialized: first evaluation,
    // 'enable' turned back on, or the vertices changed (step 3).
    //
    // Reset: previous and current points are put on the goal, so every point starts
    // at rest with no speed.  Nothing else is needed this frame, so stop here.

    double timeDifference = frame - lastFrame_[geometryIndex];
    bool   timeJumped     = (timeDifference > 1.0 || timeDifference < 0.0 || frame <= startFrame);

    if (timeJumped || !initialized_[geometryIndex])
    {
        currentPoints  = goal;
        previousPoints = goal;
        lastGoal       = goal;
        lastFrame_[geometryIndex]   = frame;
        initialized_[geometryIndex] = true;
        return MS::kSuccess;
    }


    // ---- 5. Copy the maps from Maya, only the ones that changed ----

    int maxVertexId = maxVertexId_[geometryIndex];

    // Built-in weight map
    if (weightMapDirty_[geometryIndex])
    {
        weightMap.setLength(vertexCount);

        for (unsigned int i = 0; i < vertexCount; ++i)
            weightMap[i] = weightValue(data, geometryIndex, membership[i]);

        weightMapDirty_[geometryIndex] = false;
    }

    // Custom maps:  perGeometry[geometryIndex].stiffnessMap / dampingMap
    //
    // Each map is sparse: vertices that were never painted have no element and count as 1.0.
    // So for each map we:
    //   a) fill 'valueById' with 1.0 for every vertex id
    //   b) overwrite the painted vertices with their painted value
    //   c) copy into our map in iteration order (element i = membership[i])

    // Stiffness map
    if (stiffnessMapDirty_[geometryIndex])
    {
        MFloatArray valueById(maxVertexId + 1, 1.0f);

        if (hasPerGeometry)
        {
            MArrayDataHandle mapHandle(perGeometryHandle.inputValue().child(aStiffnessMap));
            for (unsigned int e = 0; e < mapHandle.elementCount(); ++e)
            {
                mapHandle.jumpToArrayElement(e);
                int vertexId = mapHandle.elementIndex();
                if (vertexId <= maxVertexId)
                    valueById[vertexId] = mapHandle.inputValue().asFloat();
            }
        }

        stiffnessMap.setLength(vertexCount);

        for (unsigned int i = 0; i < vertexCount; ++i)
            stiffnessMap[i] = clamp(valueById[membership[i]], 0.0f, 1.0f);

        stiffnessMapDirty_[geometryIndex] = false;
    }

    // Damping map
    if (dampingMapDirty_[geometryIndex])
    {
        MFloatArray valueById(maxVertexId + 1, 1.0f);

        if (hasPerGeometry)
        {
            MArrayDataHandle mapHandle(perGeometryHandle.inputValue().child(aDampingMap));
            for (unsigned int e = 0; e < mapHandle.elementCount(); ++e)
            {
                mapHandle.jumpToArrayElement(e);
                int vertexId = mapHandle.elementIndex();
                if (vertexId <= maxVertexId)
                    valueById[vertexId] = mapHandle.inputValue().asFloat();
            }
        }

        dampingMap.setLength(vertexCount);

        for (unsigned int i = 0; i < vertexCount; ++i)
            dampingMap[i] = clamp(valueById[membership[i]], 0.0f, 1.0f);

        dampingMapDirty_[geometryIndex] = false;
    }


    // auto timeMaps = chrono::high_resolution_clock::now();   // TIMING


    // ---- 6. Normals of the goal, only if a feature needs them ----
    // Step 7 (volume preservation, directional bias) needs the vertex normals,
    // step 8 (fold fix) the face normals.
    // All are off by default; then the normals are not computed at all.
    // Computed from the goal, which is already in world space like the simulation.

    bool useMaxDisplacement    = (maxDisplacement > 0.0f);
    bool useVolumePreservation = (volumePreservation != 0.0f);
    bool useDirectionalBias    = (directionalBias != 0.0f);
    bool useFoldFix            = (foldIterations > 0 && foldCorrection > 0.0f);   // off if either is 0

    MVectorArray goalFaceNormals;
    MVectorArray goalVertexNormals;

    if (useVolumePreservation || useDirectionalBias || useFoldFix)
        computeNormals(goal, faceVertexCounts, faceVertexIndices, goalFaceNormals, goalVertexNormals);

    unsigned int faceCount = faceVertexCounts.length();


    // auto timeNormals = chrono::high_resolution_clock::now();   // TIMING


    // ---- 7. Simulate ----
    // Same frame, but the object moved (playback off, user moving it):
    // Both loops below are multithreaded: each vertex only reads and writes its own [i].
    if (timeDifference == 0.0)
    {
        #pragma omp parallel for if (vertexCount >= kParallelMinVertices)
        for (int i = 0; i < (int)vertexCount; ++i)
        {
            MVector goalMove = goal[i] - lastGoal[i];
            currentPoints[i]  = currentPoints[i]  + goalMove;
            previousPoints[i] = previousPoints[i] + goalMove;
        }
    }

    // Next frame: one simulation step.
    else
    {
        #pragma omp parallel for if (vertexCount >= kParallelMinVertices)
        for (int i = 0; i < (int)vertexCount; ++i)
        {
            // magnitude (global)  x  slider (per geometry)  x  map (per vertex)
            double k = stiffnessMagnitude * stiffness * stiffnessMap[i];
            double d = dampingMagnitude   * damping   * dampingMap[i];

            // Keep them in 0-1: damping above 1 would flip the velocity and explode.
            k = clamp(k, 0.0, 1.0);
            d = clamp(d, 0.0, 1.0);

            // How far the point moved last frame
            MVector velocity = currentPoints[i] - previousPoints[i];

            // Spring pulls the point toward the goal, damping removes energy.
            MVector pull = (goal[i] - currentPoints[i]) * k;
            velocity = (velocity + pull) * (1.0 - d);

            MPoint newPos = currentPoints[i] + velocity;

            // Max displacement: never further than maxDisplacement from the goal
            MVector displacement = newPos - goal[i];
            if (useMaxDisplacement && displacement.length() > maxDisplacement)
            {
                displacement = displacement.normal() * maxDisplacement;
                newPos       = goal[i] + displacement;
            }

            // Volume preservation: remove that much of the in/out motion (along the normal)
            //   0 -> unchanged,   1 -> no in/out motion: the surface only slides,
            //                          so it never inflates or deflates
            if (useVolumePreservation)
            {
                double normalDot = displacement * goalVertexNormals[i];   // + outward, - inward
                newPos = newPos - goalVertexNormals[i] * normalDot * volumePreservation;
            }

            // Directional bias:  + resists sinking in,  - resists bulging out.
            // When the point moves the way the bias resists, it is pulled back along its whole
            // displacement by  (displacement . normal) x bias.  That amount grows with how far
            // the point moved, so bigger moves are held back harder.
            if (useDirectionalBias)
            {
                double normalDot = displacement * goalVertexNormals[i];   // + outward, - inward

                if (directionalBias > 0.0f && normalDot < 0.0)
                    newPos = newPos + displacement * (normalDot * directionalBias);
                else if (directionalBias < 0.0f && normalDot > 0.0)
                    newPos = newPos + displacement * (normalDot * directionalBias);
            }

            // The current point becomes the previous one, then moves to newPos.
            // Next frame's speed is  current - previous,  so the corrections above count.
            previousPoints[i] = currentPoints[i];
            currentPoints[i]  = newPos;
        }
    }


    // auto timeSimulate = chrono::high_resolution_clock::now();   // TIMING


    // ---- 8. Fix folded faces (off by default) ----
    // A face is folded when its simulated normal points against its goal normal
    // (dot product below 0).  Every vertex of a folded face is pulled toward the
    // goal and slowed down.  Fixing one face can fold its neighbour, so repeat
    // a few times, and stop early when nothing is folded anymore.

    // useFoldFix (step 6): on only if BOTH foldIterations and foldCorrection are above 0
    if (useFoldFix)
    {
        for (int iteration = 0; iteration < foldIterations; ++iteration)
        {
            MIntArray folded(vertexCount, 0);
            bool anyFolded = false;

            unsigned int offset = 0;
            for (unsigned int f = 0; f < faceCount; ++f)
            {
                int count = faceVertexCounts[f];
                int first = faceVertexIndices[offset];

                MVector simNormal = MVector::zero;
                for (int j = 1; j < count - 1; ++j)
                {
                    int a = faceVertexIndices[offset + j];
                    int b = faceVertexIndices[offset + j + 1];
                    simNormal += (currentPoints[a] - currentPoints[first])
                               ^ (currentPoints[b] - currentPoints[first]);
                }

                if (simNormal * goalFaceNormals[f] < 0.0)
                {
                    anyFolded = true;
                    for (int j = 0; j < count; ++j)
                        folded[faceVertexIndices[offset + j]] = 1;
                }

                offset += count;
            }

            if (!anyFolded)
                break;

            // Multithreaded: each folded vertex only changes itself.
            // (The face loop above is NOT: two faces share vertices, so two threads
            //  could write the same folded[] entry at the same time.)
            #pragma omp parallel for if (vertexCount >= kParallelMinVertices)
            for (int i = 0; i < (int)vertexCount; ++i)
            {
                if (folded[i] == 1)
                {
                    // Slow the point down, measured before it is moved
                    MVector velocity = currentPoints[i] - previousPoints[i];
                    velocity = velocity * (1.0 - foldCorrection);

                    // Pull the point toward the goal, then put the previous point
                    // behind it so that only the slowed-down speed is left
                    currentPoints[i]  = currentPoints[i] + (goal[i] - currentPoints[i]) * foldCorrection;
                    previousPoints[i] = currentPoints[i] - velocity;
                }
            }
        }
    }

    lastFrame_[geometryIndex] = frame;
    lastGoal                  = goal;


    // auto timeFold = chrono::high_resolution_clock::now();   // TIMING


    // ---- 9. Output: blend from the goal toward the simulation, back to object space ----

    MMatrix worldToLocal = localToWorld.inverse();
    MPointArray result(vertexCount);

    // Multithreaded: each vertex only writes its own result[i]
    #pragma omp parallel for if (vertexCount >= kParallelMinVertices)
    for (int i = 0; i < (int)vertexCount; ++i)
    {
        float amount = envelopeValue * weight * weightMap[i];

        MPoint blended = goal[i] + (currentPoints[i] - goal[i]) * amount;
        result[i] = blended * worldToLocal;
    }

    itGeo.setAllPositions(result);

    // TIMING (performance test): milliseconds per section, one line per frame
    // auto timeEnd = chrono::high_resolution_clock::now();
    // printf("[jiggle timing] goal %.3f | check %.3f | maps %.3f | normals %.3f | simulate %.3f | fold %.3f | output %.3f | total %.3f\n",
    //        chrono::duration<double, milli>(timeGoal     - timeStart).count(),
    //        chrono::duration<double, milli>(timeCheck    - timeGoal).count(),
    //        chrono::duration<double, milli>(timeMaps     - timeCheck).count(),
    //        chrono::duration<double, milli>(timeNormals  - timeMaps).count(),
    //        chrono::duration<double, milli>(timeSimulate - timeNormals).count(),
    //        chrono::duration<double, milli>(timeFold     - timeSimulate).count(),
    //        chrono::duration<double, milli>(timeEnd      - timeFold).count(),
    //        chrono::duration<double, milli>(timeEnd      - timeStart).count());
    // fflush(stdout);

    return MS::kSuccess;
}
