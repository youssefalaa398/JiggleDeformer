#include "jiggleDeformer.h"

#include "constants.h"
#include "meshTopology.h"
#include "collision.h"
#include "jiggleSimulation.h"

#include <maya/MItGeometry.h>
#include <maya/MDataBlock.h>
#include <maya/MDataHandle.h>
#include <maya/MArrayDataHandle.h>
#include <maya/MMatrix.h>
#include <maya/MTime.h>
#include <maya/MPlug.h>
#include <maya/MPlugArray.h>
#include <maya/MVectorArray.h>
#include <maya/MProfiler.h>

#include <algorithm>
#include <cmath>
#include <maya/MIndexMapper.h>
#include <maya/MNodeCacheDisablingInfo.h>

// Write  clamp, map ...  instead of  std::clamp, std::map ...
using namespace std;


// 0x00000 - 0x7ffff is Autodesk's range for local/internal plugins.
// Register a unique block with Autodesk before distributing the plugin.
const MTypeId JiggleDeformer::kTypeId(0x00070001);

// Registered when the plug-in loads (pluginMain.cpp)
int JiggleDeformer::profilerCategory = -1;


// =============================================================================
//  Node setup
// =============================================================================

void* JiggleDeformer::creator()
{
    return new JiggleDeformer();
}


// =============================================================================
//  Dirty tracking
// =============================================================================

MStatus JiggleDeformer::connectionBroken(const MPlug& plug, const MPlug& otherPlug, bool asSrc)
{
    if (!asSrc && plug.attribute() == inputGeom && plug.isChild() && plug.parent().isElement())
        geometries_.erase(plug.parent().logicalIndex());

    return MPxDeformerNode::connectionBroken(plug, otherPlug, asSrc);
}

void JiggleDeformer::getCacheSetup(const MEvaluationNode&, MNodeCacheDisablingInfo& disablingInfo,
                                  MNodeCacheSetupInfo&, MObjectArray&) const
{
    disablingInfo.setCacheDisabled(true);
    disablingInfo.setReason("JiggleDeformer needs sequential evaluation to maintain simulation history.");
}

// =============================================================================
//  Deform: the order of the steps.  Each step is a function below (or in
//  jiggleSimulation.cpp / collision.cpp / meshTopology.cpp).
// =============================================================================

MStatus JiggleDeformer::deform(MDataBlock& data, MItGeometry& itGeo,
                               const MMatrix& localToWorld, unsigned int geometryIndex)
{
    MStatus status;
    const MDGContext context = data.context(&status);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    GeometryState temporaryState;
    GeometryState& state = context.isNormal() ? geometries_[geometryIndex] : temporaryState;

    // ---- 0. Node disabled: leave the geometry untouched, start fresh when enabled again ----

    if (!data.inputValue(aEnable).asBool())
    {
        state.initialized = false;
        return MS::kSuccess;
    }


    // ---- 1. Settings ----

    GlobalSettings   global   = readGlobalSettings(data);
    GeometrySettings settings = readGeometrySettings(data, geometryIndex);

    // Jiggle off and collision off: nothing to do for this object
    if (!global.jiggleEnable && !settings.collision)
    {
        state.initialized = false;
        return MS::kSuccess;
    }


    // ---- 2. Goal: the incoming shape, in world space ----
    // World space so that moving the transform also makes it jiggle.
    // Multithreaded: each vertex only writes its own goal[i].
    // (OpenMP in Visual Studio needs a signed int counter.)

    MPointArray goal;
    status = itGeo.allPositions(goal);
    if (!status)
    {
        state.initialized = false;
        return status;
    }
    if (localToWorld.isSingular())
    {
        state.initialized = false;
        return MS::kSuccess;
    }
    const unsigned int vertexCount = goal.length();
    const MIndexMapper& mapper = indexMapper(geometryIndex, &status);
    if (!status || mapper.affectCount() != vertexCount)
    {
        state.initialized = false;
        return status ? MS::kFailure : status;
    }

    #pragma omp parallel for if (vertexCount >= kParallelMinVertices)
    for (int i = 0; i < (int)vertexCount; ++i)
        goal[i] = goal[i] * localToWorld;


    // ---- 3. The deformed vertices: rebuild membership and topology if they changed ----

    const bool needVertexNormals = global.jiggleEnable &&
        (settings.volumePreservation != 0.0f || settings.directionalBias != 0.0f);
    const bool useFoldFix = global.jiggleEnable &&
        global.foldIterations > 0 && global.foldCorrection > 0.0f;
    const bool useBulge = settings.collision && settings.contactBulge > 0.0f && settings.bulgeSpread > 0;
    status = updateMembership(data, geometryIndex, vertexCount, mapper, settings,
                              needVertexNormals || useFoldFix || useBulge, useBulge, state);
    if (status)
        status = readPaintedMaps(data, geometryIndex, mapper, global.jiggleEnable, settings.collision, state);
    if (!status)
    {
        state.initialized = false;
        return status;
    }

    // ---- 5. Collision on the goal (no time needed: only this frame's pose) ----
    // With the jiggle on, the simulation then follows the collided shape;
    // with it off, the collided shape is the result.

    MPointArray goalBeforeCollision;
    bool useCollision = false;

    if (settings.collision)
    {
        MProfilingScope profile(profilerCategory, MProfiler::kColorC_L1, "jiggle: collision");
        MObjectArray colliderMeshes = readColliderMeshes(data);
        useCollision = collidePoints(goal, goalBeforeCollision, colliderMeshes, settings, state);
    }


    // Fractional requests show the current goal and leave integer-frame history alone.
    constexpr double frameTolerance = 1e-6;
    const double frame = std::round(global.frame);
    const bool wholeFrame = std::abs(global.frame - frame) <= frameTolerance;
    const double timeDifference = frame - state.lastFrame;
    bool runJiggle = global.jiggleEnable && wholeFrame;

    if (!global.jiggleEnable)
        state.initialized = false;
    else if (wholeFrame && (!state.initialized || frame <= global.startFrame ||
                            (timeDifference != 0.0 && timeDifference != 1.0)))
    {
        resetSimulation(state, goal, frame);
        runJiggle = false;
    }

    // No simulation and nothing collided: the incoming shape is already the right result
    if (!runJiggle && !useCollision)
        return MS::kSuccess;


    // ---- 7. Simulate ----

    if (runJiggle)
    {
        MProfilingScope profile(profilerCategory, MProfiler::kColorE_L1, "jiggle: simulate");

        if (timeDifference == 0.0)
            followGoal(state, goal);
        else
        {
            MVectorArray goalFaceNormals;
            MVectorArray goalVertexNormals;
            if (needVertexNormals || useFoldFix)
                computeNormals(goal, state.faceVertexCounts, state.faceVertexIndices,
                               goalFaceNormals, goalVertexNormals);
            simulateStep(state, goal, goalVertexNormals, global, settings);
            if (useFoldFix)
                fixFoldedFaces(state, goal, goalFaceNormals, global.foldIterations, global.foldCorrection);
        }

        state.lastFrame = frame;
        state.lastGoal  = goal;
    }


    // ---- 8. Output ----
    //   incoming shape:  the goal from before the collision, or the goal itself
    //   collided shape:  the goal (after the collision, if any)
    //   simulated:       the simulated points, or the collided shape when the jiggle did not run

    {
        MProfilingScope profile(profilerCategory, MProfiler::kColorC_L1, "jiggle: output");

        const MPointArray& incomingPoints  = useCollision ? goalBeforeCollision : goal;
        const MPointArray& simulatedPoints = runJiggle    ? state.currentPoints : goal;

        status = writeOutput(itGeo, localToWorld, incomingPoints, goal, simulatedPoints,
                             global, settings, state);
        if (!status)
            state.initialized = false;
    }

    return status;
}


// =============================================================================
//  Steps of deform() that read or write Maya data
// =============================================================================

// The node's global attributes
GlobalSettings JiggleDeformer::readGlobalSettings(MDataBlock& data)
{
    GlobalSettings global;
    global.envelope           = data.inputValue(envelope).asFloat();
    global.jiggleEnable       = data.inputValue(aJiggleEnable).asBool();
    global.frame              = data.inputValue(aTime).asTime().as(MTime::uiUnit());
    global.startFrame         = data.inputValue(aStartFrame).asDouble();
    global.stiffnessMagnitude = data.inputValue(aStiffnessMagnitude).asFloat();
    global.dampingMagnitude   = data.inputValue(aDampingMagnitude).asFloat();
    global.foldCorrection     = data.inputValue(aFoldCorrection).asFloat();
    global.foldIterations     = data.inputValue(aFoldIterations).asInt();
    return global;
}


// One object's  perGeometry[i]  attributes.
// perGeometry[i] may not exist yet if the user never touched it: then the defaults are kept.
GeometrySettings JiggleDeformer::readGeometrySettings(MDataBlock& data, unsigned int geometryIndex)
{
    GeometrySettings settings;

    MArrayDataHandle perGeometryHandle = data.inputArrayValue(aPerGeometry);
    if (perGeometryHandle.jumpToElement(geometryIndex) != MS::kSuccess)
        return settings;

    MDataHandle geometryHandle = perGeometryHandle.inputValue();
    settings.weight             = geometryHandle.child(aWeight).asFloat();
    settings.stiffness          = geometryHandle.child(aStiffness).asFloat();
    settings.damping            = geometryHandle.child(aDamping).asFloat();
    settings.directionalBias    = geometryHandle.child(aDirectionalBias).asFloat();
    settings.volumePreservation = geometryHandle.child(aVolumePreservation).asFloat();
    settings.maxDisplacement    = geometryHandle.child(aMaxDisplacement).asFloat();
    settings.meshEditMode       = geometryHandle.child(aMeshEditMode).asBool();
    settings.collision          = geometryHandle.child(aCollision).asBool();
    settings.collisionOffset    = geometryHandle.child(aCollisionOffset).asFloat();
    settings.contactBulge       = geometryHandle.child(aContactBulge).asFloat();
    settings.bulgeSpread        = geometryHandle.child(aBulgeSpread).asInt();
    return settings;
}


template <typename Array>
static bool sameIndices(const Array& lhs, const Array& rhs)
{
    if (lhs.length() != rhs.length())
        return false;
    for (unsigned int i = 0; i < lhs.length(); ++i)
        if (lhs[i] != rhs[i])
            return false;
    return true;
}

MStatus JiggleDeformer::updateMembership(MDataBlock& data, unsigned int geometryIndex,
                                         unsigned int pointCount, const MIndexMapper& mapper,
                                         const GeometrySettings& settings, bool needsFaces,
                                         bool needsNeighbors, GeometryState& state)
{
    MProfilingScope profile(profilerCategory, MProfiler::kColorC_L1, "jiggle: update membership");
    const MUintArray membership = mapper.affectMap();
    if (membership.length() != pointCount)
        return MS::kFailure;
    if (!sameIndices(membership, state.membership))
    {
        state.membership = membership;
        state.facesValid = false;
        state.neighborsValid = false;
        state.initialized = false;
    }

    if (needsFaces && (!state.facesValid || settings.meshEditMode))
    {
        // The base deformer has already evaluated this element.
        MStatus status;
        MArrayDataHandle inputs = data.outputArrayValue(input, &status);
        CHECK_MSTATUS_AND_RETURN_IT(status);
        CHECK_MSTATUS_AND_RETURN_IT(inputs.jumpToElement(geometryIndex));
        const MObject mesh = inputs.outputValue(&status).child(inputGeom).asMesh();
        CHECK_MSTATUS_AND_RETURN_IT(status);
        MIntArray counts;
        MIntArray indices;
        CHECK_MSTATUS_AND_RETURN_IT(buildFaceList(mesh, mapper, counts, indices));
        if (!state.facesValid || !sameIndices(counts, state.faceVertexCounts) ||
            !sameIndices(indices, state.faceVertexIndices))
        {
            if (state.facesValid)
                state.initialized = false;
            state.faceVertexCounts = counts;
            state.faceVertexIndices = indices;
            state.neighborsValid = false;
        }
        state.facesValid = true;
    }

    if (needsNeighbors && !state.neighborsValid)
    {
        buildNeighborList(pointCount, state.faceVertexCounts, state.faceVertexIndices,
                          state.neighborStart, state.neighborIndices);
        state.neighborsValid = true;
    }
    return MS::kSuccess;
}


// The collider meshes connected to  colliderMeshes[]  (see the Python tool add_colliders)
MObjectArray JiggleDeformer::readColliderMeshes(MDataBlock& data)
{
    MObjectArray colliderMeshes;

    MArrayDataHandle colliderHandle = data.inputArrayValue(aColliderMeshes);
    for (unsigned int c = 0; c < colliderHandle.elementCount(); ++c)
    {
        colliderHandle.jumpToArrayElement(c);
        MObject colliderMesh = colliderHandle.inputValue().asMesh();
        if (!colliderMesh.isNull())
            colliderMeshes.append(colliderMesh);
    }

    return colliderMeshes;
}


MStatus JiggleDeformer::readPaintedMaps(MDataBlock& data, unsigned int geometryIndex,
                                        const MIndexMapper& mapper, bool jiggleEnabled,
                                        bool collisionEnabled, GeometryState& state)
{
    const unsigned int count = mapper.affectCount();
    unsigned int weightCount = 0;
    const float* weights = envelopeWeights(data, geometryIndex, &weightCount);
    if (weights && weightCount != count)
        return MS::kFailure;
    state.weightMap.setLength(count);
    for (unsigned int i = 0; i < count; ++i)
        state.weightMap[i] = weights ? weights[i] : 1.0f;

    MStatus status;
    MArrayDataHandle entries = data.inputArrayValue(aPerGeometry, &status);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    const bool hasEntry = entries.jumpToElement(geometryIndex) == MS::kSuccess;
    MDataHandle entry;
    if (hasEntry)
    {
        entry = entries.inputValue(&status);
        CHECK_MSTATUS_AND_RETURN_IT(status);
    }

    if (jiggleEnabled)
    {
        copySparseMap(entry, hasEntry, aStiffnessMap, mapper, state.stiffnessMap);
        copySparseMap(entry, hasEntry, aDampingMap, mapper, state.dampingMap);
        copySparseMap(entry, hasEntry, aJiggleMap, mapper, state.jiggleMap);
    }
    if (collisionEnabled)
        copySparseMap(entry, hasEntry, aContactMap, mapper, state.contactMap);
    return MS::kSuccess;
}


void JiggleDeformer::copySparseMap(MDataHandle& geometryHandle, bool hasPerGeometry,
                                   const MObject& mapAttribute, const MIndexMapper& mapper,
                                   MFloatArray& values)
{
    const unsigned int count = mapper.affectCount();
    values.setLength(count);
    for (unsigned int i = 0; i < count; ++i)
        values[i] = 1.0f;

    if (!hasPerGeometry)
        return;

    MArrayDataHandle mapHandle(geometryHandle.child(mapAttribute));
    const unsigned int entries = mapHandle.elementCount();
    for (unsigned int e = 0; e < entries; ++e)
    {
        if (!mapHandle.jumpToArrayElement(e))
            continue;
        const unsigned int index = mapper.fullToAffect(mapHandle.elementIndex());
        if (index < count)
            values[index] = std::clamp(mapHandle.inputValue().asFloat(), 0.0f, 1.0f);
    }
}


// Builds the final position of each point and converts it back to object space
// (the deformer outputs local positions; Maya applies the transform).
// Each effect has its own control:
//   jiggle:   jiggled = collided + (simulated - collided)  x  jiggle weight x jiggle map
//   overall:  output  = incoming + (jiggled  - incoming)   x  envelope x weight map
// The collision itself (and its contact map) was already applied to the collided points.
//   incomingPoints   the shape before the collision
//   collidedPoints   the shape after the collision (the goal)
//   simulatedPoints  the simulated points, or the collided points when the jiggle did not run
// Multithreaded: each vertex only writes its own result[i].
MStatus JiggleDeformer::writeOutput(MItGeometry& itGeo, const MMatrix& localToWorld,
                                 const MPointArray& incomingPoints, const MPointArray& collidedPoints,
                                 const MPointArray& simulatedPoints,
                                 const GlobalSettings& global, const GeometrySettings& settings,
                                 const GeometryState& state)
{
    unsigned int vertexCount  = incomingPoints.length();
    MMatrix      worldToLocal = localToWorld.inverse();
    MPointArray  result(vertexCount);

    #pragma omp parallel for if (vertexCount >= kParallelMinVertices)
    for (int i = 0; i < (int)vertexCount; ++i)
    {
        float jiggleAmount  = global.jiggleEnable ? settings.weight * state.jiggleMap[i] : 0.0f;
        float overallAmount = global.envelope * state.weightMap[i];

        MPoint jiggled = collidedPoints[i] + (simulatedPoints[i] - collidedPoints[i]) * jiggleAmount;
        MPoint blended = incomingPoints[i] + (jiggled - incomingPoints[i]) * overallAmount;

        result[i] = blended * worldToLocal;
    }

    return itGeo.setAllPositions(result);
}
