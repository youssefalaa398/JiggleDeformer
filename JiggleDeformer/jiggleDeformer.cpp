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
#include <maya/MDoubleArray.h>
#include <maya/MVectorArray.h>
#include <maya/MProfiler.h>

#include <algorithm>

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

// Called by Maya whenever an input attribute changes.  Used to know which painted
// map changed, so deform() only copies that map again (see readPaintedMaps).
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
            GeometryState& state = geometries_[mapPlug.parent().logicalIndex()];

            if (attribute == aStiffnessMap) state.stiffnessMapDirty = true;
            if (attribute == aDampingMap)   state.dampingMapDirty   = true;
            if (attribute == weights)       state.weightMapDirty    = true;
        }
    }

    // ---- A whole perGeometry[i] or weightList[i] was set ----
    else if (attribute == aPerGeometry || attribute == weightList)
    {
        if (plug.isElement())
        {
            // Only geometry i
            geometries_[plug.logicalIndex()].markAllMapsDirty();
        }
        else
        {
            // The whole array: every geometry
            for (auto it = geometries_.begin(); it != geometries_.end(); ++it)
                it->second.markAllMapsDirty();
        }
    }

    return MPxDeformerNode::setDependentsDirty(plug, affectedPlugs);
}


// =============================================================================
//  Deform: the order of the steps.  Each step is a function below (or in
//  jiggleSimulation.cpp / collision.cpp / meshTopology.cpp).
// =============================================================================

MStatus JiggleDeformer::deform(MDataBlock& data, MItGeometry& itGeo,
                               const MMatrix& localToWorld, unsigned int geometryIndex)
{
    GeometryState& state = geometries_[geometryIndex];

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
    itGeo.allPositions(goal);
    unsigned int vertexCount = goal.length();

    #pragma omp parallel for if (vertexCount >= kParallelMinVertices)
    for (int i = 0; i < (int)vertexCount; ++i)
        goal[i] = goal[i] * localToWorld;


    // ---- 3. The deformed vertices: rebuild membership and topology if they changed ----

    {
        MProfilingScope profile(profilerCategory, MProfiler::kColorC_L1, "jiggle: update membership");
        updateMembership(data, itGeo, geometryIndex, settings.meshEditMode, state);
    }


    // ---- 4. Collision on the goal (no time needed: only this frame's pose) ----
    // With the jiggle on, the simulation then follows the collided shape;
    // with it off, the collided shape is the result.

    MPointArray goalBeforeCollision;
    bool useCollision = false;

    if (settings.collision)
    {
        MProfilingScope profile(profilerCategory, MProfiler::kColorC_L1, "jiggle: collision");
        MObjectArray colliderMeshes = readColliderMeshes(data);
        useCollision = collideGoal(colliderMeshes, settings, state, goal, goalBeforeCollision);
    }


    // ---- 5. Time: step, follow or reset ----
    //   0           -> same frame: no step, the simulation follows the object
    //   1           -> next frame: simulate one step
    //   > 1 or < 0  -> skipped frames or went backward: reset
    //   at or before startFrame -> reset
    // It also resets when not initialized: first evaluation, 'enable' or 'jiggleEnable'
    // turned back on, or the vertices changed (step 3).
    //
    // runJiggle: does the simulation run this frame?  Off when the jiggle is off, and on
    // reset frames.  Then the output is simply the (collided) goal.

    bool runJiggle = global.jiggleEnable;

    if (!global.jiggleEnable)
        state.initialized = false;   // start fresh when the jiggle is turned back on

    double timeDifference = global.frame - state.lastFrame;
    bool   timeJumped     = (timeDifference > 1.0 || timeDifference < 0.0 || global.frame <= global.startFrame);

    if (global.jiggleEnable && (timeJumped || !state.initialized))
    {
        resetSimulation(state, goal, global.frame);
        runJiggle = false;
    }

    // No simulation and nothing collided: the incoming shape is already the right result
    if (!runJiggle && !useCollision)
        return MS::kSuccess;


    // ---- 6. Painted maps: copied from Maya only when they changed ----

    readPaintedMaps(data, geometryIndex, state);


    // ---- 7. Simulate ----

    if (runJiggle)
    {
        MProfilingScope profile(profilerCategory, MProfiler::kColorE_L1, "jiggle: simulate");

        // Normals of the goal, only if a feature needs them (all are off by default):
        //   vertex normals -> volume preservation, directional bias
        //   face normals   -> fold fix  (on only if BOTH iterations and correction are above 0)
        bool needVertexNormals = (settings.volumePreservation != 0.0f || settings.directionalBias != 0.0f);
        bool useFoldFix        = (global.foldIterations > 0 && global.foldCorrection > 0.0f);

        MVectorArray goalFaceNormals;
        MVectorArray goalVertexNormals;
        if (needVertexNormals || useFoldFix)
            computeNormals(goal, state.faceVertexCounts, state.faceVertexIndices, goalFaceNormals, goalVertexNormals);

        if (timeDifference == 0.0)
            followGoal(state, goal);
        else
            simulateStep(state, goal, goalVertexNormals, global, settings);

        if (useFoldFix)
            fixFoldedFaces(state, goal, goalFaceNormals, global.foldIterations, global.foldCorrection);

        state.lastFrame = global.frame;
        state.lastGoal  = goal;
    }


    // ---- 8. Output: blend from the incoming shape toward the result ----
    //   result:          the simulated points, or the (collided) goal when the jiggle did not run
    //   incoming shape:  the goal from before the collision, or the goal itself

    {
        MProfilingScope profile(profilerCategory, MProfiler::kColorC_L1, "jiggle: output");

        const MPointArray& finalPoints = runJiggle    ? state.currentPoints : goal;
        const MPointArray& startPoints = useCollision ? goalBeforeCollision : goal;

        writeOutput(itGeo, localToWorld, startPoints, finalPoints,
                    global.envelope, settings.weight, state.weightMap);
    }

    return MS::kSuccess;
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


// Checks if the deformed vertices changed, and if so rebuilds the membership, the face
// list and the neighbour list, marks the maps dirty and asks for a simulation reset.
//   Count check, every evaluation (free): a different number of vertices would make our
//     arrays the wrong size.
//   ID check, only while  meshEditMode  is on (it walks every vertex): catches the rare
//     "same count, other vertices" edit.  Off: those vertices keep using the old stored
//     values (nothing breaks, the array sizes still match).
// A new geometry has no stored membership yet, so this also runs the first time.
void JiggleDeformer::updateMembership(MDataBlock& data, MItGeometry& itGeo, unsigned int geometryIndex,
                                      bool meshEditMode, GeometryState& state)
{
    unsigned int vertexCount = itGeo.count();


    // ---- 1. Did the vertices change? ----

    bool verticesChanged = false;

    if (state.membership.length() != vertexCount)
    {
        verticesChanged = true;
    }
    else if (meshEditMode)
    {
        unsigned int i = 0;
        for (itGeo.reset(); !itGeo.isDone(); itGeo.next())
        {
            if (itGeo.index() != state.membership[i])
            {
                verticesChanged = true;
                break;
            }
            ++i;
        }
    }

    if (!verticesChanged)
        return;


    // ---- 2. Rebuild the membership ----

    state.membership.setLength(vertexCount);
    state.maxVertexId = 0;

    unsigned int i = 0;
    for (itGeo.reset(); !itGeo.isDone(); itGeo.next())
    {
        state.membership[i] = itGeo.index();
        state.maxVertexId   = max(state.maxVertexId, itGeo.index());
        ++i;
    }


    // ---- 3. Rebuild the face list and the neighbour list from the input mesh ----
    // outputArrayValue, not inputArrayValue: it reads the input that is already there,
    // without making Maya evaluate every input geometry of the deformer.

    MArrayDataHandle inputHandle = data.outputArrayValue(input);
    inputHandle.jumpToElement(geometryIndex);
    MObject inputMesh = inputHandle.outputValue().child(inputGeom).asMesh();

    buildFaceList(inputMesh, state.membership, state.maxVertexId, state.faceVertexCounts, state.faceVertexIndices);
    buildNeighborList(vertexCount, state.faceVertexCounts, state.faceVertexIndices, state.neighborStart, state.neighborIndices);


    // ---- 4. Different vertices: re-read the maps and restart the simulation ----

    state.markAllMapsDirty();
    state.initialized = false;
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


// Pushes the goal out of the colliders, then squashes it around the contact (contact bulge).
//   goal                  changed in place
//   goalBeforeCollision   output: the goal from before, for the envelope / weight blend
// Returns false when there is nothing to collide with (then the goal is untouched and
// goalBeforeCollision stays empty: no copy is made).
bool JiggleDeformer::collideGoal(const MObjectArray& colliderMeshes, const GeometrySettings& settings,
                                 const GeometryState& state, MPointArray& goal, MPointArray& goalBeforeCollision)
{
    if (colliderMeshes.length() == 0)
        return false;

    goalBeforeCollision = goal;

    MDoubleArray pushDepth;
    pushOutOfColliders(goal, colliderMeshes, settings.collisionOffset, pushDepth);

    // Contact bulge (only does work when something touches), then collide again
    // so the bulge itself can not go into a collider
    if (settings.contactBulge > 0.0f && settings.bulgeSpread > 0)
    {
        bool bulged = addContactBulge(goal, goalBeforeCollision, pushDepth,
                                      state.neighborStart, state.neighborIndices,
                                      state.faceVertexCounts, state.faceVertexIndices,
                                      settings.contactBulge, settings.bulgeSpread);
        if (bulged)
        {
            MDoubleArray secondPushDepth;
            pushOutOfColliders(goal, colliderMeshes, settings.collisionOffset, secondPushDepth);
        }
    }

    return true;
}


// Copies the painted maps from Maya into the state, only the ones that changed
// (the dirty flags are set by setDependentsDirty).
//
// The custom maps (perGeometry[i].stiffnessMap / dampingMap) are sparse: vertices that
// were never painted have no element and count as 1.0.  So for each map we:
//   a) fill 'valueById' with 1.0 for every vertex id
//   b) overwrite the painted vertices with their painted value
//   c) copy into our map in iteration order (element i = membership[i])
void JiggleDeformer::readPaintedMaps(MDataBlock& data, unsigned int geometryIndex, GeometryState& state)
{
    unsigned int vertexCount = state.membership.length();
    int          maxVertexId = state.maxVertexId;

    MArrayDataHandle perGeometryHandle = data.inputArrayValue(aPerGeometry);
    bool hasPerGeometry = (perGeometryHandle.jumpToElement(geometryIndex) == MS::kSuccess);


    // ---- Built-in weight map ----

    if (state.weightMapDirty)
    {
        state.weightMap.setLength(vertexCount);

        for (unsigned int i = 0; i < vertexCount; ++i)
            state.weightMap[i] = weightValue(data, geometryIndex, state.membership[i]);

        state.weightMapDirty = false;
    }


    // ---- Stiffness map ----

    if (state.stiffnessMapDirty)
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

        state.stiffnessMap.setLength(vertexCount);

        for (unsigned int i = 0; i < vertexCount; ++i)
            state.stiffnessMap[i] = clamp(valueById[state.membership[i]], 0.0f, 1.0f);

        state.stiffnessMapDirty = false;
    }


    // ---- Damping map ----

    if (state.dampingMapDirty)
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

        state.dampingMap.setLength(vertexCount);

        for (unsigned int i = 0; i < vertexCount; ++i)
            state.dampingMap[i] = clamp(valueById[state.membership[i]], 0.0f, 1.0f);

        state.dampingMapDirty = false;
    }
}


// Blends each point from the incoming shape toward the result, then converts it back
// to object space (the deformer outputs local positions; Maya applies the transform).
//   envelope x weight x weight map:  0 = the incoming shape, 1 = the full result
// Multithreaded: each vertex only writes its own result[i].
void JiggleDeformer::writeOutput(MItGeometry& itGeo, const MMatrix& localToWorld,
                                 const MPointArray& startPoints, const MPointArray& finalPoints,
                                 float envelopeValue, float weight, const MFloatArray& weightMap)
{
    unsigned int vertexCount = startPoints.length();
    MMatrix      worldToLocal = localToWorld.inverse();
    MPointArray  result(vertexCount);

    #pragma omp parallel for if (vertexCount >= kParallelMinVertices)
    for (int i = 0; i < (int)vertexCount; ++i)
    {
        float amount = envelopeValue * weight * weightMap[i];

        MPoint blended = startPoints[i] + (finalPoints[i] - startPoints[i]) * amount;
        result[i] = blended * worldToLocal;
    }

    itGeo.setAllPositions(result);
}
