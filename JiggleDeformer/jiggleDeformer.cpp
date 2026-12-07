#include "jiggleDeformer.h"

#include "constants.h"
#include "meshTopology.h"
#include "collision.h"

#include <maya/MItGeometry.h>
#include <maya/MDataBlock.h>
#include <maya/MDataHandle.h>
#include <maya/MArrayDataHandle.h>
#include <maya/MMatrix.h>
#include <maya/MTime.h>
#include <maya/MPlug.h>
#include <maya/MPlugArray.h>
#include <maya/MObjectArray.h>
#include <maya/MDoubleArray.h>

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


// Attributes: see jiggleAttributes.cpp.   Helpers: see meshTopology.cpp and collision.cpp.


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
    bool   jiggleEnable  = data.inputValue(aJiggleEnable).asBool();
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
    MIntArray&   neighborStart     = neighborStart_[geometryIndex];
    MIntArray&   neighborIndices   = neighborIndices_[geometryIndex];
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
    bool  collision          = true;
    float collisionOffset    = kDefaultCollisionOffset;
    float contactBulge       = kDefaultContactBulge;
    int   bulgeSpread        = kDefaultBulgeSpread;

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
        collision          = geometryHandle.child(aCollision).asBool();
        collisionOffset    = geometryHandle.child(aCollisionOffset).asFloat();
        contactBulge       = geometryHandle.child(aContactBulge).asFloat();
        bulgeSpread        = geometryHandle.child(aBulgeSpread).asInt();
    }

    // Jiggle off and collision off: nothing to do for this object.
    // The jiggle starts fresh when it is turned back on.
    if (!jiggleEnable && !collision)
    {
        initialized_[geometryIndex] = false;
        return MS::kSuccess;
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
        buildNeighborList(vertexCount, faceVertexCounts, faceVertexIndices, neighborStart, neighborIndices);

        // Different vertices: the maps must be re-read and the simulation restarted (step 5).
        markAllMapsDirty(geometryIndex);
        initialized_[geometryIndex] = false;
    }


    // auto timeCheck = chrono::high_resolution_clock::now();   // TIMING


    // ---- 4. Collision on the goal (no time needed: only this frame's pose) ----
    // The incoming shape is pushed out of the colliders, then squashed around the contact
    // (contact bulge).  With the jiggle on, the simulation then follows this shape;
    // with it off, this is the result.
    // inputPoints keeps the shape from before the collision, for the envelope / weight
    // blend at the output.  It is only copied when there is something to collide with.

    MObjectArray colliderMeshes;
    if (collision)
    {
        MArrayDataHandle colliderHandle = data.inputArrayValue(aColliderMeshes);
        for (unsigned int c = 0; c < colliderHandle.elementCount(); ++c)
        {
            colliderHandle.jumpToArrayElement(c);
            MObject colliderMesh = colliderHandle.inputValue().asMesh();
            if (!colliderMesh.isNull())
                colliderMeshes.append(colliderMesh);
        }
    }

    bool useCollision = (colliderMeshes.length() > 0);

    MPointArray inputPoints;
    if (useCollision)
    {
        inputPoints = goal;

        MDoubleArray pushDepth;
        pushOutOfColliders(goal, colliderMeshes, collisionOffset, pushDepth);

        // Contact bulge (only does work when something touches), then collide again
        // so the bulge itself can not go into a collider
        if (contactBulge > 0.0f && bulgeSpread > 0)
        {
            bool bulged = addContactBulge(goal, inputPoints, pushDepth, neighborStart, neighborIndices,
                                          faceVertexCounts, faceVertexIndices, contactBulge, bulgeSpread);
            if (bulged)
            {
                MDoubleArray secondPushDepth;
                pushOutOfColliders(goal, colliderMeshes, collisionOffset, secondPushDepth);
            }
        }
    }


    // ---- 5. Time difference since the last evaluation, and reset when needed ----
    //   0           -> same frame: no step, the simulation follows the object (see step 8)
    //   1           -> next frame: simulate one step
    //   > 1 or < 0  -> skipped frames or went backward: reset
    //   at or before startFrame -> reset
    // The simulation also resets when it is not initialized: first evaluation,
    // 'enable' or 'jiggleEnable' turned back on, or the vertices changed (step 3).
    //
    // Reset: previous and current points are put on the goal, so every point starts
    // at rest with no speed.  No simulation step this frame.
    //
    // runJiggle: does the simulation run this frame?  Off when the jiggle is off,
    // and on reset frames.  Then the output is simply the (collided) goal.

    bool runJiggle = jiggleEnable;

    // Jiggle off: start fresh when it is turned back on
    if (!jiggleEnable)
        initialized_[geometryIndex] = false;

    double timeDifference = frame - lastFrame_[geometryIndex];
    bool   timeJumped     = (timeDifference > 1.0 || timeDifference < 0.0 || frame <= startFrame);

    if (jiggleEnable && (timeJumped || !initialized_[geometryIndex]))
    {
        currentPoints  = goal;
        previousPoints = goal;
        lastGoal       = goal;
        lastFrame_[geometryIndex]   = frame;
        initialized_[geometryIndex] = true;
        runJiggle = false;
    }

    // No simulation and nothing collided: the incoming shape is already the right result
    if (!runJiggle && !useCollision)
        return MS::kSuccess;


    // ---- 6. Copy the maps from Maya, only the ones that changed ----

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


    // ---- 7. Normals of the goal, only if a feature needs them ----
    // Step 8 (volume preservation, directional bias) needs the vertex normals,
    // step 9 (fold fix) the face normals.
    // All are off by default, and all need the simulation to run this frame (runJiggle);
    // otherwise the normals are not computed at all.
    // Computed from the goal, which is already in world space like the simulation.

    bool useMaxDisplacement    = (runJiggle && maxDisplacement > 0.0f);
    bool useVolumePreservation = (runJiggle && volumePreservation != 0.0f);
    bool useDirectionalBias    = (runJiggle && directionalBias != 0.0f);
    bool useFoldFix            = (runJiggle && foldIterations > 0 && foldCorrection > 0.0f);   // off if either is 0

    MVectorArray goalFaceNormals;
    MVectorArray goalVertexNormals;

    if (useVolumePreservation || useDirectionalBias || useFoldFix)
        computeNormals(goal, faceVertexCounts, faceVertexIndices, goalFaceNormals, goalVertexNormals);

    unsigned int faceCount = faceVertexCounts.length();


    // auto timeNormals = chrono::high_resolution_clock::now();   // TIMING


    // ---- 8. Simulate (only when runJiggle, see step 5) ----
    // Same frame, but the object moved (playback off, user moving it):
    // Both loops below are multithreaded: each vertex only reads and writes its own [i].
    if (runJiggle && timeDifference == 0.0)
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
    else if (runJiggle)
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


    // ---- 9. Fix folded faces (off by default) ----
    // A face is folded when its simulated normal points against its goal normal
    // (dot product below 0).  Every vertex of a folded face is pulled toward the
    // goal and slowed down.  Fixing one face can fold its neighbour, so repeat
    // a few times, and stop early when nothing is folded anymore.

    // useFoldFix (step 7): on only if BOTH foldIterations and foldCorrection are above 0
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

    if (runJiggle)
    {
        lastFrame_[geometryIndex] = frame;
        lastGoal                  = goal;
    }


    // auto timeFold = chrono::high_resolution_clock::now();   // TIMING


    // ---- 10. Output: blend from the incoming shape toward the result, back to object space ----
    // Result:          the simulated point, or the (collided) goal when the jiggle did not run.
    // Incoming shape:  the goal from before the collision (inputPoints), or the goal itself.
    // envelope x weight x weight map:  0 = the incoming shape, 1 = the full result.

    MMatrix worldToLocal = localToWorld.inverse();
    MPointArray result(vertexCount);

    // Multithreaded: each vertex only writes its own result[i]
    #pragma omp parallel for if (vertexCount >= kParallelMinVertices)
    for (int i = 0; i < (int)vertexCount; ++i)
    {
        MPoint finalPoint = goal[i];
        if (runJiggle)
            finalPoint = currentPoints[i];

        MPoint startPoint = goal[i];
        if (useCollision)
            startPoint = inputPoints[i];

        float amount = envelopeValue * weight * weightMap[i];

        MPoint blended = startPoint + (finalPoint - startPoint) * amount;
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
