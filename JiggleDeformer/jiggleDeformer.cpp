#include "jiggleDeformer.h"

#include <maya/MFnNumericAttribute.h>
#include <maya/MFnUnitAttribute.h>
#include <maya/MFnMatrixAttribute.h>
#include <maya/MFnCompoundAttribute.h>
#include <maya/MFnTypedAttribute.h>
#include <maya/MFnMesh.h>
#include <maya/MFnGeometryData.h>
#include <maya/MMeshIntersector.h>
#include <maya/MBoundingBox.h>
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
#include <vector>
// TIMING (performance test): uncomment every "TIMING" line in this file to measure again
// #include <chrono>
// #include <cstdio>

// Write  clamp, map ...  instead of  std::clamp, std::map ...
using namespace std;


// 0x00000 - 0x7ffff is Autodesk's range for local/internal plugins.
// Register a unique block with Autodesk before distributing the plugin.
const MTypeId JiggleDeformer::kTypeId(0x00070001);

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
MObject JiggleDeformer::aWorldMatrix;


// Default slider values
const float kDefaultWeight             = 1.0f;
const float kDefaultStiffness          = 0.5f;
const float kDefaultDamping            = 0.3f;
const float kDefaultDirectionalBias    = 0.0f;
const float kDefaultVolumePreservation = 0.0f;
const float kDefaultMaxDisplacement    = 3.0f;
const float kDefaultCollisionOffset    = 0.0f;
const float kDefaultContactBulge       = 1.0f;
const int   kDefaultBulgeSpread        = 10;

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
    MFnTypedAttribute    tAttr;

    // ---- Global attributes ----

    aEnable = nAttr.create("enable", "ena", MFnNumericData::kBoolean, true);
    nAttr.setKeyable(true);
    addAttribute(aEnable);
    attributeAffects(aEnable, outputGeom);

    // The jiggle simulation on/off.  Off: no simulation and no time needed; with collision
    // on, the node works as a pure contact deformer.  The jiggle starts fresh when turned back on.
    aJiggleEnable = nAttr.create("jiggleEnable", "jen", MFnNumericData::kBoolean, true);
    nAttr.setKeyable(true);
    addAttribute(aJiggleEnable);
    attributeAffects(aJiggleEnable, outputGeom);

    // The meshes to collide against, one per element, connected from each collider's
    // worldMesh[0] (so they are already in world space).  Set up by the Python tool.
    // Hidden: internal connections, no need to show them in the Attribute Editor.
    aColliderMeshes = tAttr.create("colliderMeshes", "cmsh", MFnData::kMesh);
    tAttr.setArray(true);
    tAttr.setHidden(true);
    addAttribute(aColliderMeshes);
    attributeAffects(aColliderMeshes, outputGeom);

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
    attributeAffects(aCollision,          outputGeom);
    attributeAffects(aCollisionOffset,    outputGeom);
    attributeAffects(aContactBulge,       outputGeom);
    attributeAffects(aBulgeSpread,        outputGeom);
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


// From the face list, builds for every vertex the list of vertices it shares an edge with.
// All lists are stored back to back in one array (fast to read, no small allocations):
//   neighborIndices   every vertex's neighbours, one vertex after another
//   neighborStart     where each vertex's neighbours begin;  pointCount + 1 entries, so the
//                     neighbours of vertex i are  neighborIndices[neighborStart[i] ... neighborStart[i+1] - 1]
// An edge shared by two faces is only stored once.
// The output arrays are cleared here, so they can be passed in with old data.
void JiggleDeformer::buildNeighborList(unsigned int     pointCount,
                                       const MIntArray& faceVertexCounts,
                                       const MIntArray& faceVertexIndices,
                                       MIntArray&       neighborStart,
                                       MIntArray&       neighborIndices)
{
    // ---- 1. One growing list per vertex ----

    vector<vector<int>> lists(pointCount);


    // ---- 2. Every edge of every face: a -> b  (% count wraps the last one back to the first) ----

    unsigned int offset = 0;
    for (unsigned int f = 0; f < faceVertexCounts.length(); ++f)
    {
        int count = faceVertexCounts[f];

        for (int j = 0; j < count; ++j)
        {
            int a = faceVertexIndices[offset + j];
            int b = faceVertexIndices[offset + (j + 1) % count];

            // Add b to a's list and a to b's list, unless already there (shared edge)
            if (find(lists[a].begin(), lists[a].end(), b) == lists[a].end())
                lists[a].push_back(b);
            if (find(lists[b].begin(), lists[b].end(), a) == lists[b].end())
                lists[b].push_back(a);
        }

        offset += count;
    }


    // ---- 3. Store all lists back to back ----

    neighborStart.setLength(pointCount + 1);
    neighborIndices.clear();

    for (unsigned int i = 0; i < pointCount; ++i)
    {
        neighborStart[i] = neighborIndices.length();
        for (unsigned int n = 0; n < lists[i].size(); ++n)
            neighborIndices.append(lists[i][n]);
    }
    neighborStart[pointCount] = neighborIndices.length();
}


// Pushes every point that is inside a collider mesh back out onto its surface,
// plus 'offset' (a thickness: the points stay that far in front of the collider).
//   points          the points to correct, in world space (changed in place)
//   colliderMeshes  the collider meshes, in world space (from their worldMesh)
//   offset          the thickness, in scene units
//   pushDepth       output, one per point: how far it was pushed out (0 = not touching)
// A point is inside when it lies behind the collider surface: the vector from the
// closest point on the collider to our point goes against the collider's normal.
// So colliders should be closed meshes with normals pointing outward.
//
// Two phases, like a game physics engine:
//   broad phase:  a collider whose bounding box does not reach the points is skipped
//                 completely (almost free), and so is every point outside a collider's box
//   narrow phase: only for what is left, the exact closest point on the collider
void JiggleDeformer::pushOutOfColliders(MPointArray&        points,
                                        const MObjectArray& colliderMeshes,
                                        float               offset,
                                        MDoubleArray&       pushDepth)
{
    unsigned int pointCount = points.length();

    pushDepth = MDoubleArray(pointCount, 0.0);


    // ---- 1. Bounding box of the points ----

    MBoundingBox pointsBox;
    for (unsigned int i = 0; i < pointCount; ++i)
        pointsBox.expand(points[i]);


    // ---- 2. Each collider ----

    for (unsigned int c = 0; c < colliderMeshes.length(); ++c)
    {
        // A copy, because MMeshIntersector::create() needs a non-const MObject
        MObject colliderMesh = colliderMeshes[c];

        // worldMesh data keeps the collider's LOCAL vertex positions, with its world
        // matrix stored next to them.  Every use below needs this matrix to be in world space.
        MMatrix colliderMatrix;
        MFnGeometryData(colliderMesh).getMatrix(colliderMatrix);

        // Bounding box of the collider in world space, grown by the offset on every side
        MFnMesh colliderFn(colliderMesh);
        MPointArray colliderPoints;
        colliderFn.getPoints(colliderPoints);

        MBoundingBox colliderBox;
        for (unsigned int j = 0; j < colliderPoints.length(); ++j)
            colliderBox.expand(colliderPoints[j] * colliderMatrix);

        MVector grow(offset, offset, offset);
        colliderBox.expand(colliderBox.min() - grow);
        colliderBox.expand(colliderBox.max() + grow);

        // Broad phase: too far away to touch any point, skip this collider
        if (!colliderBox.intersects(pointsBox))
            continue;

        // Narrow phase: build the closest-point search for this collider.
        // create() is heavy, which is why far-away colliders were skipped above.
        // With the matrix, the search takes WORLD query points, but returns the closest
        // point and normal in the collider's LOCAL space (tested), so they are converted
        // back below.  Normals use the inverse transpose, which stays correct even
        // when the collider is scaled unevenly.
        MMeshIntersector intersector;
        if (intersector.create(colliderMesh, colliderMatrix) != MS::kSuccess)
            continue;

        MMatrix normalMatrix = colliderMatrix.inverse().transpose();

        // Multithreaded: each point only changes itself, and Maya's documentation says
        // getClosestPoint() is safe to call from several threads at once.
        #pragma omp parallel for if (pointCount >= kParallelMinVertices)
        for (int i = 0; i < (int)pointCount; ++i)
        {
            // Outside the collider's box: it cannot be inside the collider
            if (!colliderBox.contains(points[i]))
                continue;

            MPointOnMesh closest;
            intersector.getClosestPoint(points[i], closest);

            // Back to world space
            MPoint  surfacePoint  = MPoint(closest.getPoint()) * colliderMatrix;
            MVector surfaceNormal = MVector(closest.getNormal()) * normalMatrix;
            surfaceNormal.normalize();

            // How far the point is in front of the collider surface (negative = inside)
            double distanceOut = (points[i] - surfacePoint) * surfaceNormal;

            // Inside, or closer than the offset: put it on the surface, 'offset' in front of it,
            // and remember how far it was pushed (used by the contact bulge)
            if (distanceOut < offset)
            {
                points[i]    = surfacePoint + surfaceNormal * offset;
                pushDepth[i] = pushDepth[i] + (offset - distanceOut);
            }
        }
    }
}


// Squash around the contact: the volume the collision pushed in comes back out
// around the contact, so the object looks squashed instead of cut.
//   points               the collided points (changed in place: the bulge is added)
//   pointsBeforeContact  the same points before the collision (their normals and areas are used)
//   pushDepth            from pushOutOfColliders(): how far each point was pushed (0 = not touching)
//   neighborStart, neighborIndices   from buildNeighborList()
//   faceVertexCounts, faceVertexIndices   for the normals and areas
//   bulgeAmount          1 = all the volume pushed in comes back out,  0 = none
//   spreadPasses         how far it spreads, in rings of neighbouring vertices
// Returns true if anything was bulged (then the caller collides the points again,
// so the bulge itself can not go into a collider).
//
// How:
//   1. normals and the surface area around each point (a point on a dense area of the
//      mesh stands for less surface, so it counts for less volume)
//   2. the volume pushed in:  sum of  push depth x area  of the touching points
//   3. rings: how many edges away from the contact each point is (1 = right next to it)
//   4. weight: a smooth falloff, 1 next to the contact down to 0 at the last ring
//   5. scale the weights so the bulge volume  (sum of  weight x area x scale)
//      equals the volume pushed in, times bulgeAmount
//   6. push the points of the rings out along their normal by  weight x scale
bool JiggleDeformer::addContactBulge(MPointArray&        points,
                                     const MPointArray&  pointsBeforeContact,
                                     const MDoubleArray& pushDepth,
                                     const MIntArray&    neighborStart,
                                     const MIntArray&    neighborIndices,
                                     const MIntArray&    faceVertexCounts,
                                     const MIntArray&    faceVertexIndices,
                                     float               bulgeAmount,
                                     int                 spreadPasses)
{
    unsigned int pointCount = points.length();


    // ---- 0. Is anything touching?  If not, nothing to do ----

    bool anyContact = false;
    for (unsigned int i = 0; i < pointCount; ++i)
    {
        if (pushDepth[i] > 0.0)
        {
            anyContact = true;
            break;
        }
    }

    if (!anyContact)
        return false;


    // ---- 1. Normals, and the surface area around each point ----
    // computeNormals() gives face normals that are NOT normalized: their length is
    // twice the face area.  Each face gives an equal share of its area to its points.

    MVectorArray faceNormals;
    MVectorArray vertexNormals;
    computeNormals(pointsBeforeContact, faceVertexCounts, faceVertexIndices, faceNormals, vertexNormals);

    MDoubleArray pointArea(pointCount, 0.0);
    unsigned int offset = 0;
    for (unsigned int f = 0; f < faceVertexCounts.length(); ++f)
    {
        int    count = faceVertexCounts[f];
        double share = (faceNormals[f].length() * 0.5) / count;

        for (int j = 0; j < count; ++j)
        {
            int a = faceVertexIndices[offset + j];
            pointArea[a] = pointArea[a] + share;
        }

        offset += count;
    }


    // ---- 2. The volume pushed in ----

    double pushedVolume = 0.0;
    for (unsigned int i = 0; i < pointCount; ++i)
        pushedVolume = pushedVolume + pushDepth[i] * pointArea[i];

    if (pushedVolume <= 0.0)
        return false;


    // ---- 3. Rings: how many edges away from the contact each point is ----
    // Touching points are ring 0.  Each pass, a point becomes "lowest neighbour ring + 1".
    // Points further than spreadPasses rings keep  noRing  and get no bulge.
    // Multithreaded: each point only writes its own nextRing[i].

    int noRing = spreadPasses + 1;

    MIntArray ring(pointCount, noRing);
    for (unsigned int i = 0; i < pointCount; ++i)
    {
        if (pushDepth[i] > 0.0)
            ring[i] = 0;
    }

    MIntArray nextRing(ring);
    for (int pass = 0; pass < spreadPasses; ++pass)
    {
        #pragma omp parallel for if (pointCount >= kParallelMinVertices)
        for (int i = 0; i < (int)pointCount; ++i)
        {
            int lowest = ring[i];
            for (int n = neighborStart[i]; n < neighborStart[i + 1]; ++n)
            {
                int neighborRing = ring[neighborIndices[n]] + 1;
                if (neighborRing < lowest)
                    lowest = neighborRing;
            }
            nextRing[i] = lowest;
        }

        ring = nextRing;
    }


    // ---- 4. Weight: smooth falloff, 1 next to the contact, 0 past the last ring ----
    //   t = 1 at ring 1 ... down to 1/spreadPasses at the last ring
    //   weight = smoothstep(t) = t x t x (3 - 2t)

    MDoubleArray weight(pointCount, 0.0);
    double weightedArea = 0.0;

    for (unsigned int i = 0; i < pointCount; ++i)
    {
        if (ring[i] >= 1 && ring[i] <= spreadPasses)
        {
            double t = 1.0 - double(ring[i] - 1) / double(spreadPasses);
            weight[i] = t * t * (3.0 - 2.0 * t);
            weightedArea = weightedArea + weight[i] * pointArea[i];
        }
    }

    if (weightedArea <= 0.0)
        return false;


    // ---- 5. Scale: the bulge volume equals the volume pushed in, times bulgeAmount ----

    double scale = (pushedVolume / weightedArea) * bulgeAmount;


    // ---- 6. Push the ring points out along their normal ----
    // The normals of the shape before the contact: around the flattened area
    // the original surface direction is the right "outward".

    #pragma omp parallel for if (pointCount >= kParallelMinVertices)
    for (int i = 0; i < (int)pointCount; ++i)
    {
        if (weight[i] > 0.0)
            points[i] = points[i] + vertexNormals[i] * (weight[i] * scale);
    }

    return true;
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
