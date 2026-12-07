#include "collision.h"

#include "constants.h"
#include "meshTopology.h"

#include <maya/MFnMesh.h>
#include <maya/MFnGeometryData.h>
#include <maya/MMeshIntersector.h>
#include <maya/MBoundingBox.h>
#include <maya/MMatrix.h>
#include <maya/MVectorArray.h>

// Write  min, max ...  instead of  std::min, std::max ...
using namespace std;


// Pushes every point that is inside a collider mesh back out onto its surface,
// plus 'offset' (a thickness: the points stay that far in front of the collider).
//   points          the points to correct, in world space (changed in place)
//   colliderMeshes  the collider meshes, in world space (from their worldMesh)
//   offset          the thickness, in scene units
//   strength        one per point, 0-1 (the contact map): how much of the push it gets.
//                   0 = never pushed (it goes through the colliders, and costs nothing)
//   pushDepth       output, one per point: how far it was pushed out (0 = not touching)
// A point is inside when it lies behind the collider surface: the vector from the
// closest point on the collider to our point goes against the collider's normal.
// So colliders should be closed meshes with normals pointing outward.
//
// Two phases, like a game physics engine:
//   broad phase:  a collider whose bounding box does not reach the points is skipped
//                 completely (almost free), and so is every point outside a collider's box
//   narrow phase: only for what is left, the exact closest point on the collider
void pushOutOfColliders(MPointArray&        points,
                        const MObjectArray& colliderMeshes,
                        float               offset,
                        const MFloatArray&  strength,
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
            // Painted out of the contact map, or outside the collider's box: skip it
            if (strength[i] <= 0.0f || !colliderBox.contains(points[i]))
                continue;

            MPointOnMesh closest;
            intersector.getClosestPoint(points[i], closest);

            // Back to world space
            MPoint  surfacePoint  = MPoint(closest.getPoint()) * colliderMatrix;
            MVector surfaceNormal = MVector(closest.getNormal()) * normalMatrix;
            surfaceNormal.normalize();

            // How far the point is in front of the collider surface (negative = inside)
            double distanceOut = (points[i] - surfacePoint) * surfaceNormal;

            // Inside, or closer than the offset: move it toward the surface, 'offset' in front
            // of it (all the way with strength 1, part of the way below 1), and remember how
            // far it was pushed (used by the contact bulge)
            if (distanceOut < offset)
            {
                MPoint pushedOut = surfacePoint + surfaceNormal * offset;
                points[i]    = points[i] + (pushedOut - points[i]) * strength[i];
                pushDepth[i] = pushDepth[i] + (offset - distanceOut) * strength[i];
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
//   strength             one per point, 0-1 (the contact map): how much bulge it may take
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
//   4. weight: a smooth falloff, 1 next to the contact down to 0 at the last ring,
//      times the point's strength (painted out of the contact map = no bulge there)
//   5. scale the weights so the bulge volume  (sum of  weight x area x scale)
//      equals the volume pushed in, times bulgeAmount
//   6. push the points of the rings out along their normal by  weight x scale
bool addContactBulge(MPointArray&        points,
                     const MPointArray&  pointsBeforeContact,
                     const MDoubleArray& pushDepth,
                     const MIntArray&    neighborStart,
                     const MIntArray&    neighborIndices,
                     const MIntArray&    faceVertexCounts,
                     const MIntArray&    faceVertexIndices,
                     const MFloatArray&  strength,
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
            weight[i] = t * t * (3.0 - 2.0 * t) * strength[i];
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
