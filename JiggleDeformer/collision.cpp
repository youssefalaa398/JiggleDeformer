#include "collision.h"

#include "constants.h"
#include "meshTopology.h"

#include <maya/MFnMesh.h>
#include <maya/MDoubleArray.h>
#include <maya/MFnGeometryData.h>
#include <maya/MMeshIntersector.h>
#include <maya/MBoundingBox.h>
#include <maya/MMatrix.h>
#include <maya/MVectorArray.h>

#include <algorithm>
#include <functional>
#include <limits>
#include <memory>
#include <queue>
#include <utility>
#include <vector>

namespace
{
struct Collider
{
    MObject mesh;
    MMatrix toWorld;
    MMatrix toLocal;
    MMatrix normalMatrix;
    MBoundingBox bounds;
    std::unique_ptr<MMeshIntersector> intersector;
};

std::vector<Collider> prepareColliders(const MObjectArray& meshes, double offset)
{
    std::vector<Collider> colliders;
    colliders.reserve(meshes.length());
    for (unsigned int i = 0; i < meshes.length(); ++i)
    {
        Collider collider;
        collider.mesh = meshes[i];
        MStatus status;
        MFnGeometryData data(collider.mesh, &status);
        if (!status || !data.getMatrix(collider.toWorld) || collider.toWorld.isSingular())
            continue;

        MFnMesh mesh(collider.mesh, &status);
        MPointArray points;
        if (!status || !mesh.getPoints(points) || points.length() == 0)
            continue;

        for (unsigned int j = 0; j < points.length(); ++j)
            collider.bounds.expand(points[j] * collider.toWorld);
        const MVector grow(offset, offset, offset);
        collider.bounds.expand(collider.bounds.min() - grow);
        collider.bounds.expand(collider.bounds.max() + grow);
        collider.toLocal = collider.toWorld.inverse();
        collider.normalMatrix = collider.toLocal.transpose();
        colliders.push_back(std::move(collider));
    }
    return colliders;
}

void pushOutOfColliders(MPointArray& points, std::vector<Collider>& colliders, float offset,
                        const MFloatArray& strength, MDoubleArray* pushDepth,
                        const MIntArray* movedByBulge)
{
    const unsigned int count = points.length();
    MBoundingBox pointsBox;
    for (unsigned int i = 0; i < count; ++i)
        pointsBox.expand(points[i]);

    for (Collider& collider : colliders)
    {
        if (!collider.bounds.intersects(pointsBox))
            continue;

        if (!collider.intersector)
        {
            auto intersector = std::make_unique<MMeshIntersector>();
            if (!intersector->create(collider.mesh))
                continue;
            collider.intersector = std::move(intersector);
        }

        int moved = 0;
        #pragma omp parallel for if (count >= kParallelMinVertices) reduction(|:moved)
        for (int i = 0; i < static_cast<int>(count); ++i)
        {
            if ((movedByBulge && !(*movedByBulge)[i]) ||
                strength[i] <= 0.0f || !collider.bounds.contains(points[i]))
                continue;

            MPointOnMesh closest;
            if (!collider.intersector->getClosestPoint(points[i] * collider.toLocal, closest))
                continue;

            const MPoint surfacePoint = MPoint(closest.getPoint()) * collider.toWorld;
            MVector normal = MVector(closest.getNormal()) * collider.normalMatrix;
            if (normal.length() == 0.0)
                continue;
            normal.normalize();

            const double distanceOut = (points[i] - surfacePoint) * normal;
            if (distanceOut < offset)
            {
                const MPoint pushedOut = surfacePoint + normal * offset;
                points[i] += (pushedOut - points[i]) * strength[i];
                if (pushDepth)
                    (*pushDepth)[i] += (offset - distanceOut) * strength[i];
                moved = 1;
            }
        }

        // Earlier colliders can push points into the bounds of later colliders.
        if (moved)
            for (unsigned int i = 0; i < count; ++i)
                pointsBox.expand(points[i]);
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
//   spreadPasses         spread in multiples of the mean contact-border edge length
// Returns true if anything was bulged (then the caller collides the points again,
// so the bulge itself can not go into a collider).
//
// How:
//   1. normals and the surface area around each point (a point on a dense area of the
//      mesh stands for less surface, so it counts for less volume)
//   2. the volume pushed in:  sum of  push depth x area  of the touching points
//   3. distance along the surface from the contact boundary
//   4. weight: taper at the contact and spread boundaries, then smooth across neighbors
//   5. scale the weights so the bulge volume  (sum of  weight x area x scale)
//      equals the volume pushed in, times bulgeAmount
//   6. push the points of the rings out along their normal by  weight x scale
static bool addContactBulge(MPointArray&        points,
                     const MPointArray&  pointsBeforeContact,
                     const MDoubleArray& pushDepth,
                     const MIntArray&    neighborStart,
                     const MIntArray&    neighborIndices,
                     const MIntArray&    faceVertexCounts,
                     const MIntArray&    faceVertexIndices,
                     const MFloatArray&  strength,
                     float               bulgeAmount,
                     int                 spreadPasses,
                     MIntArray&          movedByBulge)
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


    // Estimate where each crossing edge meets the contact surface. On a plane
    // this follows the actual contact line even when it passes between rows.
    // Use the edge midpoint where the local contact direction is ambiguous.
    using DistanceEntry = std::pair<double, unsigned int>;
    std::priority_queue<DistanceEntry, std::vector<DistanceEntry>, std::greater<>> pending;
    std::vector<double> distance(pointCount, std::numeric_limits<double>::infinity());
    double boundaryLength = 0.0;
    size_t boundaryEdgeCount = 0;
    for (unsigned int i = 0; i < pointCount; ++i)
    {
        if (pushDepth[i] <= 0.0)
            continue;
        const MVector outward = (points[i] - pointsBeforeContact[i]).normal();
        for (int n = neighborStart[i]; n < neighborStart[i + 1]; ++n)
        {
            const unsigned int neighbor = neighborIndices[n];
            if (pushDepth[neighbor] > 0.0)
                continue;
            const MVector edge = pointsBeforeContact[neighbor] - pointsBeforeContact[i];
            const double length = edge.length();
            if (length <= 0.0)
                continue;
            boundaryLength += length;
            ++boundaryEdgeCount;
            const double projectedLength = edge * outward;
            const double penetration = pushDepth[i] / strength[i];
            const double boundaryFraction = projectedLength >= penetration
                ? penetration / projectedLength : 0.5;
            distance[neighbor] = std::min(distance[neighbor], (1.0 - boundaryFraction) * length);
        }
    }
    if (boundaryEdgeCount == 0)
        return false;

    const double edgeLength = boundaryLength / boundaryEdgeCount;
    const double outerBoundary = spreadPasses * edgeLength;
    for (unsigned int i = 0; i < pointCount; ++i)
        if (distance[i] < outerBoundary)
            pending.emplace(distance[i], i);

    std::vector<unsigned int> frontier;
    while (!pending.empty())
    {
        const auto [currentDistance, i] = pending.top();
        pending.pop();
        if (currentDistance > distance[i])
            continue;

        frontier.push_back(i);
        for (int n = neighborStart[i]; n < neighborStart[i + 1]; ++n)
        {
            const unsigned int neighbor = neighborIndices[n];
            if (pushDepth[neighbor] > 0.0)
                continue;
            const double candidate = currentDistance +
                pointsBeforeContact[i].distanceTo(pointsBeforeContact[neighbor]);
            if (candidate < outerBoundary && candidate < distance[neighbor])
            {
                distance[neighbor] = candidate;
                pending.emplace(candidate, neighbor);
            }
        }
    }

    std::vector<double> weight(pointCount, 0.0);
    const auto smoothstep = [](double t) { return t * t * (3.0 - 2.0 * t); };
    const double innerWidth = edgeLength * std::clamp(double(spreadPasses) / 2.0, 1.0, 3.0);
    for (const unsigned int i : frontier)
    {
        const double fadeIn = smoothstep(std::min(distance[i] / innerWidth, 1.0));
        const double fadeOut = smoothstep(1.0 - distance[i] / outerBoundary);
        weight[i] = fadeIn * fadeOut;
    }

    // Smooth local variations in the distance field while keeping both boundaries fixed.
    // Apply the paint mask afterward so smoothing cannot bleed onto masked vertices.
    std::vector<double> smoothed(pointCount, 0.0);
    for (int pass = 0; pass < 2; ++pass)
    {
        for (const unsigned int i : frontier)
        {
            const int begin = neighborStart[i];
            const int end = neighborStart[i + 1];
            double sum = 0.0;
            for (int n = begin; n < end; ++n)
                sum += weight[neighborIndices[n]];
            smoothed[i] = 0.5 * (weight[i] + sum / (end - begin));
        }
        weight.swap(smoothed);
    }

    double weightedArea = 0.0;
    for (const unsigned int i : frontier)
    {
        weight[i] *= strength[i];
        weightedArea += weight[i] * pointArea[i];
    }

    if (weightedArea <= 0.0)
        return false;


    // ---- 5. Scale: the bulge volume equals the volume pushed in, times bulgeAmount ----

    movedByBulge = MIntArray(pointCount, 0);
    double scale = (pushedVolume / weightedArea) * bulgeAmount;


    // ---- 6. Push the ring points out along their normal ----
    // The normals of the shape before the contact: around the flattened area
    // the original surface direction is the right "outward".

    #pragma omp parallel for if (pointCount >= kParallelMinVertices)
    for (int i = 0; i < (int)pointCount; ++i)
    {
        if (weight[i] > 0.0 && vertexNormals[i].length() > 0.0)
        {
            points[i] += vertexNormals[i] * (weight[i] * scale);
            movedByBulge[i] = 1;
        }
    }

    return true;
}


bool collidePoints(MPointArray& points, MPointArray& beforeContact,
                   const MObjectArray& colliderMeshes, const GeometrySettings& settings,
                   const GeometryState& state)
{
    auto colliders = prepareColliders(colliderMeshes, settings.collisionOffset);
    if (colliders.empty() || points.length() == 0)
        return false;

    beforeContact = points;
    const bool useBulge = settings.contactBulge > 0.0f && settings.bulgeSpread > 0;
    MDoubleArray pushDepth(useBulge ? points.length() : 0, 0.0);
    pushOutOfColliders(points, colliders, settings.collisionOffset, state.contactMap,
                       useBulge ? &pushDepth : nullptr, nullptr);

    MIntArray movedByBulge;
    if (useBulge && addContactBulge(points, beforeContact, pushDepth,
                                   state.neighborStart, state.neighborIndices,
                                   state.faceVertexCounts, state.faceVertexIndices,
                                   state.contactMap, settings.contactBulge, settings.bulgeSpread,
                                   movedByBulge))
        pushOutOfColliders(points, colliders, settings.collisionOffset, state.contactMap, nullptr, &movedByBulge);
    return true;
}
