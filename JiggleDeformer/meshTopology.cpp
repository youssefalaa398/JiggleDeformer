#include "meshTopology.h"

#include <maya/MFnMesh.h>

#include <algorithm>
#include <vector>

// Write  vector, find ...  instead of  std::vector, std::find ...
using namespace std;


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
void buildFaceList(const MObject&   mesh,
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
void computeNormals(const MPointArray& points,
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
void buildNeighborList(unsigned int     pointCount,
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
