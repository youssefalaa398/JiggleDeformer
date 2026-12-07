#pragma once

// Mesh topology and geometry helpers: plain functions that do not depend on the node,
// so they can be read, tested and reused on their own (e.g. by a future DCC-agnostic core).
// Each function is explained above its definition in meshTopology.cpp.

#include <maya/MObject.h>
#include <maya/MIntArray.h>
#include <maya/MPointArray.h>
#include <maya/MVectorArray.h>


// The faces whose vertices are all deformed, as positions in our arrays
void buildFaceList(const MObject&   mesh,
                   const MIntArray& membership,
                   int              maxVertexId,
                   MIntArray&       faceVertexCounts,
                   MIntArray&       faceVertexIndices);

// Face normals and vertex normals of any set of points
void computeNormals(const MPointArray& points,
                    const MIntArray&   faceVertexCounts,
                    const MIntArray&   faceVertexIndices,
                    MVectorArray&      faceNormals,
                    MVectorArray&      vertexNormals);

// Which vertices share an edge with each vertex, from the face list
void buildNeighborList(unsigned int     pointCount,
                       const MIntArray& faceVertexCounts,
                       const MIntArray& faceVertexIndices,
                       MIntArray&       neighborStart,
                       MIntArray&       neighborIndices);
