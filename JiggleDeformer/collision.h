#pragma once

// Collision helpers: pushing points out of collider meshes, and the contact bulge.
// Plain functions that do not depend on the node.
// pushOutOfColliders() uses Maya's MMeshIntersector, so it is Maya-specific for now.
// Each function is explained above its definition in collision.cpp.

#include <maya/MPointArray.h>
#include <maya/MObjectArray.h>
#include <maya/MDoubleArray.h>
#include <maya/MIntArray.h>


// Pushes points that are inside any collider mesh back out onto its surface
void pushOutOfColliders(MPointArray&        points,
                        const MObjectArray& colliderMeshes,
                        float               offset,
                        MDoubleArray&       pushDepth);

// Squash around the contact: the volume pushed in comes back out around it
bool addContactBulge(MPointArray&        points,
                     const MPointArray&  pointsBeforeContact,
                     const MDoubleArray& pushDepth,
                     const MIntArray&    neighborStart,
                     const MIntArray&    neighborIndices,
                     const MIntArray&    faceVertexCounts,
                     const MIntArray&    faceVertexIndices,
                     float               bulgeAmount,
                     int                 spreadPasses);
