#pragma once

// Collision helpers: pushing points out of collider meshes, and the contact bulge.
// Plain functions that do not depend on the node.
// pushOutOfColliders() uses Maya's MMeshIntersector, so it is Maya-specific for now.
// Each function is explained above its definition in collision.cpp.

#include <maya/MPointArray.h>
#include <maya/MObjectArray.h>
#include <maya/MDoubleArray.h>
#include <maya/MFloatArray.h>
#include <maya/MIntArray.h>


// Pushes points that are inside any collider mesh back out onto its surface,
// each by its strength (the contact map)
void pushOutOfColliders(MPointArray&        points,
                        const MObjectArray& colliderMeshes,
                        float               offset,
                        const MFloatArray&  strength,
                        MDoubleArray&       pushDepth);

// Squash around the contact: the volume pushed in comes back out around it,
// only where the strength (the contact map) allows
bool addContactBulge(MPointArray&        points,
                     const MPointArray&  pointsBeforeContact,
                     const MDoubleArray& pushDepth,
                     const MIntArray&    neighborStart,
                     const MIntArray&    neighborIndices,
                     const MIntArray&    faceVertexCounts,
                     const MIntArray&    faceVertexIndices,
                     const MFloatArray&  strength,
                     float               bulgeAmount,
                     int                 spreadPasses);
