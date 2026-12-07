#pragma once

// The data of the jiggleDeformer, grouped in three structs:
//   GlobalSettings    the node's global attributes, read once per evaluation
//   GeometrySettings  one deformed object's  perGeometry[i]  attributes, read once per evaluation
//   GeometryState     everything stored for one deformed object between evaluations

#include "constants.h"

#include <maya/MPointArray.h>
#include <maya/MIntArray.h>
#include <maya/MFloatArray.h>


// The node's global attributes (see jiggleAttributes.cpp for what each one does)
struct GlobalSettings
{
    float  envelope           = 1.0f;
    bool   jiggleEnable       = true;
    double frame              = 0.0;
    double startFrame         = 1.0;
    float  stiffnessMagnitude = 1.0f;
    float  dampingMagnitude   = 1.0f;
    float  foldCorrection     = 0.5f;
    int    foldIterations     = 0;
};


// One deformed object's settings:  perGeometry[i]  on the node.
// The defaults are used when perGeometry[i] does not exist yet (never touched by the user).
struct GeometrySettings
{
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
};


// Everything stored for one deformed object between evaluations.
// Per-vertex arrays are in iteration order: element i belongs to vertex id  membership[i].
struct GeometryState
{
    // ---- Simulation (world space) ----
    // The speed of a point is not stored: it is  currentPoints - previousPoints.
    MPointArray currentPoints;       // where each point is now
    MPointArray previousPoints;      // where each point was last frame
    MPointArray lastGoal;            // the goal of the last evaluation
    double      lastFrame   = 0.0;
    bool        initialized = false; // false = reset the simulation at the next evaluation

    // ---- Vertices affected by the deformer ----
    MIntArray   membership;          // vertex id at each position i
    int         maxVertexId = 0;     // the biggest vertex id in membership

    // ---- Topology, rebuilt only when the vertices change ----
    // Faces whose vertices are all deformed, back to back, as positions i (see meshTopology.h)
    MIntArray   faceVertexCounts;
    MIntArray   faceVertexIndices;
    // Neighbours of position i:  neighborIndices[ neighborStart[i] ... neighborStart[i+1] - 1 ]
    MIntArray   neighborStart;
    MIntArray   neighborIndices;

    // ---- Painted maps, copied from Maya only when they change ----
    MFloatArray weightMap;           // Maya's built-in weightList: everything the deformer does
    MFloatArray stiffnessMap;        // jiggle: spring strength
    MFloatArray dampingMap;          // jiggle: how fast it dies out
    MFloatArray jiggleMap;           // jiggle: how much of it shows
    MFloatArray contactMap;          // collision: where vertices may be pushed out
    bool        weightMapDirty    = true;
    bool        stiffnessMapDirty = true;
    bool        dampingMapDirty   = true;
    bool        jiggleMapDirty    = true;
    bool        contactMapDirty   = true;

    void markAllMapsDirty()
    {
        weightMapDirty    = true;
        stiffnessMapDirty = true;
        dampingMapDirty   = true;
        jiggleMapDirty    = true;
        contactMapDirty   = true;
    }
};
