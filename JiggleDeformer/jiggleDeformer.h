#pragma once

#include <maya/MPxDeformerNode.h>
#include <maya/MTypeId.h>
#include <maya/MPointArray.h>
#include <maya/MVectorArray.h>
#include <maya/MFloatArray.h>
#include <maya/MIntArray.h>
#include <maya/MObjectArray.h>

#include <maya/MDoubleArray.h>

#include <map>

// Write  map  instead of  std::map.
// Only map is brought in here (not the whole std), because every file that
// includes this header gets it too.
using std::map;


class JiggleDeformer : public MPxDeformerNode
{
public:
    static void*   creator();
    static MStatus initialize();

    MStatus deform(MDataBlock& data, MItGeometry& itGeo,
                   const MMatrix& localToWorld, unsigned int geometryIndex) override;

    MStatus setDependentsDirty(const MPlug& plug, MPlugArray& affectedPlugs) override;

    static const MTypeId kTypeId;

    // ---- Global attributes ----
    static MObject aEnable;
    static MObject aJiggleEnable;
    static MObject aColliderMeshes;
    static MObject aTime;
    static MObject aStartFrame;
    static MObject aStiffnessMagnitude;
    static MObject aDampingMagnitude;
    static MObject aFoldCorrection;
    static MObject aFoldIterations;

    // ---- Per geometry attributes:  perGeometry[i] matches input[i] ----
    static MObject aPerGeometry;
    static MObject aWeight;
    static MObject aStiffness;
    static MObject aDamping;
    static MObject aDirectionalBias;
    static MObject aVolumePreservation;
    static MObject aMaxDisplacement;
    static MObject aMeshEditMode;
    static MObject aCollision;
    static MObject aCollisionOffset;
    static MObject aContactBulge;
    static MObject aBulgeSpread;
    static MObject aStiffnessMap;
    static MObject aDampingMap;
    static MObject aWorldMatrix;

private:
    void markAllMapsDirty(unsigned int geometryIndex);

    // The faces whose vertices are all deformed, as positions in our arrays (see the .cpp)
    void buildFaceList(const MObject&   mesh,
                       const MIntArray& membership,
                       int              maxVertexId,
                       MIntArray&       faceVertexCounts,
                       MIntArray&       faceVertexIndices);

    // Face normals and vertex normals of any set of points (see the .cpp)
    void computeNormals(const MPointArray& points,
                        const MIntArray&   faceVertexCounts,
                        const MIntArray&   faceVertexIndices,
                        MVectorArray&      faceNormals,
                        MVectorArray&      vertexNormals);

    // Which vertices share an edge with each vertex, from the face list (see the .cpp)
    void buildNeighborList(unsigned int     pointCount,
                           const MIntArray& faceVertexCounts,
                           const MIntArray& faceVertexIndices,
                           MIntArray&       neighborStart,
                           MIntArray&       neighborIndices);

    // Pushes points that are inside any collider mesh back out onto its surface (see the .cpp)
    void pushOutOfColliders(MPointArray&        points,
                            const MObjectArray& colliderMeshes,
                            float               offset,
                            MDoubleArray&       pushDepth);

    // Squash around the contact: the volume pushed in comes back out around it (see the .cpp)
    bool addContactBulge(MPointArray&        points,
                         const MPointArray&  pointsBeforeContact,
                         const MDoubleArray& pushDepth,
                         const MIntArray&    neighborStart,
                         const MIntArray&    neighborIndices,
                         const MIntArray&    faceVertexCounts,
                         const MIntArray&    faceVertexIndices,
                         float               bulgeAmount,
                         int                 spreadPasses);

    // Every map below is keyed by the geometry index (the i in input[i]),
    // so each connected geometry has its own values.
    // Per-vertex arrays are in iteration order: element v belongs to membership_[i][v].

    // ---- Simulation state (must survive from one frame to the next) ----
    // The speed of a point is not stored: it is  currentPoints_ - previousPoints_.
    map<unsigned int, MPointArray>  currentPoints_;   // world space, where the point is now
    map<unsigned int, MPointArray>  previousPoints_;  // world space, where the point was last frame
    map<unsigned int, MPointArray>  lastGoal_;        // world space goal of the last evaluation
    map<unsigned int, double>       lastFrame_;
    map<unsigned int, bool>         initialized_;

    // ---- Vertices affected by the deformer ----
    map<unsigned int, MIntArray>    membership_;
    map<unsigned int, int>          maxVertexId_;

    // ---- Faces (only faces whose vertices are all affected by the deformer) ----
    // faceVertexIndices_ holds the faces back to back, as iteration indices (not vertex ids).
    // faceVertexCounts_[f] tells how many of them belong to face f.
    map<unsigned int, MIntArray>    faceVertexCounts_;
    map<unsigned int, MIntArray>    faceVertexIndices_;

    // ---- Neighbours (vertices sharing an edge), built with the face list ----
    // The neighbours of vertex i are  neighborIndices_[ neighborStart_[i] ... neighborStart_[i+1] - 1 ]
    map<unsigned int, MIntArray>    neighborStart_;
    map<unsigned int, MIntArray>    neighborIndices_;

    // ---- Painted maps (cached, only re-read when dirty) ----
    map<unsigned int, MFloatArray>  weightMap_;      // Maya's built-in weightList
    map<unsigned int, MFloatArray>  stiffnessMap_;
    map<unsigned int, MFloatArray>  dampingMap_;   

    map<unsigned int, bool>         weightMapDirty_;
    map<unsigned int, bool>         stiffnessMapDirty_;
    map<unsigned int, bool>         dampingMapDirty_;
};
