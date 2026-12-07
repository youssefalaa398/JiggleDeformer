#pragma once

// The jiggleDeformer Maya node.
//
// Where things are:
//   jiggleDeformer.cpp     deform() and its steps that read / write Maya data, dirty tracking
//   jiggleAttributes.cpp   the attributes (initialize)
//   jiggleTypes.h          GlobalSettings, GeometrySettings, GeometryState
//   jiggleSimulation.cpp   the simulation (plain functions on a GeometryState)
//   meshTopology.cpp       face list, neighbours, normals (plain functions)
//   collision.cpp          push-out of colliders, contact bulge (plain functions)

#include "jiggleTypes.h"

#include <maya/MPxDeformerNode.h>
#include <maya/MDataHandle.h>
#include <maya/MTypeId.h>
#include <maya/MPointArray.h>
#include <maya/MObjectArray.h>

#include <map>

class JiggleDeformer : public MPxDeformerNode
{
public:
    static void*   creator();
    static MStatus initialize();

    MStatus deform(MDataBlock& data, MItGeometry& itGeo,
                   const MMatrix& localToWorld, unsigned int geometryIndex) override;

    MStatus connectionBroken(const MPlug& plug, const MPlug& otherPlug, bool asSrc) override;
    void getCacheSetup(const MEvaluationNode& evaluationNode, MNodeCacheDisablingInfo& disablingInfo,
                       MNodeCacheSetupInfo& setupInfo, MObjectArray& monitoredAttributes) const override;

    static const MTypeId kTypeId;

    // Category of this node's events in Maya's Profiler window
    static int profilerCategory;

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
    static MObject aJiggleMap;
    static MObject aContactMap;
    static MObject aWorldMatrix;

private:
    // ---- Steps of deform() that read or write Maya data (see jiggleDeformer.cpp) ----
    GlobalSettings   readGlobalSettings(MDataBlock& data);
    GeometrySettings readGeometrySettings(MDataBlock& data, unsigned int geometryIndex);

    MStatus updateMembership(MDataBlock& data, unsigned int geometryIndex, unsigned int pointCount,
                             const MIndexMapper& mapper, const GeometrySettings& settings,
                             bool needsFaces, bool needsNeighbors, GeometryState& state);

    MObjectArray readColliderMeshes(MDataBlock& data);

    MStatus readPaintedMaps(MDataBlock& data, unsigned int geometryIndex, const MIndexMapper& mapper,
                            bool jiggleEnabled, bool collisionEnabled, GeometryState& state);

    void copySparseMap(MDataHandle& geometryHandle, bool hasPerGeometry, const MObject& mapAttribute,
                       const MIndexMapper& mapper, MFloatArray& values);

    MStatus writeOutput(MItGeometry& itGeo, const MMatrix& localToWorld,
                     const MPointArray& incomingPoints, const MPointArray& collidedPoints,
                     const MPointArray& simulatedPoints,
                     const GlobalSettings& global, const GeometrySettings& settings,
                     const GeometryState& state);

    // ---- Everything stored per deformed object, keyed by its index (the i in input[i]) ----
    std::map<unsigned int, GeometryState> geometries_;
};
