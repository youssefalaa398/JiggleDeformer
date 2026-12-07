#pragma once

// The jiggle simulation: plain functions working on one object's GeometryState.
// They do not depend on the node or on Maya's data block, only on the data passed in.
// Each function is explained above its definition in jiggleSimulation.cpp.

#include "jiggleTypes.h"

#include <maya/MPointArray.h>
#include <maya/MVectorArray.h>


// Puts the simulation at rest on the goal (no speed)
void resetSimulation(GeometryState& state, const MPointArray& goal, double frame);

// Same frame, the object moved: the simulated points follow the goal, keeping their jiggle
void followGoal(GeometryState& state, const MPointArray& goal);

// One simulation step: spring + damping, then max displacement, volume preservation
// and directional bias, all inside the simulation
void simulateStep(GeometryState&          state,
                  const MPointArray&      goal,
                  const MVectorArray&     goalVertexNormals,
                  const GlobalSettings&   global,
                  const GeometrySettings& settings);

// Pulls the vertices of flipped faces back toward the goal
void fixFoldedFaces(GeometryState&      state,
                    const MPointArray&  goal,
                    const MVectorArray& goalFaceNormals,
                    int                 iterations,
                    float               correction);
