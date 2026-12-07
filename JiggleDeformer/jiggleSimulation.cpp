#include "jiggleSimulation.h"

#include "constants.h"

#include <maya/MVector.h>
#include <maya/MIntArray.h>

#include <algorithm>

// Write  clamp ...  instead of  std::clamp ...
using namespace std;


// Puts the simulation at rest on the goal: current and previous points are the same,
// so every point starts with no speed.
void resetSimulation(GeometryState& state, const MPointArray& goal, double frame)
{
    state.currentPoints  = goal;
    state.previousPoints = goal;
    state.lastGoal       = goal;
    state.lastFrame      = frame;
    state.initialized    = true;
}


// Same frame, but the object moved (playback off, user moving it): no simulation step,
// the simulated points just move by the same amount as the goal, so the mesh follows the
// object and keeps its current jiggle.  Previous and current points move together,
// so the speed stays the same.
// Multithreaded: each vertex only reads and writes its own [i].
void followGoal(GeometryState& state, const MPointArray& goal)
{
    unsigned int vertexCount = goal.length();

    #pragma omp parallel for if (vertexCount >= kParallelMinVertices)
    for (int i = 0; i < (int)vertexCount; ++i)
    {
        MVector goalMove = goal[i] - state.lastGoal[i];
        state.currentPoints[i]  = state.currentPoints[i]  + goalMove;
        state.previousPoints[i] = state.previousPoints[i] + goalMove;
    }
}


// One simulation step (Verlet: the speed is  current - previous).
//   goalVertexNormals   needed only for volume preservation and directional bias
//                       (may be empty when both are off)
//
// newPos is where the point goes this frame.  Max displacement, volume preservation and
// directional bias correct newPos BEFORE it is stored as the current point, so next frame
// the simulation continues from the corrected position: they shape the motion itself,
// not only the picture.
// Multithreaded: each vertex only reads and writes its own [i].
void simulateStep(GeometryState&          state,
                  const MPointArray&      goal,
                  const MVectorArray&     goalVertexNormals,
                  const GlobalSettings&   global,
                  const GeometrySettings& settings)
{
    unsigned int vertexCount = goal.length();

    // Off when 0: their work is skipped for every vertex
    bool useMaxDisplacement    = (settings.maxDisplacement > 0.0f);
    bool useVolumePreservation = (settings.volumePreservation != 0.0f);
    bool useDirectionalBias    = (settings.directionalBias != 0.0f);

    #pragma omp parallel for if (vertexCount >= kParallelMinVertices)
    for (int i = 0; i < (int)vertexCount; ++i)
    {
        // magnitude (global)  x  slider (per geometry)  x  map (per vertex)
        double k = global.stiffnessMagnitude * settings.stiffness * state.stiffnessMap[i];
        double d = global.dampingMagnitude   * settings.damping   * state.dampingMap[i];

        // Keep them in 0-1: damping above 1 would flip the velocity and explode.
        k = clamp(k, 0.0, 1.0);
        d = clamp(d, 0.0, 1.0);

        // How far the point moved last frame
        MVector velocity = state.currentPoints[i] - state.previousPoints[i];

        // Spring pulls the point toward the goal, damping removes energy.
        MVector pull = (goal[i] - state.currentPoints[i]) * k;
        velocity = (velocity + pull) * (1.0 - d);

        MPoint newPos = state.currentPoints[i] + velocity;

        // Max displacement: never further than maxDisplacement from the goal
        MVector displacement = newPos - goal[i];
        if (useMaxDisplacement && displacement.length() > settings.maxDisplacement)
        {
            displacement = displacement.normal() * settings.maxDisplacement;
            newPos       = goal[i] + displacement;
        }

        // Volume preservation: remove that much of the in/out motion (along the normal)
        //   0 -> unchanged,   1 -> no in/out motion: the surface only slides,
        //                          so it never inflates or deflates
        if (useVolumePreservation)
        {
            double normalDot = displacement * goalVertexNormals[i];   // + outward, - inward
            newPos = newPos - goalVertexNormals[i] * normalDot * settings.volumePreservation;
        }

        // Directional bias:  + resists sinking in,  - resists bulging out.
        // When the point moves the way the bias resists, it is pulled back along its whole
        // displacement by  (displacement . normal) x bias.  That amount grows with how far
        // the point moved, so bigger moves are held back harder.
        if (useDirectionalBias)
        {
            double normalDot = displacement * goalVertexNormals[i];   // + outward, - inward

            if (settings.directionalBias > 0.0f && normalDot < 0.0)
                newPos = newPos + displacement * (normalDot * settings.directionalBias);
            else if (settings.directionalBias < 0.0f && normalDot > 0.0)
                newPos = newPos + displacement * (normalDot * settings.directionalBias);
        }

        // The current point becomes the previous one, then moves to newPos.
        // Next frame's speed is  current - previous,  so the corrections above count.
        state.previousPoints[i] = state.currentPoints[i];
        state.currentPoints[i]  = newPos;
    }
}


// Fixes folded (flipped) faces.  A face is folded when its simulated normal points
// against its goal normal (dot product below 0).  Every vertex of a folded face is pulled
// toward the goal and slowed down.  Fixing one face can fold its neighbour, so repeat
// up to 'iterations' times, and stop early when nothing is folded anymore.
//   correction   per pass: how far toward the goal (and how much speed is removed), 0-1
void fixFoldedFaces(GeometryState&      state,
                    const MPointArray&  goal,
                    const MVectorArray& goalFaceNormals,
                    int                 iterations,
                    float               correction)
{
    unsigned int vertexCount = goal.length();
    unsigned int faceCount   = state.faceVertexCounts.length();

    for (int iteration = 0; iteration < iterations; ++iteration)
    {
        // ---- 1. Find the folded faces and mark their vertices ----
        // NOT multithreaded: two faces share vertices, so two threads could write the
        // same folded[] entry at the same time.

        MIntArray folded(vertexCount, 0);
        bool anyFolded = false;

        unsigned int offset = 0;
        for (unsigned int f = 0; f < faceCount; ++f)
        {
            int count = state.faceVertexCounts[f];
            int first = state.faceVertexIndices[offset];

            MVector simNormal = MVector::zero;
            for (int j = 1; j < count - 1; ++j)
            {
                int a = state.faceVertexIndices[offset + j];
                int b = state.faceVertexIndices[offset + j + 1];
                simNormal += (state.currentPoints[a] - state.currentPoints[first])
                           ^ (state.currentPoints[b] - state.currentPoints[first]);
            }

            if (simNormal * goalFaceNormals[f] < 0.0)
            {
                anyFolded = true;
                for (int j = 0; j < count; ++j)
                    folded[state.faceVertexIndices[offset + j]] = 1;
            }

            offset += count;
        }

        if (!anyFolded)
            break;

        // ---- 2. Pull the marked vertices toward the goal ----
        // Multithreaded: each folded vertex only changes itself.

        #pragma omp parallel for if (vertexCount >= kParallelMinVertices)
        for (int i = 0; i < (int)vertexCount; ++i)
        {
            if (folded[i] == 1)
            {
                // Slow the point down, measured before it is moved
                MVector velocity = state.currentPoints[i] - state.previousPoints[i];
                velocity = velocity * (1.0 - correction);

                // Pull the point toward the goal, then put the previous point
                // behind it so that only the slowed-down speed is left
                state.currentPoints[i]  = state.currentPoints[i] + (goal[i] - state.currentPoints[i]) * correction;
                state.previousPoints[i] = state.currentPoints[i] - velocity;
            }
        }
    }
}
