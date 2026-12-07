#pragma once

// Constants shared by several files of the jiggleDeformer.


// Default slider values
const float kDefaultWeight             = 1.0f;
const float kDefaultStiffness          = 0.5f;
const float kDefaultDamping            = 0.3f;
const float kDefaultDirectionalBias    = 0.0f;
const float kDefaultVolumePreservation = 0.0f;
const float kDefaultMaxDisplacement    = 3.0f;
const float kDefaultCollisionOffset    = 0.0f;
const float kDefaultContactBulge       = 1.0f;
const int   kDefaultBulgeSpread        = 10;

// Multithreading (OpenMP): per-vertex loops are split across CPU cores only when the
// mesh has at least this many vertices.  Below that, starting the threads costs more
// than the work itself.
const unsigned int kParallelMinVertices = 2000;
