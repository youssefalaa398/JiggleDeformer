#pragma once

#include "jiggleTypes.h"

#include <maya/MObjectArray.h>

bool collidePoints(MPointArray& points, MPointArray& beforeContact,
                   const MObjectArray& colliderMeshes, const GeometrySettings& settings,
                   const GeometryState& state);
