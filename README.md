# JiggleDeformer

A soft-tissue jiggle and contact deformer for Autodesk Maya, written in C++ with the Maya API.

Secondary motion (flesh, fat, muscle) on top of any animation: the mesh follows its animated
shape through a spring simulation, and can collide with other meshes, squashing around the
contact while keeping its volume.

<!-- Demo: add a GIF or video link here -->

## Features

**Jiggle simulation**
- Verlet spring simulation in world space: moving the object's transform jiggles too
- Stiffness and damping per object, with paintable maps per vertex
- Five paintable maps, one job each: Maya weights (everything the deformer does),
  stiffness, damping and jiggle maps (the jiggle), contact map (the collision)
- Directional bias: resists sinking in or bulging out
- Volume preservation: removes in/out motion so the shape does not inflate or deflate
- Max displacement: a safety limit for very fast motion
- Fold fix: repairs faces the jiggle turns inside out (optional)
- Deterministic frame rules: steps on +1 frame, follows the object on the same frame,
  and resets on integer-frame jumps. Fractional and off-time requests show the collision-adjusted goal.

**Contact**
- Collides with any meshes you choose, or every mesh in the scene
- Works with or without the jiggle: with the jiggle off it is a stateless contact deformer
  (no cache, works on any frame, scrubbing included)
- Contact bulge: the volume pushed in comes back out around the contact (squash),
  area-weighted so the volume stays the same
- Bulge Spread scales the surface distance from the contact boundary using the
  average length of edges crossing that boundary.
- Broad phase skips closest-point work for distant colliders and vertices

**Performance**
- Multithreaded with OpenMP on every per-vertex step
- Face connectivity and adjacency are built when needed. Mesh Edit Mode checks for changed
  connectivity. Paint and falloff values are read from the current Maya evaluation.
- 100k-vertex mesh: 10.5 ms → 4.5 ms per frame with multithreading (12 threads),
  simulation step 4.1 ms → 0.5 ms
- Each step is tagged for Maya's Profiler

## Requirements

- Autodesk Maya 2026 (Windows)
- Visual Studio 2026 (MSVC v145), C++20, OpenMP

## Build

Open `JiggleDeformer.slnx` and build **Release | x64** (or Debug).
The build writes `x64/Release/JiggleDeformer.mll` and copies the Python tools next to it.

The Maya install path is set in `JiggleDeformer/JiggleDeformer.vcxproj` (`MayaDir`).

## Usage

```python
import maya.cmds as cmds
cmds.loadPlugin(r"<repo>/x64/Release/JiggleDeformer.mll")

# Deform: select the objects, then
jiggle_deformer.create_jiggle_deformer()   # or MEL:  createJiggleDeformer();

# Colliders: select the colliders and the deformed object (or the deformer), then
jiggle_deformer.add_colliders()
jiggle_deformer.add_all_scene_meshes("jiggleDeformer1")   # every mesh in the scene
jiggle_deformer.remove_colliders()
```

Each deformed object gets its own settings in its Channel Box: Jiggle Weight, Jiggle
Stiffness, Jiggle Damping, Directional Bias, Volume Preservation, Max Displacement,
Mesh Edit Mode, Collision, Collision Offset, Contact Bulge, Bulge Spread.
The deformer holds the global settings: Enable, Jiggle Enable, Start Frame, Stiffness and
Damping Magnitude, Fold Correction and Iterations.

## Architecture

| File | Responsibility |
|---|---|
| `jiggleDeformer.h / .cpp` | The Maya node: `deform()` runs the steps in order; reading settings, maps and colliders, writing the output; dirty tracking |
| `jiggleAttributes.cpp` | All attributes (`initialize()`), each checked with `CHECK_MSTATUS_AND_RETURN_IT` |
| `jiggleTypes.h` | `GlobalSettings`, `GeometrySettings`, `GeometryState` (everything stored per deformed object) |
| `jiggleSimulation.h / .cpp` | The simulation: reset, follow, step, fold fix |
| `meshTopology.h / .cpp` | Face list, neighbour list, normals |
| `collision.h / .cpp` | Push-out of colliders, contact bulge |
| `constants.h` | Defaults and shared constants |
| `pluginMain.cpp` | Plug-in load / unload, paintable maps, Profiler category |
| `scripts/jiggle_deformer.py` | Maya tools: create the deformer, add / remove colliders |

The simulation, topology and collision code are plain functions that do not depend on the
node, working on the data passed in. Only `jiggleDeformer.cpp` talks to Maya's data block.

## Tests

`tests/` holds Maya scripts (run with `mayapy`, no UI) that check every feature and print
results to compare; see `tests/README.md`.

## Known limitations

- Cached Playback is disabled when the node is present because the solver keeps sequential
  history. Evaluate the animation in order when baking motion.

- Colliders should be closed meshes with outward normals, thicker than the deepest
  penetration: a point that goes more than halfway through a thin collider is pushed out
  the far side.
- With the jiggle on, the simulated points can still dip slightly into colliders
  (collision on the simulated points is the next step).
- The simulation steps once per frame, so the same settings feel different at different
  frame rates.

## Roadmap

- Collision on the simulated points, with friction
- Ground plane collider
- Paintable contact mask
- DCC-agnostic core (Blender / Unreal adapters)
