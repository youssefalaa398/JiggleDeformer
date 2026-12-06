# Optimization Study Plan — C++ / Maya Deformers

A step-by-step plan to learn performance optimization, using the JiggleDeformer as the
practice project. Each phase has: what to learn, what to watch/read, and a hands-on task
on your own code. Tick the boxes as you go.

Rough pace: 1–2 weeks per phase, alongside the project. Don't rush to the later phases;
phases 1–3 give the biggest real gains.

---

## The one rule

**Measure first, optimize second, measure again.**
Only optimize code that runs every frame, and only the parts the profiler shows are slow.
Many "obvious" optimizations turn out to save nothing (we saw this several times in the project).

---

## Phase 1 — How the computer really runs your code

**Learn:** CPU caches, why memory access is often slower than math, why arrays beat maps,
why going through data in order is fast.

**Watch / read**
- [ ] *CPU Caches and Why You Care* — Scott Meyers (code::dive 2014, YouTube) — start here
- [ ] *Want fast C++? Know your hardware!* — Timur Doumler (CppCon 2016, YouTube)
- [ ] *Efficiency with Algorithms, Performance with Data Structures* — Chandler Carruth (CppCon 2014, YouTube)
- [ ] *Data-Oriented Design and C++* — Mike Acton (CppCon 2014, YouTube)

**Practice on the deformer**
- [ ] Explain in your own words why `currentPoints[i]` (a reference) is faster than
      `currentPoints_[geometryIndex][i]` (a `map` search per vertex).
- [ ] Find every `map<unsigned int, ...>` access inside a per-vertex loop in `deform()`.

---

## Phase 2 — Profiling: find where the time goes

**Learn:** timing code, Maya's Profiler, Visual Studio's CPU profiler, reading a profile.

**Watch / read**
- [ ] Microsoft docs: *Visual Studio CPU Usage profiler*
- [ ] Maya docs: *Profiler* window (Windows → General Editors → Profiler) and the *Evaluation Toolkit*
- [ ] Optional: *Tracy Profiler* (GitHub) — real-time frame profiler used in games

**Practice on the deformer**
- [ ] Build a test scene: a dense mesh (~100k vertices), animated, with the deformer on it.
- [ ] Add timing around each section of `deform()` (goal, vertex check, maps, normals,
      simulate, fold fix, output) and print the milliseconds per section.
- [ ] Write down the results — this is your "before" baseline for every later phase.
- [ ] Repeat with features on/off (volume preservation, bias, fold fix) and compare.

---

## Phase 3 — Don't do work you don't need (you already do some of this)

**Learn:** caching, dirty flags, feature flags, early returns, cheap checks before expensive ones,
moving work out of loops, avoiding memory allocation every frame.

**Already in your deformer (study why each one helps)**
- Painted maps copied only when dirty (`setDependentsDirty`)
- Face list rebuilt only when the vertices change
- Feature flags: `useFoldFix`, `useVolumePreservation`, `useDirectionalBias`, `useMaxDisplacement`
- Normals computed only if a feature needs them
- Reset frames return early
- Vertex count check every frame; full ID check only with `checkVertexIds`

**Practice on the deformer**
- [ ] Find arrays created every frame inside `deform()` (e.g. `goal`, `result`, the fold fix's
      `folded`, the normals arrays) and keep them as per-geometry members that are reused.
- [ ] Measure before/after with your Phase 2 timings.

---

## Phase 4 — Multithreading (the biggest real gain)

**Learn:** threads, data races, which loops are safe to split across cores
(each vertex only writes to itself = safe; neighbours sharing vertices = careful).

**Watch / read**
- [ ] *Introduction to OpenMP* — Tim Mattson (Intel, YouTube playlist)
- [ ] Your cvJiggle course: *Multi-Threading the Jiggle with OpenMP*
- [ ] Maya docs: `MThreadUtils`
- [ ] Book (paid, reference): *C++ Concurrency in Action* — Anthony Williams

**Practice on the deformer**
- [ ] Parallelize the simulation step loop (section 7). Each vertex is independent.
- [ ] Parallelize the output loop (section 9).
- [ ] Think about why the fold fix's face loop is harder (two faces can share a vertex).
- [ ] Measure: how much faster on your 100k mesh? Does it scale with core count?

---

## Phase 5 — Data layout and SIMD

**Learn:** array-of-structs vs struct-of-arrays, `float` vs `double`, doing 4–8 vertices
per instruction with SIMD (SSE/AVX).

**Watch / read**
- [ ] *SIMD at Insomniac Games* — Andreas Fredriksson (GDC 2015, GDC Vault, free)
- [ ] *Data-Oriented Design* — Richard Fabian (free online: dataorienteddesign.com)
- [ ] Read real code: `DeltaMush` (github.com/diseraluca/DeltaMush) and
      `blurRelax` (github.com/blurstudio/blurRelax — see `simd.h`)

**Practice on the deformer**
- [ ] Try the simulation step with `float` instead of `double` and compare speed and result.
- [ ] Try splitting positions into separate x / y / z arrays and let the compiler vectorize.

---

## Phase 6 — Better algorithms and spatial structures (needed for contact)

**Learn:** O(N) vs O(N²), spatial hashing, grids, BVH / KD-trees, nearest-point queries.

**Watch / read**
- [ ] *Ten Minute Physics* — Matthias Müller (YouTube) — especially the spatial hashing
      and soft body / collision videos
- [ ] *Physically Based Modeling* — Witkin & Baraff (SIGGRAPH course notes, free PDFs)
- [ ] Maya docs: `MMeshIntersector`

**Practice on the deformer**
- [ ] When building the contact feature: use a bounding-box early-out and a spatial
      structure instead of testing every vertex against every collider face.
- [ ] Spread contact bulge over neighbours in a few passes instead of checking every vertex pair.

---

## Phase 7 — Maya-specific performance (later)

**Learn:** how Maya schedules nodes, parallel evaluation, GPU deformers, cached playback.

**Read**
- [ ] Autodesk white paper: *Using Parallel Maya*
- [ ] Autodesk white paper: *Maya Cached Playback*
- [ ] Maya docs: `MPxGPUDeformer` and the devkit GPU deformer examples
- [ ] `cvwrap` by Chad Vernon (github.com/chadmv/cvwrap) — production deformer with a GPU version
- [ ] Rodolphe Vaillant's blog (rodolphe-vaillant.fr) — Maya C++ API articles

---

## Reference books (dip in when needed)

- *The Art of Writing Efficient Programs* — Fedor Pikus (paid)
- *Game Engine Architecture* — Jason Gregory: chapters on memory, parallelism, SIMD (paid)
- *What Every Programmer Should Know About Memory* — Ulrich Drepper (free PDF)
- Agner Fog's optimization manuals (free, agner.org/optimize)

---

## If you only do three things

1. Watch *CPU Caches and Why You Care*.
2. Do the OpenMP lesson and parallelize the simulation step.
3. Start *Ten Minute Physics* — it leads straight into the contact feature.

---

*Note: links and titles were written from memory; search the talk or channel name if a link has moved.*
