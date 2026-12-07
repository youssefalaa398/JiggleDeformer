# Maya tests for the jiggleDeformer

Each script runs Maya without a window (`mayapy`), loads the **Release** build from
`<repo>/x64/Release/JiggleDeformer.mll`, builds a small scene and prints the results.

Build Release first, then run a test from PowerShell:

```powershell
& "C:\Program Files\Autodesk\Maya2026\bin\mayapy.exe" "D:\C++ Plugins\JiggleDeformer\tests\test_collision.py"
```

Rule: after any change, every test must print the **same numbers** as before,
unless the change was meant to change that behaviour.

| Script | What it checks | Expected (current) |
|---|---|---|
| `test_playback_reset.py` | Normal playback, a skipped frame resets | vtx0 = 9.0916..., skip offset 0.0 |
| `test_simulation_features.py` | Volume preservation, directional bias, max displacement, fold fix | see the printed table |
| `test_per_object_bias.py` | Directional bias is per object | +1: no sink, -1: no bulge, 0: both |
| `test_max_displacement.py` | Max displacement is per object | 0.300 / 3.581 / 3.000 |
| `test_mesh_edit_mode.py` | Mesh Edit Mode is per object and changes nothing in playback | same result: True |
| `test_collision.py` | Contact with colliders, offset, per-object toggle, scrubbing, add/remove tools | lowest 0.0 / +0.1 / -0.5 / 0.0 |
| `test_contact_bulge.py` | Squash and approximate volume recovery around the contact | spread 10: volume ~4.32, widest ~1.13 |
| `test_paint_maps.py` | Each map controls only its own effect: weights = all, contact map = collision, jiggle map / Jiggle Weight = jiggle | contact 1 / 0.5 / 0: 0.0 / -0.2 / -0.4; jiggle map 0.5 = half |
| `test_regressions.py` | Sparse membership, driven paint maps, time sampling, topology, and collider behavior | Assertions pass |
| `perf_test.py` | 100k-vertex run, saves final positions to compare runs | see below |

## Same results before and after a change

`perf_test.py` plays a 100k-vertex sphere for 100 frames and saves the final vertex positions
to `%TEMP%\jiggle_perf_<config>_<tag>.json`, where `<tag>` comes from the `JIGGLE_TAG`
environment variable. Run it before and after a change with two tags and compare the files:
`compare_positions.py a.json b.json [tolerance]` prints the largest coordinate difference
and fails for nonfinite values or differences above the tolerance (default `1e-9`).

```powershell
$env:JIGGLE_TAG = "before"
& "C:\Program Files\Autodesk\Maya2026\bin\mayapy.exe" "D:\C++ Plugins\JiggleDeformer\tests\perf_test.py"
```

## Timing

Each step of `deform()` is tagged for Maya's Profiler (category **JiggleDeformer**).
In Maya: Windows > General Editors > Profiler, press Record, play the animation, stop:
every step (collision, simulate, output...) shows with its time.
