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
| `test_contact_bulge.py` | Squash around the contact keeps the volume | spread 10: volume ~4.21, widest ~1.08 |
| `perf_test.py` | 100k-vertex timing + saves final positions to compare runs | see below |

## Performance test

`perf_test.py` saves the final vertex positions to `%TEMP%\jiggle_perf_<config>_<tag>.json`,
where `<tag>` comes from the `JIGGLE_TAG` environment variable. Two runs with different tags
can be compared file by file: identical files = identical results.

To get timings, uncomment the `TIMING` lines in `jiggleDeformer.cpp`, build Release, run the
test with its output saved to a log, then average it:

```powershell
$env:JIGGLE_TAG = "before"
& "C:\Program Files\Autodesk\Maya2026\bin\mayapy.exe" "D:\C++ Plugins\JiggleDeformer\tests\perf_test.py" *> "$env:TEMP\perf_before.log"
& "D:\C++ Plugins\JiggleDeformer\tests\perf_summary.ps1" -LogFile "$env:TEMP\perf_before.log"
```
