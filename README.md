# RTK-program

English · [简体中文](README.zh-CN.md)

RTK-program processes GNSS observations from files or live receivers. Use the C++17 command line for batch jobs or the Windows desktop console to configure a base and rover, monitor solutions and review trajectories.

- Read RINEX 3 files and NovAtel OEM binary logs or TCP streams.
- Process GPS, BeiDou and Galileo observations in static or kinematic mode.
- Choose single-point positioning, code double differences or carrier-phase RTK with a float EKF and integer ambiguity resolution.

## Build on Windows

Run PowerShell 7 from the repository root with CMake 3.20+, MSYS2 UCRT64 GCC and MinGW Make on PATH. The bootstrap script downloads and verifies the dependencies in [the lock file](third_party/dependencies.lock.json).

```powershell
./tools/bootstrap-deps.ps1
cmake --preset ucrt64-release
cmake --build --preset ucrt64-release
$cli = "./build/ucrt64-release/bin/rtk_cli.exe"
& $cli --self-check
New-Item -ItemType Directory -Force config, data, outputs
```

## Process a static baseline

Save the example as `config/static.json`. It describes two Leica receivers collecting GPS observations at 1 Hz. Place the two observation files and the broadcast navigation file in `data/`. Paths in the configuration are relative to the JSON file.

Replace the example equatorial coordinates with the surveyed ECEF coordinates of the base antenna reference point in metres. Set the station metadata, receiver pair and sampling interval to match the observations.

```json
{
  "schema_version": 1,
  "estimator": "gps_float_ekf",
  "mode": "static",
  "receiver_pair_class": "leica_leica",
  "systems": ["G"],
  "sample_interval_s": 1,
  "reset_gap_s": 10,
  "navigation_policy": "postprocess",
  "input": {
    "base": "../data/base.rnx",
    "rover": "../data/rover.rnx",
    "navigation": ["../data/nav.rnx"]
  },
  "base_station": {
    "station": "BASE",
    "ecef_m": [6378137, 0, 0],
    "frame": "WGS84",
    "coordinate_epoch_year": 2026,
    "coordinate_source": "example",
    "receiver": "example",
    "antenna": "example",
    "reference": "antenna_reference_point"
  },
  "ambiguity": {"enabled": true, "allow_single_constellation": true},
  "output": {"solution_file": "../outputs/solution.jsonl", "format": "jsonl"}
}
```

This example uses a GPS-only navigation file. If the file also contains BeiDou ephemerides, [prepare the orbit catalog](#beidou-orbit-classes) and add `"bds_orbit_catalog": "bds.txt"` to `input` before running the solver.

Check the configuration, validate the input paths and run the solver.

```powershell
& $cli check-config --config config/static.json
& $cli validate-config --config config/static.json
& $cli solve --config config/static.json
```

Each line of `outputs/solution.jsonl` describes one epoch. Read `status` for the solution type, `position_ecef_m` for the position and `fix_reason` for the ambiguity decision. Choose a new output filename for each run.

## Desktop console

After building the CLI, install Node.js 22 with npm and run the following commands. Use `npm run package` in `desktop/` to create a Windows application in `desktop/out/`.

```powershell
Push-Location desktop
npm ci
npm run dev
Pop-Location
```

For live RTK, select NovAtel OEM binary TCP for both stations, enter the receiver endpoints and set the base coordinates.

## BeiDou orbit classes

Save the [IGS / DLR](https://files.igs.org/pub/station/general/igs_satellite_metadata.snx) satellite metadata as `data/metadata.snx`. Generate a catalog for the observation period and set `input.bds_orbit_catalog` to `"bds.txt"`. The end date is exclusive in GPS time.

```powershell
python tools/prepare_orbit_catalog.py data/metadata.snx config/bds.txt --window-start 2025-01-01 --window-end 2026-01-01
```

## Trajectory viewer

In a Python 3.10+ virtual environment, export plots, a JSON report and an interactive HTML trajectory. Add `--reference-ecef X Y Z` to compute local east, north and up offsets from a known point in metres.

```powershell
python -m pip install -r tools/visualization/requirements.txt
python tools/visualization/visualize_rtk.py outputs/solution.jsonl --output-dir outputs/plots
```

## License

RTK-program is available under the [MIT License](LICENSE). The build uses [Eigen](https://eigen.tuxfamily.org/) (MPL-2.0) and [nlohmann/json](https://github.com/nlohmann/json) (MIT). Desktop and Python dependencies retain their own licenses. IGS satellite metadata follows the provider’s terms.
