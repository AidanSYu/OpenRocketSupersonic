# OpenRocket Supersonic

[![License: GPL v3](https://img.shields.io/badge/License-GPLv3-blue.svg)](https://www.gnu.org/licenses/gpl-3.0)

OpenRocket Supersonic is a fork of [OpenRocket](https://openrocket.info/), the free model-rocket simulator, that adds
physics-based aerodynamics for supersonic (M > 1) and hypersonic (M > 5) flight. It is meant for high-power and
sounding-rocket work, where upstream OpenRocket's subsonic Barrowman theory and its empirical tables (which end
around Mach 2 to 3.6) stop being reliable.

OpenRocket Supersonic is **not** an official OpenRocket release and is not endorsed by the OpenRocket project. Please
report problems with this fork [here](https://github.com/AidanSYu/OpenRocketSupersonic/issues), not to the
upstream developers.

## How it differs from OpenRocket

The aerodynamic models are documented, with references, in [SUPERSONIC_MODELING.md](SUPERSONIC_MODELING.md). In
short:

- **Nose and body wave drag**: Taylor-Maccoll cone solution, second-order shock-expansion method and modified
  Newtonian theory at high Mach, tabulated to Mach 10.
- **Shock relations**: normal and oblique shocks, Prandtl-Meyer expansion and a shock-geometry pre-pass.
- **Base drag**: turbulent and laminar base pressure, boundary-layer and boattail corrections, finned-base and
  power-on effects.
- **Skin friction**: Van Driest II compressible transformation.
- **Fins**: linear-theory thickness wave drag, leading-edge bluntness drag and supersonic normal-force slope.
- **Stability and dynamics**: supersonic body and fin corrections, transonic similarity, pitch/yaw/roll damping,
  Magnus effect, vortex side force and a gyroscopic term.

Subsonic static stability matches upstream OpenRocket exactly, except the tube-fin CP from Mach 0.5, where upstream
has a defect; this is checked by `SubsonicUpstreamParityTest`.
Subsonic drag differs on purpose in a few terms, each listed in SUPERSONIC_MODELING.md.

Everything else (the user interface, the component editor, the motor database and the `.ork` file format) comes
from upstream OpenRocket. Designs open in both applications.

## Validation status

The models are validated against flight data and published wind-tunnel and range data. At the last full run for
version 1.0.0 (2026-11-09):

- **No constant of the model is fitted to the flight benchmark.** Constants that earlier versions sized on these
  flights are off by default: refitted inside cross-validation they did not improve the out-of-sample error.
- On the 24-flight benchmark (SimVReal) the mean absolute apogee error is 5.92% (RASAero II: 5.55% on the same
  files); 83.3% of flights are within 10% and 54.2% within 5%. On RASAero II's own published accuracy table
  (31 modelled flights) it is 6.61% against RASAero II's 6.06%. Each flight is flown in the launch-site atmosphere
  its RASAero file defines, and barometric records are compared as the reading of a standard-atmosphere altimeter.
- Subsonic and transonic flights are unbiased (mean -0.3%). **Supersonic flights fly high**: +7.8% on average, +5.2%
  without A-601 Kinsel (+26%, experimental motor). The measured biases of the drag components do not explain this.
- The MESOS two-stage flight to 293,000 ft is within 3.2%. The historical solid-motor sounding rockets (Nike-Apache,
  Nike-Deacon, Nike-Cajun) average 7.1% apogee error; the blunt-nose Arcas (+38-41%, nose not dimensioned in
  the source) and HEROS 3 (-17%) remain far off.
- Every wind-tunnel, range and flight comparison is listed in [docs/validation/README.md](docs/validation/README.md),
  generated from the test run, with its gate and whether the data are independent of the model, the published
  source of the method implemented, or used to fit a constant.

A side-by-side comparison with stock OpenRocket 24.12 on the same inputs and scoring is in
[docs/comparison-with-openrocket-24.12.md](docs/comparison-with-openrocket-24.12.md).

The current numbers and known gaps are listed in SUPERSONIC_MODELING.md under "Current status" and "Corpus
results". Treat supersonic predictions from this build as research-grade, and check them against other tools
before relying on them.

### Validation data

The [Rocket Flight Database](https://github.com/AidanSYu/rocket-flight-database) is maintained in a
separate repository. Its published tables are not vendored here; this repository keeps the inputs and
results specific to OpenRocket Supersonic validation.

The flight benchmarks fly third-party files that this repository does not redistribute: the RASAero II rocket
files (`.CDX1`, and original-RASAero `.alx1`) written by other people for the SimVReal flights and the MESOS
flight, the motor files they reference (an aggregated RASP `rasp.eng` and two KIP motor files), and the
TwoToTango project's rocket files. RASAero II's author distributes most of the rocket files with the RASAero II
software download. What the repository does contain:

- [`paper/data/csv/simvreal_flight_corpus.csv`](paper/data/csv/simvreal_flight_corpus.csv): the flight table of
  the 24-flight benchmark and MESOS (flight, rocket file name, motors, record type, measured apogee, the RASAero II
  prediction the benchmark compares against, RASAero's published prediction, sources). `SimVRealFlightTableTest`
  checks that it matches the benchmark's case table.
- [`paper/data/csv/rasaero_published_altitude_2026_10_15.csv`](paper/data/csv/rasaero_published_altitude_2026_10_15.csv):
  our transcription of RASAero II's published apogee-accuracy table (36 flights), with the ORP results of the
  hold-out comparison next to it and a write-up in
  [`paper/data/rasaero_published_comparison_2026_10_15.md`](paper/data/rasaero_published_comparison_2026_10_15.md).

How the numbers were produced: each rocket file is imported with OpenRocket Supersonic's own RASAero importer and flown
with its motor from the RASP file, in the launch-site atmosphere the file defines, with a 0.05 s step and a fixed
random seed; barometric records are compared as the reading of a standard-atmosphere altimeter
(`SimVRealBenchmarkTest`, `RASAeroPublishedComparisonTest`, `SimVRealValidationTest` for MESOS).

To reproduce them with your own copy of the files, put them in a directory laid out as `simvreal/RasAero Sims/`
(rocket files), `simvreal/rasp.eng`, `simvreal/Docs/Mesos/` (MESOS rocket and motor files) and
`simvreal/TwoToTango/`, with the file names listed in the flight table, and point the build at the directory
that contains `simvreal/`:

```sh
ORP_VALIDATION_DATA=/path/to/data ./gradlew test -Pslow      # or -PvalidationData=/path/to/data
```

The build also finds the files in a git-ignored `simvreal/` inside the checkout, or in a sibling directory
named `openrocket-Supersonic-private`. When they are absent, the build prints one line saying the validation corpus
was not found, the corpus tests are skipped (not failed), and every other test, including the sounding-rocket
corpus, the wind-tunnel and range benchmarks and the non-corpus golden-output fingerprints, still runs.

## Installing alongside OpenRocket

OpenRocket Supersonic can be installed next to upstream OpenRocket without conflicts:

- It has its own installer id, application name ("OpenRocket Supersonic") and macOS bundle id.
- It keeps preferences under its own node (`OpenRocketSupersonic`) and stores per-user data (motors, components,
  thrust-curve cache, plugins) in its own directory:
  - Windows: `%APPDATA%\OpenRocketSupersonic`
  - macOS: `~/Library/Application Support/OpenRocketSupersonic`
  - Linux: `~/.openrocketSupersonic`
- The installers do not register OpenRocket Supersonic as the default handler for `.ork` files, so they leave upstream
  OpenRocket's file association alone. Use "Open with" or the File menu to open designs.
- The update checker only looks at releases of this repository (tags `Supersonic-<version>`). It never offers an
  upstream OpenRocket release.
- Preference files exported from upstream OpenRocket can be imported. They are written into the OpenRocket Supersonic
  preferences, not into upstream's.

## Building from source

You need JDK 17 or newer (the build targets Java 17; it is tested on 17 and 21). The app itself runs on any
Java 17 or newer runtime.

```sh
./gradlew build          # compile and run the default test tier
./gradlew test -Pslow    # also run the slow validation benchmarks (flight corpus: see "Validation data")
./gradlew shadowJar      # build the runnable jar build/libs/OpenRocketSupersonic-<version>.jar
java -jar build/libs/OpenRocketSupersonic-*.jar
```

Installer projects for install4j are in [`install4j/`](install4j/README.md).

## Relationship to upstream and credits

OpenRocket Supersonic is built on the work of the OpenRocket developers: Sampo Niskanen (original developer) and the
many contributors listed in the About dialog and on
[GitHub](https://github.com/openrocket/openrocket/graphs/contributors). The general simulator, user interface,
component database, motor database integration and translations are theirs. For documentation of the general
features, see the [OpenRocket documentation](https://openrocket.readthedocs.io/en/latest/). If you do not need
the supersonic models, use [upstream OpenRocket](https://openrocket.info/downloads.html).

The supersonic and hypersonic extensions are by Aidan Yu (Duke University, Department of Mechanical Engineering
and Materials Science). To cite this work, see [CITATION.cff](CITATION.cff).

## License

OpenRocket Supersonic is free software under the [GNU General Public License, version 3](LICENSE.TXT), the same license
as OpenRocket. Based on OpenRocket (openrocket.info), GPLv3.

OpenRocket: Copyright (C) 2007-2025 Sampo Niskanen and others. OpenRocket Supersonic changes: Copyright (C) 2026 Aidan Yu.
