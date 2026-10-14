# OpenRocket Plus

[![License: GPL v3](https://img.shields.io/badge/License-GPLv3-blue.svg)](https://www.gnu.org/licenses/gpl-3.0)

OpenRocket Plus is a fork of [OpenRocket](https://openrocket.info/), the free model-rocket simulator, that adds
physics-based aerodynamics for supersonic (M > 1) and hypersonic (M > 5) flight. It is meant for high-power and
sounding-rocket work, where upstream OpenRocket's subsonic Barrowman theory and its empirical tables (which end
around Mach 2 to 3.6) stop being reliable.

OpenRocket Plus is **not** an official OpenRocket release and is not endorsed by the OpenRocket project. Please
report problems with this fork [here](https://github.com/AidanSYu/openrocketsupersonic/issues), not to the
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

Subsonic static stability matches upstream OpenRocket exactly; this is checked by `SubsonicUpstreamParityTest`.
Subsonic drag differs on purpose in a few terms, each listed in SUPERSONIC_MODELING.md.

Everything else (the user interface, the component editor, the motor database and the `.ork` file format) comes
from upstream OpenRocket. Designs open in both applications.

## Validation status

The models are validated against flight data and published wind-tunnel results. The test suite includes a
24-flight apogee benchmark (SimVReal) and a sounding-rocket corpus. **The results are not yet good enough for a
stable release.** At the last full run (2026-10-14):

- The mean absolute apogee error on the 24-flight benchmark is 5.67%. The gate is 5%, and RASAero II gets 5.55%
  on the same flights.
- The MESOS two-stage flight to 293,000 ft is within 1% (291,265 ft). Supersonic fin-body carry-over lift
  (NACA Report 1307), two-face supersonic fin lift and supersonic nose-cylinder lift are implemented.
- Several historical sounding rockets still show large apogee errors: the Arcas flights are 16-46% low, HEROS 3
  58% low, and the Nike-Apache flights 10-21% high.

The current numbers and known gaps are listed in SUPERSONIC_MODELING.md under "Current status" and "Corpus
results". Treat supersonic predictions from this build as research-grade, and check them against other tools
before relying on them.

## Installing alongside OpenRocket

OpenRocket Plus can be installed next to upstream OpenRocket without conflicts:

- It has its own installer id, application name ("OpenRocket Plus") and macOS bundle id.
- It keeps preferences under its own node (`OpenRocketPlus`) and stores per-user data (motors, components,
  thrust-curve cache, plugins) in its own directory:
  - Windows: `%APPDATA%\OpenRocketPlus`
  - macOS: `~/Library/Application Support/OpenRocketPlus`
  - Linux: `~/.openrocketplus`
- The installers do not register OpenRocket Plus as the default handler for `.ork` files, so they leave upstream
  OpenRocket's file association alone. Use "Open with" or the File menu to open designs.
- The update checker only looks at releases of this repository (tags `plus-<version>`). It never offers an
  upstream OpenRocket release.
- Preference files exported from upstream OpenRocket can be imported. They are written into the OpenRocket Plus
  preferences, not into upstream's.

## Building from source

You need JDK 17.

```sh
./gradlew build          # compile and run the default test tier
./gradlew test -Pslow    # also run the slow validation benchmarks
./gradlew shadowJar      # build the runnable jar build/libs/OpenRocketPlus-<version>.jar
java -jar build/libs/OpenRocketPlus-*.jar
```

Installer projects for install4j are in [`install4j/`](install4j/README.md).

## Relationship to upstream and credits

OpenRocket Plus is built on the work of the OpenRocket developers: Sampo Niskanen (original developer) and the
many contributors listed in the About dialog and on
[GitHub](https://github.com/openrocket/openrocket/graphs/contributors). The general simulator, user interface,
component database, motor database integration and translations are theirs. For documentation of the general
features, see the [OpenRocket documentation](https://openrocket.readthedocs.io/en/latest/). If you do not need
the supersonic models, use [upstream OpenRocket](https://openrocket.info/downloads.html).

The supersonic and hypersonic extensions are by Aidan Yu (Duke University, Department of Mechanical Engineering
and Materials Science). To cite this work, see [CITATION.cff](CITATION.cff).

## License

OpenRocket Plus is free software under the [GNU General Public License, version 3](LICENSE.TXT), the same license
as OpenRocket. Based on OpenRocket (openrocket.info), GPLv3.
