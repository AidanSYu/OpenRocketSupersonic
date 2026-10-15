# Comparison harness: OpenRocket Plus and stock OpenRocket

This harness produced the numbers in
[docs/comparison-with-openrocket-24.12.md](../../docs/comparison-with-openrocket-24.12.md).
It is a set of JUnit test classes. The same source (`src/common/`) compiles into the test tree of
OpenRocket Plus and into the test tree of a stock OpenRocket source build, so both programs run identical
code for loading, flight settings, scoring and output.

Everything that differs between the programs sits in variant files with the same class names:
- `src/upstream/` for stock OpenRocket 24.12;
- `src/forkpoint/` for upstream at the fork point 1a6bdda98;
- `src/orp/` for OpenRocket Plus.

The variant files cover:
- application services and motors (`Compat`);
- fin sections and output accessors stock does not have (`AeroCompat`);
- enum values and APIs used by the random-rocket sweep (`FuzzCompat`).

The harness is not compiled into this repository's build.

## Contents

| Class | What it runs |
|---|---|
| `CompareFlightsTest` | `simvreal()`, `published()` (RASAero's published table), `sounding()`, `timing()`, `diagnostics()` |
| `AeroBenchmarksTest` | the aerodynamic reference benchmarks (Basic Finner, Arcas, RM-10, TN 3393, Hart, A52H28, ...) |
| `FuzzCampaignTest` | the random-rocket aerodynamic sweep (port of `AeroFuzzCampaignTest`); `FuzzCrashProbeTest` re-runs single seeds; `FuzzOrpCrossCheckTest` (OpenRocket Plus tree only) checks the port against ORP's own campaign |
| `analyze_flights.py`, `analyze_aero.py`, `analyze_fuzz.py` | merge both programs' outputs and print the tables |

## Running against a stock build

1. Get a stock source tree. The 24.12 release is the tag `release-24.12` (commit `133b558de`) of
   https://github.com/openrocket/openrocket; it is also in this repository's history. Add the
   `openrocket-database` submodule (`1512874a` for 24.12).
2. Install the harness:

   ```
   scripts/compare-upstream/install.sh <stock-tree> upstream
   scripts/compare-upstream/install.sh <orp-tree> orp
   ```

   `install.sh` copies the classes into `core/src/test/java/info/openrocket/core/compare/` and copies the
   public inputs (the RASAero published-table metadata and the sounding-rocket `.ork` files) into
   `<tree>/compare-inputs/`. It also appends a block to `core/build.gradle` that:
   - forwards any `-PcompareXyz=value` to the test JVM as the system property `compare.xyz`;
   - sets the test heap.

   Use a scratch copy of OpenRocket Plus, not your working tree. The `forkpoint` variant has no
   `FuzzCompat`; install it with class prefixes, for example
   `install.sh <tree> forkpoint CompareFlights FlightCases Alx1 AeroCompat FinSection AeroBenchmarks AeroReference CompareRockets`.
3. Run, headless, in each tree:

   ```
   export JAVA_TOOL_OPTIONS=-Djava.awt.headless=true
   ./gradlew :core:test --tests 'info.openrocket.core.compare.CompareFlightsTest' \
       -PcompareData=<directory containing simvreal/> -PcompareThreads=1
   ./gradlew :core:test --tests 'info.openrocket.core.compare.AeroBenchmarksTest'
   ./gradlew :core:test --tests 'info.openrocket.core.compare.FuzzCampaignTest' -PcompareFuzzRockets=2000 -PcompareThreads=5
   ```

   Keep `-PcompareThreads=1` for the flights: stock OpenRocket's import and simulation are not safe to run
   concurrently in one JVM. The `simvreal/` validation files are third-party and are not distributed;
   without them the flight tests skip the RASAero sets.
4. Merge the outputs (`core/build/test-output/compare-upstream/<program>/`):

   ```
   python3 scripts/compare-upstream/analyze_flights.py --orp <orp-out> --stock <stock-out> --out paper/data/csv
   python3 scripts/compare-upstream/analyze_aero.py <dir with openrocket-plus/ and openrocket-24.12/>
   python3 scripts/compare-upstream/analyze_fuzz.py <orp-out> <stock-out>
   ```

## Settings

| Property | Meaning | Default |
|---|---|---|
| `-PcompareData` | directory containing `simvreal/` | `ORP_VALIDATION_DATA`, then `../openrocket-plus-private` next to the checkout |
| `-PcompareModes` | `bench` (the program's unit-test preferences, with OpenRocket Plus's RASAero launch-site atmosphere set through public API) and/or `defaults` (a fresh installation's preferences, the program's own handling) | `bench,defaults` |
| `-PcompareThreads` | flights or rockets run concurrently | 1 |
| `-PcompareTimingPasses` | passes of the timing test | 3 |
| `-PcompareVariant` | output label for an upstream build other than 24.12 | `openrocket-24.12` |
| `-PcompareFuzzRockets`, `-PcompareFuzzSeed` | rockets in the sweep and the first seed | 2000, 1000000 |
| `-PcompareHeap` | test JVM heap | `-PtestHeap`, else 5g |

The docs page explains every scoring and input choice.
