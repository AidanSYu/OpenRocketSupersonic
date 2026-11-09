# OpenRocket Plus compared with stock OpenRocket 24.12

This note compares OpenRocket Plus (ORP) with the stock OpenRocket 24.12 release on the same inputs, scored
the same way. It covers apogee benchmarks against flight records, wind-tunnel and range aerodynamics,
a random-rocket robustness sweep and simulation speed. RASAero II's own published predictions are listed
where they exist. RASAero II was never run or decompiled: only its published numbers are used. Nothing in
either program was tuned for this comparison.

> **Update 2026-11-09.** OpenRocket Plus no longer uses the base-drag and friction constants that were
> sized on the SimVReal flights ([SUPERSONIC_MODELING.md](../SUPERSONIC_MODELING.md#cross-validation-of-the-corpus-sized-constants)).
> The ORP column of the summary table below gives the current model for the rows that change; every other
> ORP number in this note, including the per-case tables, describes the model of 2026-10-15. The stock
> OpenRocket columns are unaffected.

All numbers except the updated summary rows were computed on 2026-10-15. The per-case results are in `paper/data/csv/upstream_comparison_*_2026_10_15.csv`,
and the harness that produced them is in [`scripts/compare-upstream/`](../scripts/compare-upstream/README.md).

## Summary

| Benchmark | Metric | RASAero II | ORP | Stock 24.12, matched inputs | Stock 24.12, its own defaults |
|---|---|---|---|---|---|
| SimVReal flight corpus, 24 flights | mean abs. apogee error | 5.55% | **5.92%** | 13.29% | 14.13% |
| | within 10% / within 5% | 95.8% / 50.0% | 83.3% / 54.2% | 58.3% / 33.3% | 50.0% / 25.0% |
| RASAero published table, 31 modelled flights | mean abs. apogee error | 6.06% | **6.61%** | 13.77% | 14.48% |
| | within 10% / within 5% | 80.6% / 45.2% | 80.6% / 54.8% | 54.8% / 32.3% | 45.2% / 25.8% |
| MESOS two-stage flight, 293,488 ft | apogee error | -1.3% | **-3.2%** | -41.5% | -40.9% |
| Sounding rockets, 7 flights | mean abs. apogee error | – | **16.8%** | 33.2% | 32.4% |
| Historical solid sounding rockets, 12 scored flights | mean abs. apogee error | – | **7.1%** | 14.0% | 13.3% |
| Basic Finner zero-yaw drag, M 1.08-4.30 (8 points) | MAPE | – | **5.7%** | 77.0% | |
| Basic Finner normal-force slope, M 1.08-4.30 (8 points) | MAPE | – | **6.2%** | 46.7% | |
| Arcas normal-force slope / CP, M 1.8-4.63 (5 points) | MAPE / mean CP error | – | **5.0% / 0.7% of length** | 40.5% / 16.9% of length | |
| Total drag, 10 published benchmarks pooled, M > 1 (83 points) | MAPE | – | **14.8%** | 37.5% | |
| Same, M > 3 (26 points) | MAPE | – | **14.8%** | 46.2% | |
| Normal-force slope, 6 benchmarks pooled, M > 1 (81 points) | MAPE | – | **5.4%** | 29.1% | |
| Random-rocket sweep, 2,000 rockets, new seeds | crashes / rockets with a CP step / CD or CNa steps | – | 0 / 0 / 0 | 0 / 159 / 0 | |
| Wall time, SimVReal corpus, one flight at a time | total per pass | – | 2.5 s | 3.1 s | |

"Matched inputs" means stock OpenRocket is given the same launch-site atmosphere and test configuration
as ORP's benchmarks. "Its own defaults" means the preferences of a fresh installation and stock
OpenRocket's own handling of the files. Both are defined in [Method](#method). The aerodynamic rows use
stock's best-scoring fin section wherever ORP's geometry has a fin section stock cannot represent, so they
favour stock.

In brief:

- **Apogee.** On the two flight sets ORP is level with RASAero II's own predictions and has less than
  half the mean error of stock 24.12. Most of the gap is in supersonic flight. Over the 11
  SimVReal flights that pass Mach 1, the errors are ORP 5.8% and stock 19.8%. Over the 13 subsonic
  flights they are ORP 5.1% and stock 7.8%. Stock fails outright on Proteus 6 (it tumbles under
  thrust), MESOS (-41%) and the secant-nose Arcas (-43 to -45%).
- **Aerodynamics.** The largest differences are in supersonic finned-body drag and normal force. Stock's
  Basic Finner drag is 2.7 times the range value at Mach 4.3. Its finned-body normal-force slopes are
  40-55% low above Mach 1, and its Arcas centre of pressure is 9-23% of the body length too far forward.
- **Where ORP is worse.** Stock is closer on 7 of the 24 SimVReal flights (4 of them subsonic), on 3 of
  the 7 sounding rockets, on several base-drag benchmarks (TN 3393 turbulent base pressure, Hart
  RM L52E06 finned bodies) and on the four hypersonic-cone points at Mach 14-17. All of these are listed
  in [Where ORP is worse](#where-orp-is-worse-than-stock-openrocket).
- **Robustness.** On 2,000 random rockets with new seeds, neither program throws or returns a non-finite
  value. Stock's centre of pressure jumps discontinuously (by more than 3% of the body length between
  Mach points 0.002 apart) on 159 rockets, mostly at Mach 2.0 and 0.5 and mostly with tube fins. ORP
  has none. In the in-sample run, stock also crashed in its mass model on one rocket.
- **Stock OpenRocket at the fork point.** Upstream commit `1a6bdda98` is the last upstream commit in ORP.
  There, the mean apogee errors are within 0.2 percentage points of 24.12 on the two RASAero sets and the
  historical solids, and within 1.1 points on the seven sounding rockets. Every headline aerodynamic
  metric agrees to within 5%, so 24.12 represents current upstream.

## Method

### Programs and builds

| | Version | Source |
|---|---|---|
| OpenRocket Plus | `main` at `7bc58f121` | this repository |
| Stock OpenRocket 24.12 | tag `release-24.12`, commit `133b558de556f0282f51c3f53f3b3fc633b4310a` | upstream history inside this repository (it is an ancestor of the fork point); built from source |
| Upstream OpenRocket at the fork point | `1a6bdda98` (2026-04-06) | same; secondary check |

All three use the same component database submodule (`openrocket-database` at `1512874a`). Every run
used the same machine (a Mac Studio, M2 Ultra) and the same JDK (21.0.12), with Java headless. The machine
was shared with other jobs, which matters only for the timing figures.

### One harness, compiled into each program

The comparison code (`scripts/compare-upstream/src/common/`) is compiled unchanged into the test tree of
each program, so both programs run identical code for loading, flight settings, scoring and output. The
differences between the programs are confined to small variant files (`src/upstream/`, `src/forkpoint/`,
`src/orp/`). Each variant file states what it does:

- **Application services.** Each program runs under its own unit-test preferences, exactly as ORP's
  benchmark tests do. The "defaults" mode instead uses an in-memory preference store that returns each
  key's default, which is what a fresh installation returns.
- **Motors.** ORP's benchmarks load `rasp.eng` and the two MESOS motor files into ORP's RASAero motor
  cache. Stock OpenRocket's RASAero importer looks motors up only in the application motor database,
  and its RASP loader rejects a whole file if one motor in it is malformed (`rasp.eng` has three such
  entries). The harness therefore:
  - splits `rasp.eng` into single motors using ORP's own rule;
  - reads each motor with the program's own loader, skipping the same three malformed motors in both
    programs;
  - gives stock OpenRocket the motors as its motor database, one motor per set and in file order, so
    that "first designation match" picks the same thrust curve.

  The thrust curves embedded in ORP's sounding-rocket `.ork` files are given to stock OpenRocket the same
  way. Each is keyed by its digest, because stock `.ork` files carry no thrust curves.
  - Check: every flight in both programs has the same motor (designation, total impulse, loaded mass)
    and the same launch mass.
- **Atmosphere model for barometric scoring.** The harness builds the model with each program's own
  constructor; ORP's model also takes humidity.
- **Pressure thrust.** ORP's sounding-rocket benchmark sets a nozzle exit diameter for the Arcas flights.
  Stock OpenRocket has no such input, so the setting is dropped for stock. This is a physics feature of
  ORP and is counted as part of the difference.

**Harness check.** On ORP, the harness reproduces ORP's own benchmark tests. Run on the same machine,
these were checked flight by flight:
- `SimVRealBenchmarkTest`, `RASAeroPublishedComparisonTest` and `SoundingRocketCorpusV2Test` agree to
  within 0.5 ft on all 24 + 31 + 20 flights;
- the aerodynamic benchmarks below agree point for point.

The stock results therefore come from exactly the setup that produces ORP's published numbers.

**Concurrency.** Stock OpenRocket's import and simulation are not safe to run concurrently in one JVM.
Flying the corpus on three threads gave a NullPointerException or ConcurrentModificationException on 3
flights. All flights reported here were flown one at a time in both programs.

### Flight settings (identical for both programs)

- **RASAero files (SimVReal and the published table).** Each file is imported with the program's own
  RASAero importer. ALX1 files are first transcribed to CDX1 by ORP's transcription code, copied
  verbatim, so both programs read byte-identical CDX1 text. The first simulation in the file is flown
  with step 0.05 s, maximum step angle 3°, maximum time 2,400 s and random seed `0x51A7EA`. The timeout
  is 120 s, or 900 s for MESOS. Launch rod, angle, wind and motors come from the file through each
  program's importer.
- **Sounding rockets.** The `.ork` files in `paper/data/ork/sounding_rockets/` are used with
  `SoundingRocketCorpusV2Test`'s per-flight settings:
  - launch angle and altitude;
  - step 0.02 s / 3° and a 900 s limit, or 0.05 s / 5° and 320 s for the ascent-only historical set,
    which is cut 0.5 s after apogee;
  - standard atmosphere from the launch site;
  - the Arcas launcher exit velocity of 80 ft/s, applied by the same listener.

### The two stock configurations

- **Matched inputs (`bench`).** These are the program's unit-test preferences plus the launch-site
  atmosphere that ORP's RASAero importer derives from the file. The station pressure is the file's
  sea-level-reduced pressure times the standard-day ratio p_ISA(h)/p0, and the temperature is the
  file's. The harness computes both from the file's `LaunchSite` element and sets them through the public
  `SimulationOptions` API after import. For ORP this repeats what its importer already did, with
  identical results. For stock it gives the same air as ORP. This is the like-for-like comparison and the
  one used for "ORP worse than stock" below.
- **Stock defaults (`defaults`).** These are a fresh installation's preferences, with nothing set by the
  harness beyond step, step angle, maximum time and seed. Stock 24.12 then flies its default
  International Standard Atmosphere from the launch altitude and ignores the file's temperature and
  pressure. This is what a stock user gets on opening the file. ORP was also run this way; its numbers
  move by less than 0.1 point on the RASAero sets.

Stock's RASAero importer reads RASAero II's "Hexagonal" (double-wedge) fin section as Airfoil, with a
warning, on 19 of the 31 modelled flights (14 of the 24 SimVReal flights). On ORP's sounding `.ork` files it ignores the bevel lengths
of the double-wedge fins. Both are reported, not corrected, because they are what stock does with these
files.

### Scoring (identical for both programs)

- **Barometric records** are compared with the reading of a standard-atmosphere altimeter zeroed on the
  pad. This is ORP's `SimVRealBenchmarkTest.baroIndicatedApogee`, copied verbatim. It is a pure function
  of the atmosphere the simulation flew and the apogee, so each program is scored in its own air.
- **Other records** (GPS, accelerometer, optical, radar) are compared with the geometric apogee.
- **Error** is (predicted − measured) / measured. "Within 10%" counts |error| < 10%.
- **Splits** are as in ORP's tests. The alphabetical split puts the first 12 names in alphabetical order
  in one half and the rest in the other. The 2026-05-01 split separates the development-lock flights
  from the prospective hold-out flights.

## Apogee results

### SimVReal corpus (24 flights)

| Subset | n | RASAero II | ORP | Stock 24.12, matched | Stock 24.12, defaults |
|---|---|---|---|---|---|
| All flights, mean abs. error | 24 | 5.55% | 5.45% | 13.29% | 14.13% |
| All flights, signed mean | 24 | +2.05% | -0.70% | -4.11% | -1.79% |
| All flights, within 10% / 5% | 24 | 95.8% / 50.0% | 87.5% / 50.0% | 58.3% / 33.3% | 50.0% / 25.0% |
| Alphabetical first half | 12 | 5.23% | 5.17% | 9.56% | 10.52% |
| Alphabetical second half | 12 | 5.87% | 5.74% | 17.02% | 17.74% |
| 2026-05-01 development lock | 9 | 6.72% | 5.13% | 23.67% | 25.29% |
| 2026-05-01 prospective hold-out | 15 | 4.85% | 5.65% | 7.06% | 7.43% |
| Subsonic flights (ORP peak Mach < 1) | 13 | 5.43% | 5.14% | 7.79% | 9.41% |
| Supersonic flights (ORP peak Mach ≥ 1) | 11 | 5.69% | 5.82% | 19.79% | 19.70% |

RASAero II here is its own prediction embedded in each CDX1 file. Upstream OpenRocket at the fork point
gives 13.34% (matched) and 14.20% (defaults) on all 24 flights.

The development-lock flights are the ones ORP was developed against before 2026-05-01. ORP's advantage
over stock is much larger on those flights (5.1% against 23.7%) than on the prospective hold-out
(5.7% against 7.1%). Most of the gap is not selection, though: the development-lock set contains 6 of
the 8 flights above Mach 2, where stock's supersonic models fail (see the aerodynamics below). On the
hold-out set, RASAero II (4.85%) is better than both programs.

Per flight (error against the record; "matched" and "defaults" as above):

| Flight | Record | 2026-05-01 set | Real (ft) | RASAero II | ORP | Stock, matched | Stock, defaults | Stock note |
|---|---|---|---|---|---|---|---|---|
| Byrum | Baro | hold-out | 5,732 | -7.9% | +0.4% | +5.1% | +10.0% | |
| Cancer Descending | Baro | hold-out | 6,188 | +2.3% | -6.3% | -1.1% | +5.4% | |
| EZI-65 J450ST | Baro | dev-lock | 3,965 | +6.3% | +4.7% | +16.2% | +18.7% | |
| Gibb | Baro | hold-out | 3,913 | +7.5% | -3.9% | +4.0% | +10.2% | |
| Ion Drive | Baro | hold-out | 8,027 | +7.7% | -8.9% | -23.0% | -19.9% | Hexagonal fins read as Airfoil |
| Raven | Baro | dev-lock | 8,815 | +5.9% | +7.7% | +28.3% | +33.6% | |
| Thunder & Lightning | Baro | dev-lock | 3,577 | +11.5% | +1.3% | +11.0% | +17.7% | |
| Blister | Baro | hold-out | 9,026 | -8.0% | -11.4% | -14.3% | -11.8% | |
| Rabia | Baro | hold-out | 12,745 | -4.3% | -5.4% | -9.2% | -7.0% | |
| Rabia Short Fin Can | Baro | hold-out | 10,584 | -3.4% | -9.0% | -13.8% | -11.0% | |
| Torrent | Baro | hold-out | 12,807 | +7.1% | -6.1% | -7.2% | -5.2% | |
| Caliber Isp 04 Team 3 | Baro | hold-out | 3,964 | -2.2% | -6.8% | -1.7% | +0.8% | Hexagonal fins read as Airfoil |
| Caliber Isp 04 Team 1 | Baro | hold-out | 3,837 | +2.9% | -2.1% | +3.6% | +6.2% | Hexagonal fins read as Airfoil |
| Caliber Isp 04 Team 2 | Baro | hold-out | 3,710 | +4.5% | -0.3% | +5.3% | +7.9% | Hexagonal fins read as Airfoil |
| Caliber Isp 05 Columbia | Baro | hold-out | 5,085 | -4.7% | -7.1% | -1.0% | -0.0% | Hexagonal fins read as Airfoil |
| Caliber Isp 05 Discovery | Baro | hold-out | 4,930 | -1.9% | -4.8% | +1.3% | +2.5% | Hexagonal fins read as Airfoil |
| Kline-Rogers L500 | Optical | hold-out | 24,771 | +7.0% | -1.9% | +5.8% | +4.7% | Hexagonal fins read as Airfoil |
| Don't Debate This | Baro | dev-lock | 56,573 | +9.6% | +1.5% | -17.6% | -15.6% | Hexagonal fins read as Airfoil |
| Qu8k | Accel | hold-out | 121,478 | -1.5% | +10.5% | -9.6% | -8.7% | Hexagonal fins read as Airfoil |
| Proteus 6 | Accel | dev-lock | 85,067 | -4.2% | +3.3% | -87.6% | -89.0% | tumbles under thrust at 6.7 s; Hexagonal fins read as Airfoil |
| Full Metal Jacket BALLS 005 | Optical | dev-lock | 37,981 | +2.1% | +4.4% | +3.7% | +3.5% | Hexagonal fins read as Airfoil |
| Full Metal Jacket Black Rock 6 | Optical | dev-lock | 30,038 | +8.4% | +6.5% | -1.1% | -2.3% | Hexagonal fins read as Airfoil |
| A-601 Kinsel | GPS | dev-lock | 42,771 | -3.9% | +13.1% | +25.9% | +26.6% | Hexagonal fins read as Airfoil |
| AeroPac 104K | GPS | dev-lock | 104,659 | +8.7% | +3.6% | -21.7% | -20.5% | Hexagonal fins read as Airfoil |

Both programs give the same launch mass and motor for every flight. The apogee differences come from
aerodynamics, plus the geometry details each importer reads (fin section, fin-can shoulders, launch
lugs and rail guides).

For four representative flights, the harness also prints zero-alpha CD, CNa and CP on a Mach grid
(`diagnostics()`):

- **Proteus 6.** Stock's CNa above Mach 1.5 is half of ORP's, and its CP is 0.4-0.7 m further forward.
  The rocket loses its margin under thrust and tumbles.
- **MESOS.** The two programs stage at the same times. Stock's drag is 6-25% higher at Mach 1.5-4, and
  the flight peaks at Mach 3.2 instead of 4.2.
- **Raven and EZI-65.** Stock's subsonic drag is 17-30% lower than ORP's, and both flights overshoot in
  stock by 16-28%.

### RASAero published apogee table (31 of 36 flights modelled)

These are the flights of RASAero's public comparison table (rasaero.com/comparisons-alt.htm) that have
a published rocket file. Five have none and are skipped, as in `RASAeroPublishedComparisonTest`. The
seven "new" flights are not in the SimVReal corpus; six of them are original-RASAero ALX1 files.

| Subset | n | RASAero II (published) | ORP | Stock 24.12, matched | Stock 24.12, defaults |
|---|---|---|---|---|---|
| All modelled, mean abs. error | 31 | 6.06% | 6.03% | 13.77% | 14.48% |
| All modelled, signed mean | 31 | +2.84% | +0.34% | -3.77% | -1.97% |
| All modelled, within 10% / 5% | 31 | 80.6% / 45.2% | 83.9% / 51.6% | 54.8% / 32.3% | 45.2% / 25.8% |
| Overlap with SimVReal | 24 | 5.51% | 5.45% | 13.29% | 14.13% |
| New (not in SimVReal) | 7 | 7.93% | 8.01% | 15.43% | 15.70% |
| All modelled except MESOS | 30 | 6.22% | 6.17% | 12.85% | 13.60% |

The seven new flights:

| # | Flight | Record | Real (ft) | RASAero (published) | ORP | Stock, matched | Stock, defaults |
|---|---|---|---|---|---|---|---|
| 1 | MESOS 293K ft flight (two-stage) | GPS | 293,488 | -1.3% | -2.0% | -41.5% | -40.9% |
| 15 | Laser/LOC-2.1 (Tim Brown) | Optical | 15,818 | -6.0% | -0.7% | +0.7% | -1.8% |
| 16 | Laser/LOC-2.1 (Bill Barber) | Optical | 13,219 | +10.6% | +15.8% | +16.3% | +13.9% |
| 19 | Hubbub | Baro | 10,750 | +1.2% | -9.1% | -18.8% | -16.4% |
| 23 | EZI-65 J125 | Optical | 8,068 | -7.8% | -2.5% | -2.8% | -4.9% |
| 27 | EZI-65 J100 | Optical | 5,671 | +14.1% | +22.2% | +21.8% | +19.8% |
| 30 | McGarvey | Baro | 4,246 | +14.5% | +3.7% | +6.2% | +12.3% |

The other 24 rows are the SimVReal flights above, compared with RASAero's published prediction instead
of the CDX1-embedded one. All 31 rows are in
`paper/data/csv/upstream_comparison_rasaero_published_2026_10_15.csv`.

### MESOS two-stage flight

On MESOS (Kip Daugirdas, 2022; two stages, O4374 + M787; GPS apogee 293,488 ft):

| Program | Apogee | Error | Peak Mach |
|---|---|---|---|
| RASAero II, published | 289,789 ft | -1.3% | |
| ORP | 287,752 ft | -2.0% | 4.19 |
| Stock 24.12, matched | 171,758 ft | -41.5% | 3.19 |
| Stock 24.12, defaults | 173,359 ft | -40.9% | 3.20 |

The two programs separate, ignite and burn out at the same times (7.94 s, 23.10 s and 33.69 s), so the
gap is aerodynamic.

### Sounding rockets

These are the flights of `SoundingRocketCorpusV2Test` (sources and settings are in that test). The
"Hurricane" row has a calculated reference rather than a measurement, and is listed but not scored.

| Set | n | ORP | Stock 24.12, as ORP's test | Stock 24.12, defaults |
|---|---|---|---|---|
| Sounding rockets, mean abs. error | 7 | 17.3% | 33.2% | 32.4% |
| Sounding rockets, within 10% | 7 | 3 | 1 | 2 |
| Historical solids, mean abs. error | 12 | 4.7% | 14.0% | 13.3% |
| Historical solids, signed mean | 12 | +3.1% | +14.0% | +13.3% |
| Historical solids, within 10% | 12 | 11 | 5 | 4 |

| Vehicle | Record (ft) | ORP | Stock, as ORP's test | Stock, defaults | Note |
|---|---|---|---|---|---|
| HEROS 3 | 106,000 | -17.9% | -12.1% | -15.0% | stock ignores the fin bevels |
| Arcas Flight 2 (blunt nose) | 78,000 | +39.4% | +34.7% | +19.7% | nose not dimensioned in the source; no pressure thrust in stock |
| Arcas Flight 3 (blunt nose) | 90,200 | +43.4% | -79.0% | -79.9% | stock tumbles under thrust at 16.4 s |
| Arcas Flight 4 (secant nose) | 178,000 | +1.3% | -45.1% | -47.5% | |
| Arcas Flight 5 (secant nose) | 171,400 | +5.2% | -42.9% | -45.1% | |
| Nike-Apache NASA 14.108 GI | 528,000 | +3.2% | +11.3% | +9.7% | |
| Black Brant V VB | 897,638 | -10.7% | -7.5% | -9.7% | |
| Nike-Apache 14.75 GR | 570,000 | -3.0% | +4.6% | +4.9% | |
| Nike-Apache 14.78 UA | 490,000 | +1.3% | +8.0% | +8.0% | |
| Nike-Apache 14.133 NA | 470,000 | +4.9% | +13.1% | +13.1% | |
| Nike-Apache 14.210 GI | 535,000 | +8.3% | +16.6% | +16.7% | |
| Nike-Apache 14.213 UI | 495,000 | +6.8% | +15.1% | +15.0% | |
| Nike-Apache 14.214 UI | 500,000 | +6.5% | +14.8% | +14.8% | |
| Nike-Apache 14.242 UE | 555,000 | +1.6% | +10.0% | +10.1% | |
| Nike-Apache 14.244 UI | 590,000 | -1.5% | +6.4% | +6.3% | |
| Nike-Apache 14.247 UI | 595,000 | +0.4% | +8.5% | +8.4% | |
| Nike-Cajun UM | 426,000 | +16.8% | +32.2% | +29.2% | |
| Nike-Cajun Hurricane (not scored) | 404,000 | +1.1% | +12.6% | +10.1% | calculated reference |
| Nike-Deacon no. 1 | 356,000 | -1.3% | +19.8% | +17.0% | |
| Nike-Deacon no. 2 | 350,000 | -3.4% | +18.6% | +16.1% | |

ORP's `.ork` files for these vehicles were built for ORP; stock reads them with the warnings noted
above. The Arcas pressure-thrust input does not exist in stock. The blunt-nose Arcas records cannot test
a drag model (see ORP's README). ORP is +39% and +43% on them, stock is +35% and tumbles.

## Aerodynamic reference benchmarks

These are 19 of ORP's aerodynamic benchmarks against published wind-tunnel, range, flight and CFD data,
ported into the harness (`AeroBenchmarksTest`) with the same geometry, flight conditions, reference
points and error formula as ORP's tests. On ORP the harness reproduces each test's printed numbers.

**Fin sections stock cannot represent.** Where ORP's geometry uses a fin section stock cannot represent
(the double wedge "HEXAGONAL", bevel lengths, a blunt trailing-edge thickness, a leading-edge radius),
stock was run with each of its own sections (SQUARE, ROUNDED, AIRFOIL) at the same maximum thickness. The
best-scoring one is its headline, and the others are listed. In stock the fin section changes only drag.

| Benchmark (ORP test) | Source | Quantity, metric | n | Mach | ORP | Stock 24.12 (section) | Stock alternates |
|---|---|---|---|---|---|---|---|
| BasicFinnerDragBenchmarkTest | ADA636861 (range) | CD, MAPE | 8 | 1.08-4.30 | 7.5% | 77.0% (AIRFOIL) | ROUNDED 81.7%, SQUARE 117% |
| StaticMarginValidationTest | ADA636861 Table IX | CNa at zero alpha, MAPE | 8 | 1.08-4.30 | 6.2% | 46.7% | (no effect of section) |
| same | same | CNa at the range yaw, MAPE | 8 | 1.08-4.30 | 3.6% | 42.5% | |
| same | ADA636861 single shots | CNa transonic, MAPE | 6 | 1.06-1.38 | 6.8% | 35.3% | |
| StaticMarginValidationTest (Arcas) | NASA TN D-4014 | CNa per degree, MAPE | 5 | 1.8-4.63 | 5.0% | 40.5% | |
| same | same | CP, mean abs. error in % of length | 5 | 1.8-4.63 | 0.66% | 16.9% | |
| ArcasTnD4014AxialForceTest | TN D-4014 Fig. 5(b) | axial force, mean abs. error | 6 | 1.5-4.63 | 10.2% | 37.2% (AIRFOIL) | ROUNDED 40.7%, SQUARE 64.8% |
| NacaRm10FinnedBodyDragBenchmarkTest | NACA TN 3320 (flight) | fore drag / total / base, MAPE | 16 | 0.95-3.0 | 6.0% / 12.8% / 86.8% | 43.6% / 48.7% / 86.6% (AIRFOIL) | fore drag: ROUNDED 63.0%, SQUARE 103% |
| NacaReport1160Rm10ComponentDragTest | NACA Report 1160 | fin fore-drag increment / finned total / body total | 4 | 1.49-1.98 | 7.0% / 1.1% / 3.2% | 85.7% / 38.0% / 11.1% (AIRFOIL) | increment: ROUNDED 121%, SQUARE 196% |
| same | same | body friction / pressure / base / finned base | 4 | 1.49-1.98 | 8.0% / 5.3% / 9.7% / 29.0% | 13.6% / 35.9% / 59.8% / 41.6% | |
| HypersonicConeDragBenchmarkTest | DTIC AD0487365 | CD, MAPE | 11 | 6.5-17.2 | 14.7% | 21.7% | (no fins) |
| NacaTn3650TransonicFinDragTest | NACA TN 3650 (flight) | 6% wing drag, MAPE | 8 | 0.9-1.6 | 14.6% | 68.4% (AIRFOIL) | ROUNDED 131%, SQUARE 221% |
| AgardBDragBenchmarkTest | AEDC-TR-70-100 | CD on wing area, MAPE | 6 | 0.2-1.0 | 20.7% | 30.6% | |
| NacaRmA52H28BenchmarkTest | NACA RM A52H28 | forebody drag of five noses, MAPE | 25 | 1.24-3.67 | 20.1% | 38.5% | |
| BaseDragModelTest | NACA TN 3393, turbulent | base pressure, MAPE | 4 | 2.73-4.48 | 16.4% | 10.9% | |
| ChapmanLaminarBaseDragTest | NACA TN 3393, laminar | base pressure, MAPE | 4 | 2.73-4.48 | 4.4% | 23.6% (stock has one base-drag law) | |
| TN 3393 ogive-cylinder, whole vehicle | NACA TN 3393 | base drag, turbulent / laminar, MAPE | 4 / 4 | 2.73-4.48 | 15.5% / 28.9% | 10.9% / 23.6% | |
| BaseDragForebodyViscousTest | Hart, NACA RM L52E06 | base drag, configuration A / C (finned), MAPE | 11 / 8 | 0.7-1.25 | 17.4% / 87.9% | 18.6% / 50.2% | |
| same | same | total drag, configuration A / E, MAPE | 8 / 8 | 0.7-1.3 | 18.2% / 42.0% | 20.8% / 15.1% | |
| BaseDragModelTest (Hart anchor points) | NACA RM L52E06 | base drag, MAPE | 9 | 0.95-1.30 | 4.2% | 14.2% | |
| NasaTmX653K1FloorTest | NASA TM X-653 | fin CNa increment, MAPE | 2 | 4.06, 5.82 | 14.2% | 53.7% | |
| SupersonicBodyLiftValidationTest | DATCOM 4.2.1.1-B test data | cone-cylinder CNa, MAPE | 57 | 1.36-5.04 | 4.9% | 22.6% (stock gives 2.0 per radian at every Mach) | |
| same | Landrum, NASA TM-78813 | CN at 2° / 4°, MAPE | 4 | 1.6-4.63 | 12.4% / 12.5% | 19.3% / 15.5% | |
| BunescuANFCfdComparatorTest | Bunescu 2025 (URANS CFD) | axial force, MAPE / CN at 10° | 5 / 1 | 0.4-3.5 | 20.0% / 23.4% | 34.5% (ROUNDED) / 46.7% | axial force: AIRFOIL 34.5%, SQUARE 61.0% |
| BasicFinnerCmq / PitchDampingReferences | ADA636861 (range), per shot / Table IX | Cmq + Cmα̇, MAPE | 47 / 8 | 1.06-4.30 | 20.1% / 16.4% | not available | |
| same | ARL-TR-6725 planar CFD (Basic Finner) | Cmq + Cmα̇, all / M ≥ 1.1 | 13 / 9 | 0.5-4.5 | 9.1% / 11.2% | not available | |
| BhagwandinSahuCmqComparatorTest | ARL-TR-6725 (Air Force Modified Finner) | Cmq + Cmα̇, all / M ≥ 1.1 | 13 / 6 | 0.6-2.5 | 14.6% / 12.0% | not available | |

Stock OpenRocket has no pitch-damping derivative to compare. Its damping is a moment proportional to the
square of the pitch rate, with a ×3 factor (`BarrowmanCalculator.java:990-1009`).

### Basic Finner drag (ADA636861, aeroballistic range)

| Mach | Range CX0 | ORP | Error | Stock AIRFOIL | Error | Stock ROUNDED | Error | Stock SQUARE | Error |
|---|---|---|---|---|---|---|---|---|---|
| 1.077 | 0.863 | 0.925 | +7.2% | 0.953 | +10.4% | 1.000 | +15.9% | 1.157 | +34.0% |
| 1.293 | 0.731 | 0.830 | +13.5% | 0.879 | +20.2% | 0.918 | +25.6% | 1.072 | +46.7% |
| 1.832 | 0.585 | 0.539 | -7.8% | 0.815 | +39.3% | 0.843 | +44.0% | 0.997 | +70.4% |
| 2.375 | 0.484 | 0.444 | -8.3% | 0.783 | +61.8% | 0.805 | +66.3% | 0.959 | +98.1% |
| 2.718 | 0.435 | 0.405 | -6.8% | 0.769 | +76.7% | 0.787 | +81.0% | 0.941 | +116.3% |
| 3.147 | 0.373 | 0.369 | -1.0% | 0.753 | +101.9% | 0.769 | +106.3% | 0.922 | +147.3% |
| 3.734 | 0.309 | 0.333 | +7.7% | 0.736 | +138.2% | 0.750 | +142.7% | 0.902 | +191.9% |
| 4.300 | 0.271 | 0.291 | +7.4% | 0.725 | +167.4% | 0.736 | +171.7% | 0.888 | +227.6% |

Stock has no fin thickness wave drag. Its fin pressure drag is a leading-edge bluntness term plus a
trailing-edge base term, applied to span × thickness (`FinSetCalc.java:637-664`). For the Basic Finner's
8%-thick fins this term stays near 0.5 of the reference area at every supersonic Mach.

### Basic Finner normal-force slope (ADA636861 Table IX, per radian)

| Mach | Range | ORP, α = 0 | Error | Stock, α = 0 | Error | ORP at range yaw | Error | Stock at range yaw | Error |
|---|---|---|---|---|---|---|---|---|---|
| 1.077 | 18.47 | 17.95 | -2.8% | 12.63 | -31.6% | 18.43 | -0.2% | 12.83 | -30.5% |
| 1.293 | 18.27 | 18.84 | +3.1% | 10.89 | -40.4% | 19.09 | +4.5% | 11.20 | -38.7% |
| 1.832 | 11.78 | 11.48 | -2.6% | 6.43 | -45.4% | 11.61 | -1.5% | 6.65 | -43.6% |
| 2.375 | 10.52 | 9.52 | -9.5% | 5.15 | -51.0% | 9.68 | -8.0% | 5.40 | -48.6% |
| 2.718 | 9.01 | 8.76 | -2.8% | 4.69 | -48.0% | 8.98 | -0.4% | 5.03 | -44.2% |
| 3.147 | 8.69 | 8.05 | -7.3% | 4.28 | -50.8% | 8.23 | -5.3% | 4.56 | -47.5% |
| 3.734 | 8.32 | 7.39 | -11.2% | 3.89 | -53.3% | 7.91 | -4.9% | 4.68 | -43.7% |
| 4.300 | 7.74 | 6.93 | -10.5% | 3.62 | -53.2% | 7.45 | -3.7% | 4.43 | -42.8% |

Stock's supersonic fin lift slope uses K1 = 2/β per panel (`FinSetCalc.java:405`). That is half the
linear-theory slope of a fin panel, which is why stock's finned-body normal-force slopes are 40-55% low
here and on the Arcas.

### Supersonic and hypersonic highlights

Pooled total-drag error over 10 benchmarks and 11 quantities (Basic Finner, Arcas axial force, RM-10
total, Report 1160 body and finned totals, hypersonic cones, A52H28, Bunescu axial force, Hart totals,
AGARD-B). Stock is at its best fin section for each benchmark.

| Mach band | n | ORP | Stock 24.12 |
|---|---|---|---|
| M ≤ 1 | 18 | 26.8% | 30.5% |
| 1 < M ≤ 3 | 57 | 14.8% | 33.5% |
| M > 1 | 83 | 14.8% | 37.5% |
| M > 3 | 26 | 14.8% | 46.2% |
| M > 5 (hypersonic cones) | 11 | 14.7% | 21.7% |

Above Mach 3, ORP and stock score:
- Basic Finner drag: 5.4% and 136%;
- Arcas axial force: 10.9% and 76.8%;
- A52H28 noses: 19.3% and 34.0%.

The pooled normal-force slope (Basic Finner both ways, Arcas, TM X-653, the DATCOM cone-cylinders,
Bunescu) scores:

| Mach band | n | ORP | Stock |
|---|---|---|---|
| M > 1 | 81 | 5.4% | 29.1% |
| M > 3 | 53 | 5.5% | 29.2% |
| M > 5 | 9 | 7.8% | 24.3% |

Arcas centre of pressure: ORP 0.66% of the body length against stock 16.9% at M ≥ 1.8. Above Mach 3 it is
1.1% against 22.3%, with stock's CP too far forward.

Hypersonic cones: at Mach 6.5-9, ORP is 1.5-26% off and stock 17-64%. At Mach 14.3-17.2, stock is
closer (-1.5% to +2.8%) than ORP (-16% to -33%).

Where stock OpenRocket's own documented limits apply (24.12 source):
- **Supersonic fin tables** (`FinSetCalc.java:395-396`) are built up to Mach 5. The interpolator holds
  the last value beyond that (`LinearInterpolator.java:120-121`), so fin CNa is frozen above Mach 4.9.
  This shows in TM X-653 at Mach 5.82.
- **Fin coefficients between Mach 0.9 and 1.5** come from a subsonic/supersonic bridge
  (`FinSetCalc.java:384-385`).
- **Conical and ogive nose pressure drag** is computed only below Mach 4 and held constant above
  (`SymmetricComponentCalc.java:438`). It uses the shoulder slope, which is zero for a tangent ogive
  (`SymmetricComponentCalc.java:87-88`), so stock's tangent-ogive forebody drag is 64-78% low in A52H28.
- **Power, parabolic, Haack and ellipsoid nose tables** end between Mach 1.7 and 3.6 and are held
  constant beyond (`SymmetricComponentCalc.java:235-259`).
- **Supersonic base drag** is 0.25/M (`BarrowmanCalculator.java:891`), and the body-lift constant is 1.1
  (`SymmetricComponentCalc.java:40`).

### Not compared

- **No stock counterpart:**
  - pitch-damping derivatives (above);
  - Magnus and vortex side force (`MagnusBenchmarkTest`, `VortexSideforceBenchmarkTest`);
  - the Cmα̇ split (`SznajderCmAlphaDotComparatorTest`);
  - the theory-trend `TobakCmqBenchmarkTest`.
- **No published data:**
  - `SupersonicRollDampingTest` and `DynamicStabilityBenchmarkTest` (self-consistency);
  - `MultiSourceValidationTest` (computed targets);
  - `Phase4HypersonicTest` and `Phase5ValidationTest` (analytic checks);
  - `TwoToTangoBenchmarkTest` (RASAero simulation targets).
- **ORP-internal laws with no stock equivalent:** `NacaTn3650FinWaveDragTest`, `FinnedBaseTrailingEdgeLawTest`,
  `TwoDimensionalBaseDragTest` and the section-level tests in `aerodynamics/barrowman/`. Their
  whole-vehicle counterparts are compared above.
- **`JorgensenCrossflowCdBenchmarkTest`** checks constants only.
- **`AckeretFinWaveDragBenchmarkTest`** is a theory check rather than data. Stock has no thickness wave
  drag, so its fin pressure drag is 13 times the linear-theory value there (ORP: 0.7% from theory).
- **Not run at the fork point:** the fuzz sweep. The aerodynamic benchmarks were run at the fork point.
  Every headline metric agrees with 24.12 to within 5%. The exception is the SQUARE and ROUNDED
  fin-section variants of the RM-10 and Report 1160 base / fore-drag split, which differ because upstream
  moved fin trailing-edge base drag between those terms after 24.12.

The two programs compute air viscosity differently. Tests that set a Reynolds number reach it with each
program's own viscosity; the others differ by about 1.3% in Reynolds number.

## Robustness: random-rocket sweep

ORP's geometry fuzzer (`AeroFuzzCampaignTest`) was ported into the harness as `FuzzCampaignTest`. Each
random rocket gets three checks:
- a fine sweep from Mach 0.01 to 10 at α = 0, on a 0.002 grid, recording CD, CNa, CP (as the
  moment slope CNa·xCP/L) and Cmq;
- a sweep of α from 0 to 20°, 90-180° and two negative angles at 13 Mach numbers and three roll angles;
- a re-evaluation of random points on a freshly built rocket with a fresh calculator.

The findings are:
- **Continuity:** a step of more than 3% between neighbouring grid points, classed as an isolated STEP
  or a steep but smooth STEEP;
- **Non-finite values and exceptions;**
- **Sign errors:** CNa < 0, CN < 0, or Cmq > 0;
- **CP outside the body:** the CP more than a quarter body length beyond either end, with CNa ≥ 1;
- **Determinism:** the re-evaluated point must be bitwise equal to the sweep's value.

The same seed builds the same rocket in both programs. ORP's factory draws are kept, and the two
ORP-only fin features are mapped for stock: the double-wedge section becomes AIRFOIL, stock's only
sharp-trailing-edge section, and the leading-edge bevel is dropped. That affects 714 and 765 of the
2,000 rockets in the two runs. Stock has no pitch-damping derivative, so its Cmq checks are not
applicable.

Checks of the port on the ORP tree:
- for all 2,000 seeds, the ported factory builds ORP's rockets;
- 131,900 sampled coefficients are bitwise equal to ORP's own probe;
- ORP's campaign and the port give identical result rows.

Two seed ranges were run:
- 1,000,000-1,001,999, ORP's default. This range is in-sample for ORP: its campaign regressions were found there.
- 9,000,000-9,001,999, not used before, so out of sample.

| Check | ORP, in-sample | Stock, in-sample | ORP, new seeds | Stock, new seeds |
|---|---|---|---|---|
| Rockets that crash | 0 | 1 | 0 | 0 |
| Exceptions / non-finite outputs / CD ≤ 0 | 0 / 0 / 0 | 0 / 0 / 0 | 0 / 0 / 0 | 0 / 0 / 0 |
| Rockets with a CD or CNa step (> 3%) | 0 | 0 | 0 | 0 |
| Rockets with a CP step (> 3% of length) | 0 | 181 | 0 | 159 |
| CP step points (STEP / STEEP) | 0 / 0 | 861 / 5,702 | 0 / 0 | 699 / 4,843 |
| Rockets with the CP outside the body | 50 | 206 | 53 | 181 |
| Rockets with CNa < 0 at small α (points) | 1 (3) | 1 (17) | 1 (444) | 1 (5,035) |
| Rockets whose CNa at M 10 exceeds 1.1 × CNa at M 2 | 45 | 0 | 34 | 0 |
| Rockets failing bitwise determinism | 0 | 1,888 | 0 | 1,910 |
| Aerodynamic evaluations per CPU second | 7,143 | 6,843 | 6,996 | 9,811 |

What the stock findings are:

- **The crash (seed 1000704)** is in stock's mass model, not its aerodynamics.
  `MassCalculator.calculateLaunch` throws "attempted to initialize an InertiaMatrix with a negative
  inertia value" for a three-stage rocket with a Haack shoulder and an equal-radius ogive interstage. It
  crashes whichever fin section is used. ORP builds and evaluates the same rocket.
- **The CP steps** are real discontinuities in stock's centre of pressure:
  - 89 and 78 rockets step at Mach 1.998 → 2.0;
  - 25 and 20 rockets step at Mach 0.5;
  - the rest step between Mach 2 and 10.
  - Most are attributed to tube fins (157 of the 181 in-sample STEP rockets carry tube fins), then
    freeform and trapezoidal fins.
- **Neither program shows a CD or CNa step** larger than 3% on this grid. Stock's transonic and
  table-end transitions are smooth at that threshold.
- **The determinism failures are last-bit differences**, about 1e-16 relative and at most 1.4e-14. A
  point evaluated during the sweep differs in the last bits from the same point on a fresh rocket. This
  has no practical consequence, but stock's results depend on evaluation history and ORP's do not.

**Where ORP is worse:**
- In 45 and 34 rockets, ORP's CNa at Mach 10 is more than 10% above its value at Mach 2 (ratios
  1.11-1.39). The campaign flags this as a monotonicity finding. All of these rockets are single-stage,
  and about half have no fins. Stock never does this.
- 2 of the in-sample rockets have their CP outside the body in ORP but not in stock. Against that, 158
  are flagged in stock only.

**Speed.** The aerodynamic evaluation rate is about the same: ORP was 4% faster in one run and 29% slower
in the other, on a machine shared with other work. Stock was run with its log level set to WARN, as ORP's
tests are. At stock's default DEBUG level, its tube-fin calculator logs every evaluation, and the first
attempt failed under the volume of logging.

## Speed

The SimVReal corpus was flown in bench mode one flight at a time in a single JVM, eight passes per
program. The first pass warms up the JIT and is excluded. Same machine and JDK; the machine was shared
with other jobs, so treat differences under about 20% as noise.

| Program | Total per pass (median) | Median wall time per flight |
|---|---|---|
| ORP | 2.54 s | 0.040 s |
| Stock 24.12 | 3.12 s | 0.071 s |
| Upstream at the fork point (2 passes) | 3.62 s | 0.082 s |

Over the 23 flights that end normally in both programs, ORP takes 2.40 s against stock's 3.10 s. Per flight
the ratio is mixed:
- ORP is faster on 12 of 23 flights and slower on 11, with a median ORP/stock ratio of 0.95 and a range of
  0.13-2.0.
- ORP is 1.4-2 times slower on the high-Mach flights (A-601, AeroPac, Don't Debate This, Qu8k), where
  its supersonic models do more work.
- Stock is up to 8 times slower on several subsonic flights.

A whole flight takes 0.02-0.55 s in either program, so speed is not a reason to choose one over the other.

## Where ORP is worse than stock OpenRocket

These are all the cases found, with stock at matched inputs and, for aerodynamics, at its best fin section.

**Flights, |error| larger in ORP:**
- **SimVReal (7 of 24).**

  | Flight | ORP | Stock |
  |---|---|---|
  | Cancer Descending | 6.3% | 1.1% |
  | Caliber Isp 04 Team 3 | 6.8% | 1.7% |
  | Caliber Isp 05 Columbia | 7.1% | 1.0% |
  | Caliber Isp 05 Discovery | 4.8% | 1.3% |
  | Full Metal Jacket Black Rock 6 | 6.5% | 1.1% |
  | Full Metal Jacket BALLS 005 | 4.4% | 3.7% |
  | Qu8k | 10.5% | 9.6% |

  Four of the seven are subsonic barometric flights where ORP is low by 5-7%. ORP's subsonic drag is
  higher than stock's by design; SUPERSONIC_MODELING.md lists the terms. The other three are supersonic
  flights where both programs are within 11%.
- **Published table (9 of 31).** These are the 7 SimVReal flights above plus:
  - EZI-65 J100: ORP 22.2%, stock 21.8%;
  - Laser/LOC-2.1 (Tim Brown): ORP 0.71%, stock 0.67%.
- **Sounding rockets (3 of 20).**

  | Vehicle | ORP | Stock |
  |---|---|---|
  | HEROS 3 | 17.9% | 12.1% |
  | Arcas Flight 2, blunt nose | 39.4% | 34.7% |
  | Black Brant V | 10.7% | 7.5% |

**Aerodynamic metrics where ORP scores worse:**
- **Hart, NACA RM L52E06, finned bodies.**
  - Configuration C base drag: ORP 87.9%, stock 50.2%.
  - Configuration E total drag: ORP 42.0%, stock 15.1%.
  - ORP's finned-base augmentation raises base drag where Hart measured fins lowering it. The forebody
    viscous variant that fixes this is off by default.
- **NACA TN 3393 turbulent base pressure.** The base-drag function scores ORP 16.4%, stock 10.9%. The
  whole vehicle scores ORP 15.5%, stock 10.9%. ORP is worse at 3 of 4 points.
- **NACA TN 3393 laminar base pressure, whole vehicle.** ORP 28.9%, stock 23.6%. ORP's laminar law alone
  scores 4.4%, but the whole-vehicle calculation does not reach it at Mach ≥ 3.5.
- **RM-10 base drag.** A tie: ORP 86.8%, stock 86.6%; both are far off.

**Aerodynamic points where ORP is worse, inside benchmarks it wins overall:**
- A52H28: 8 of 25 points, all Power-Quarter and Paraboloid noses at Mach ≥ 1.4–2, plus LD-Haack at 3.67.
  The margins are 1-10 points.
- AGARD-B at Mach 0.2.
- Arcas axial force at Mach 1.5 and 1.8.
- 6 of 57 DATCOM cone-cylinder points.
- Landrum CN at Mach 1.6.
- Bunescu axial force at Mach 0.4, 0.95 and 1.6.
- Hart configuration A base drag at Mach 1.10 and 1.15, and total drag at Mach 1.10.
- The hypersonic cones at Mach 14.3 and 17.2 (4 points).
- 5 of 16 RM-10 base-drag points.
- TN 3650 wing drag at Mach 1.6: ORP -29.6%, stock +21.9%.

**Random-rocket sweep.**
- ORP's CNa rises by more than 10% from Mach 2 to 10 on 45 and 34 rockets; stock never does.
- 2 rockets have their CP outside the body in ORP only (158 in stock only).

**Speed.** ORP is slower than stock on the high-Mach flights. In one of the two sweeps, ORP's
aerodynamic evaluation was 29% slower.

## Caveats

- **Small samples.** There are 24, 31, 7 and 12 flights per set. One flight moves a set's mean absolute
  error by 0.3-2 points. The difference between ORP and RASAero II (now 5.92% against 5.55%; 6.61% against
  6.06%) is inside that noise. The difference between ORP and stock (5.92% against 13.29%) is not.
- **Development set and hold-out.**
  - ORP was developed while these corpora were in use. The 2026-05-01 development-lock flights, the
    Basic Finner and several other benchmarks were reference points during development; ORP's test
    sources say which.
  - On the prospective hold-out SimVReal flights, ORP leads stock by only 1.4 points (5.65% against
    7.06%), and RASAero II is better than both (4.85%).
  - The seven RASAero published-table flights outside SimVReal are a true hold-out: ORP 8.01%, RASAero
    7.93%, stock 15.43%.
- **Stock gets the benefit of the doubt in the aerodynamics.** Its headline uses its best fin section per
  benchmark. That choice is made against the reference data, so stock's aerodynamic numbers are a lower
  bound on its error.
- **Importer and file-format differences are part of the result.**
  - Stock reads RASAero's double-wedge fins as Airfoil and ignores ORP-only `.ork` fields (fin bevels).
  - Stock has no nozzle-exit pressure-thrust input.
  - Launch mass and motor were checked to be identical in every flight, but the comparison does not
    separate the importer from the aerodynamics.
- **Barometric scoring.** The altimeter conversion is applied identically to both programs. Without it
  (geometric apogee against every record), both programs' errors on the 16 barometric records change.
  These numbers are in the per-program CSVs of the harness (`geometric_err_pct`).
- **Test preferences.** Matched inputs use each program's unit-test preferences, as ORP's published
  numbers do. A stock user's preferences differ: see the "defaults" columns.

## Reproducing

1. Get the two source trees:
   - Stock OpenRocket 24.12: `git archive release-24.12` (or commit `133b558de`) from the upstream
     repository, or the corresponding commit in this repository's history, plus the `openrocket-database`
     submodule at `1512874a`.
   - ORP: this repository at `7bc58f121` or later.
2. Install the harness into each tree with `scripts/compare-upstream/install.sh <tree> upstream` and
   `install.sh <tree> orp` (see [the harness README](../scripts/compare-upstream/README.md)).
3. In each tree, run (Java 17 or newer, headless):
   ```
   ./gradlew :core:test --tests 'info.openrocket.core.compare.*' -PcompareData=<dir containing simvreal/> -PcompareThreads=1
   ```
   The validation corpus (`simvreal/`) is third-party and is not distributed.
4. Merge the outputs (`core/build/test-output/compare-upstream/<program>/`) with
   `scripts/compare-upstream/analyze_flights.py` and `analyze_aero.py`.

The merged results are in `paper/data/csv/`:

| File | Contents |
|---|---|
| `upstream_comparison_simvreal_2026_10_15.csv` | per flight, both programs, both modes; fork point included |
| `upstream_comparison_rasaero_published_2026_10_15.csv` | the 36-row published table |
| `upstream_comparison_sounding_2026_10_15.csv` | sounding and historical flights |
| `upstream_comparison_timing_2026_10_15.csv` | wall time per flight and pass |
| `upstream_comparison_aero_points_2026_10_15.csv` | every aerodynamic reference point, both programs, every stock fin section |
| `upstream_comparison_aero_summary_2026_10_15.csv` | per-benchmark metrics |
| `upstream_comparison_aerofuzz_2026_10_15.csv` | random-rocket sweep summary |
