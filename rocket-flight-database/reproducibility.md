# Rocket Flight Database: snapshot and reproducibility

This directory holds a frozen copy of the tables of the published Rocket Flight Database (RFD) v1.2
(GitHub `AidanSYu/rocket-flight-database`, Zenodo DOI 10.5281/zenodo.19976138, CC-BY-4.0):

- `flight_comparison.csv`: 25 high-power flights (24 single-stage flights and the MESOS 293K two-stage
  flight) with their measured apogees, RASAero II predictions and the OpenRocket Plus predictions published
  in RFD v1.2.
- `sounding_rockets_exploratory.csv`: 20 historical sounding-rocket flights, with the primary source cited
  per row.

**The OpenRocket Plus columns are not current.** `apogee_thiswork_ft`, `err_thiswork_pct` and
`abs_err_delta_pp` come from an earlier model version, evaluated in a test atmosphere that was 8-14% too
dense and with barometric records scored as geometric heights. They are not comparable with the current
model. For current results see [SUPERSONIC_MODELING.md, Corpus results](../SUPERSONIC_MODELING.md#corpus-results)
(24-flight benchmark: mean absolute apogee error 5.45%, RASAero II 5.55%).

## Columns of `flight_comparison.csv`

| Column group | Columns | Source |
|---|---|---|
| Measured ground truth | `apogee_real_ft`, `peak_mach`, `flight_data_type`, `data_source`, `diameter_in`, `launch_site_alt_ft` | Published RFD (instrumented flight records: barometric, GPS, optical, accelerometer, radar) |
| Commercial reference | `apogee_rasaero_ft`, `err_rasaero_pct` | Rogers Aeroscience public RASAero II altitude-comparison set (as published in the RFD) |
| OpenRocket Plus (RFD v1.2) | `apogee_thiswork_ft`, `err_thiswork_pct`, `abs_err_delta_pp` | Earlier OpenRocket Plus model version (see above) |

The measured and RASAero II columns are external values and are never regenerated from this codebase.

## Reproducing the current numbers

From the repository root (JDK 17 or later):

```
# 24 single-stage flights (SimVReal); -Pverbose prints the per-flight table
./gradlew :core:test --tests "info.openrocket.core.aerodynamics.SimVRealBenchmarkTest" -Pslow -Pverbose
```

The predicted apogees and the summary statistics are printed to the test output (JUnit XML system-out).
The MESOS 293K flight is `SimVRealBenchmarkTest.testMesosFlight`; the sounding-rocket flights are
`SoundingRocketCorpusV2Test`.

## Provenance of ground truth

The 24 single-stage real apogees and RASAero II references are Rogers' published flight-comparison values;
the MESOS real apogee (293,488 ft) is from the SimVReal flight record. Sounding-rocket real apogees are
radar, beacon or GPS values with the primary source cited per row in `sounding_rockets_exploratory.csv`.
