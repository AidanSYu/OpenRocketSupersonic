# ORP against RASAero II's own published apogee-accuracy table (2026-10-15)

**Question.** Is ORP as accurate as RASAero II's own published accuracy, on the same flights?

> **Update 2026-11-09.** The corpus-sized base-drag and friction constants are now off by default
> (SUPERSONIC_MODELING.md, "Cross-validation of the corpus-sized constants"). On the current model the
> 31 modelled flights score a mean |error| of **6.61%** (RASAero II published 6.06%), the 24 corpus
> flights 5.92% (5.51%) and the 7 flights outside the corpus 9.00% (7.93%); MESOS is -3.21%.
> `csv/rasaero_published_orp_results_2026_10_15.csv` holds the current results. The analysis below
> describes the model of 2026-10-15 and is kept as the record of that comparison.

**Answer (model of 2026-10-15).** On the 31 published flights we can model, the two tools are statistically
indistinguishable. ORP's mean |error| is 6.03% and RASAero's published value is 6.06%. ORP is
within ±10% on 83.9% of these flights against RASAero's 80.6%, and within ±5% on 51.6% against
45.2%. The per-flight difference in |error| is −0.03 points, with a bootstrap 95% interval of
[−2.0, +1.9]. ORP has the smaller error on 14 of the 31 flights.

The page's headline "Average Error = 3.47%" is a **signed** mean. RASAero's mean |error| on its
own 36 flights is **6.24%**.

This is a pure hold-out report. No model code or constant was changed for it, and none should be
changed because of it.

## Source

- RASAero II, "Comparisons with Altitude Data": https://www.rasaero.com/comparisons-alt.htm,
  fetched 2026-10-15. The table is identical to a copy printed 2026-04-10. It has 36 flights, flown on
  barometric, GPS, optical-track, integrated-accelerometer and on-board-video data.
- Announcement: https://www.rocketryforum.com/threads/updated-rasaero-ii-flight-simulation-apogee-altitude-accuracy-plot-on-rasaero-web-site.178878/
  (returns HTTP 403 to automated fetches, so it was not read).
- Transcription (our own): `csv/rasaero_published_altitude_2026_10_15.csv`. Each row gives the
  flight, the motors, the record type, the measured apogee, RASAero's published prediction and
  error, the ORP input file, and the RASAero predictions written inside the published rocket files.
- ORP results: `csv/rasaero_published_orp_results_2026_10_15.csv`.

## RASAero's own statistics, recomputed

| Statistic over the 36 published flights | Value |
|---|---|
| Signed mean of (sim − real)/real | **+3.47%**, the page's "Average Error" |
| Mean \|error\| | 6.24% |
| Median \|error\| | 6.05% |
| \|error\| < 10% | 29/36 = 80.6% |
| \|error\| < 5% | 15/36 = 41.7% |
| Standard deviation of the signed error | 6.46% |

Every per-flight percentage on the page reproduces from its two altitudes to 0.01%.

`SimVRealBenchmarkTest` prints "TARGET: Match RASAero II accuracy (avg ~3.5%, ...)" next to ORP's
mean |error|. That compares a mean |error| with a signed mean. The like-for-like target is 6.24%.

**What the published "RASAero II" column actually holds.** For 26 of the 36 flights, the
published prediction is the "RASAero Prediction" written in the flight's original-RASAero ALX1
file. Twenty of those 26 rockets also have a RASAero II CDX1 file. For 15 of the 20, the CDX1
gives a prediction that differs by more than rounding. Examples:

| Flight | Published / ALX1 | CDX1 (RASAero II) |
|---|---|---|
| Rabia | 12777 | 12197 |
| Gibb | 4310 | 4205 |
| Proteus 6 | 86799 | 81499 |
| Torrent | 13852 | 13717 |

Ten flights have no ALX1 file:

- AeroPac and MESOS match their CDX1 files.
- Qu8k, Don't Debate This and A-601 match neither file (116254 / 62308 / 41086 against the CDX1
  values 119684 / 61982 / 41098).
- The other five have no rocket file at all.

On the 24 corpus flights, the CDX1-embedded RASAero II predictions score 5.55% mean |error| and
95.8% within ±10%. The website values score 5.51% and 87.5%.

## Flight accounting

| | Count |
|---|---|
| Published flights | 36 |
| Already in the 24-flight SimVReal corpus | 24 (every corpus flight is on the page) |
| New, i.e. not in the corpus | 12 |
| New and modelled | 7 |
| Skipped, no published input | 5 |
| **Modelled in total** | **31** |

The 7 new modelled flights:

| Flight | Input |
|---|---|
| MESOS 293K | `simvreal/Docs/Mesos` CDX1 plus its two KIP motor files |
| Laser/LOC-2.1, Tim Brown | ALX1 |
| Laser/LOC-2.1, Bill Barber | ALX1 |
| Hubbub | ALX1 |
| EZI-65 J125 | ALX1 |
| EZI-65 J100 | ALX1 |
| McGarvey | ALX1 |

The 5 skipped flights, with their RASAero published errors:

| Flight | RASAero error | Why skipped |
|---|---|---|
| ThreeCarbYen 2018 | +5.72% | No rocket file, geometry, mass or staging found. The apogee itself is an extrapolation past the last GPS fix at 160,000 ft. |
| Our Project R | +8.94% | Only a 1997 HPR magazine article; no file found. RASAero also imposed a 3.5° coning angle. |
| Proteus 6.5 | +6.10% | No file. Proteus 6 is a different vehicle and flight. |
| Violent Agreement SS Sustainer | +11.93% | No rocket file or published geometry/mass found. |
| Violent Agreement | +4.11% | No rocket file or published geometry/mass found. |

Together these 5 average +7.36% (signed and |error| alike) for RASAero. Leaving them out flatters
neither tool.

The six ALX1-only flights use original-RASAero rocket files that sit in `simvreal/RasAero Sims/`
but are not in the corpus. `RASAeroPublishedComparisonTest.alx1ToCdx1` transcribes each one field
for field into the CDX1 schema, and ORP's own RASAero importer then reads the result.
`testAlx1TranscriptionMatchesPairedCdx1` checks the transcription on the 20 rockets published in
both formats:

- Geometry and launch mass are identical in every pair. The CG differs only where the ALX1 gives none.
- Apogee agrees to 0.00% in all 19 pairs whose motor name binds.
- Proteus 6's ALX1 names its motor "P9381 (Loki-EX)" where rasp.eng and the CDX1 use "LR-EX".

## Method

The method is that of `SimVRealBenchmarkTest`:

- ORP's own RASAero importer (`GeneralRocketLoader`).
- The RASAero launch-site atmosphere.
- dt 0.05 s, a 3° step angle, a 2400 s limit and the benchmark seed.
- Motors from `simvreal/rasp.eng`, plus the MESOS KIP `.eng` files.
- A barometric record is compared with the reading a standard-atmosphere altimeter zeroed on the
  pad would give (`baroIndicatedApogee`). Every other record is compared with the geometric apogee.

The 24 overlap flights reproduce `SimVRealBenchmarkTest` flight for flight. Its mean |error| is
5.45%; the value frozen in its 2026-10-15 gate comment is 5.49%.

## Results on identical flights

Signed error is (predicted − measured)/measured. "Within" uses |error| < limit, as the page does.

| Set | Model | n | Mean \|error\| | Signed mean | <10% | <5% |
|---|---|---|---|---|---|---|
| All published | RASAero, published | 36 | 6.24% | +3.47% | 80.6% | 41.7% |
| Modelled (overlap + new) | RASAero, published | 31 | 6.06% | +2.84% | 80.6% | 45.2% |
| | **ORP** | 31 | **6.03%** | **+0.34%** | **83.9%** | **51.6%** |
| | ORP, geometric apogee for every record | 31 | 6.12% | +3.99% | 77.4% | 61.3% |
| Overlap (SimVReal corpus) | RASAero, published | 24 | 5.51% | +2.61% | 87.5% | 50.0% |
| | RASAero II, CDX1-embedded | 24 | 5.55% | +2.05% | 95.8% | 50.0% |
| | **ORP** | 24 | **5.45%** | **−0.70%** | **87.5%** | **50.0%** |
| | ORP, geometric for every record | 24 | 5.41% | +3.36% | 83.3% | 62.5% |
| New only | RASAero, published | 7 | 7.93% | +3.62% | 57.1% | 28.6% |
| | **ORP** | 7 | **8.01%** | **+3.92%** | **71.4%** | **57.1%** |
| | ORP, geometric for every record | 7 | 8.55% | +6.14% | 57.1% | 57.1% |
| New, single-stage (no MESOS) | RASAero, published | 6 | 9.05% | +4.43% | 50.0% | 16.7% |
| | ORP | 6 | 9.01% | +4.89% | 66.7% | 50.0% |
| Skipped | RASAero, published | 5 | 7.36% | +7.36% | 80.0% | 20.0% |

Head-to-head on the 31 modelled flights:

| Measure | ORP | RASAero |
|---|---|---|
| Flights with the smaller \|error\| | 14 | 17 |
| Median \|error\| | 4.76% | 6.01% |
| RMS error | 7.71% | 7.15% |

ORP's mean |error| minus RASAero's is −0.03 points (s.e. 1.01, bootstrap 95% [−2.01, +1.88]).
For the 7 new flights alone it is +0.07 points, with a bootstrap 95% interval of [−5.2, +5.0].
Seven flights cannot separate the two tools.

**Barometric records.** RASAero compares its geometric apogee directly with a barometric reading.
ORP's corpus method converts its apogee to what the altimeter would read. Both conventions are
shown above.

- The conversion mostly removes ORP's signed bias: +3.99% becomes +0.34%.
- It costs some flights within ±5%: 61.3% becomes 51.6%.
- Mean |error| is about the same either way: 6.12% against 6.03%.

Neither convention makes ORP clearly better or worse than RASAero.

## Per-flight

| # | Flight | Set | Record | Real ft | RASAero err | ORP err | ORP ft |
|---|---|---|---|---|---|---|---|
| 1 | MESOS 293K | new | GPS | 293488 | −1.26% | −1.95% | 287752 |
| 2 | ThreeCarbYen 2018 | skip | GPS | 175000 | +5.72% | — | — |
| 3 | AeroPac 104K | overlap | GPS | 104659 | +8.72% | +3.63% | 108463 |
| 4 | Qu8k | overlap | Accel | 121478 | −4.30% | **+10.53%** | 134272 |
| 5 | Our Project R | skip | Video | 94000 | +8.94% | — | — |
| 6 | Proteus 6 | overlap | Accel | 85067 | +2.04% | +3.26% | 87839 |
| 7 | Proteus 6.5 | skip | GPS+Accel | 72233 | +6.10% | — | — |
| 8 | Don't Debate This | overlap | Baro | 56573 | +10.14% | +1.49% | 57415 |
| 9 | A-601 | overlap | GPS | 42771 | −3.94% | **+13.06%** | 48358 |
| 10 | Full Metal Jacket, BALLS 005 | overlap | Optical | 37981 | +2.21% | +4.42% | 39662 |
| 11 | Full Metal Jacket, Black Rock-6 | overlap | Optical | 30038 | +8.68% | +6.50% | 31991 |
| 12 | Kline-Rogers L500 | overlap | Optical | 24771 | +6.92% | −1.92% | 24296 |
| 13 | Violent Agreement SS Sustainer | skip | Baro | 22874 | +11.93% | — | — |
| 14 | Violent Agreement | skip | Baro | 18495 | +4.11% | — | — |
| 15 | Laser/LOC-2.1, Brown | new | Optical | 15818 | −6.01% | −0.71% | 15705 |
| 16 | Laser/LOC-2.1, Barber | new | Optical | 13219 | +10.57% | **+15.83%** | 15312 |
| 17 | Torrent | overlap | Baro | 12807 | +8.16% | −6.13% | 12022 |
| 18 | Rabia | overlap | Baro | 12745 | +0.25% | −5.39% | 12059 |
| 19 | Hubbub | new | Baro | 10750 | +1.24% | −9.12% | 9770 |
| 20 | Rabia, Short Fin Can | overlap | Baro | 10584 | −1.97% | −8.99% | 9633 |
| 21 | Blister | overlap | Baro | 9026 | −7.52% | **−11.37%** | 8000 |
| 22 | Raven | overlap | Baro | 8815 | +5.37% | +7.74% | 9497 |
| 23 | EZI-65 J125 | new | Optical | 8068 | −7.83% | −2.53% | 7864 |
| 24 | Ion Drive | overlap | Baro | 8027 | +7.66% | −8.86% | 7315 |
| 25 | Cancer Descending | overlap | Baro | 6188 | +2.26% | −6.27% | 5800 |
| 26 | Byrum | overlap | Baro | 5732 | −7.89% | +0.38% | 5754 |
| 27 | EZI-65 J100 | new | Optical | 5671 | +14.12% | **+22.17%** | 6928 |
| 28 | Caliber Isp 05, Columbia | overlap | Baro | 5085 | −4.78% | −7.10% | 4724 |
| 29 | Caliber Isp 05, Discovery | overlap | Baro | 4930 | −2.01% | −4.76% | 4695 |
| 30 | McGarvey | new | Baro | 4246 | +14.51% | +3.72% | 4404 |
| 31 | EZI-65 J450ST | overlap | Baro | 3965 | +6.28% | +4.74% | 4153 |
| 32 | Caliber Isp 04, Team 3 | overlap | Baro | 3964 | −2.35% | −6.84% | 3693 |
| 33 | Gibb | overlap | Baro | 3913 | +10.15% | −3.88% | 3761 |
| 34 | Caliber Isp 04, Team 1 | overlap | Baro | 3837 | +2.76% | −2.10% | 3756 |
| 35 | Caliber Isp 04, Team 2 | overlap | Baro | 3710 | +4.34% | −0.25% | 3701 |
| 36 | Thunder & Lightning | overlap | Baro | 3577 | +11.52% | +1.30% | 3623 |

For a Baro record the ORP column is the altimeter-equivalent reading. The geometric apogee is in
the results CSV.

## Outliers and input diagnosis

`testInputSensitivities` is tagged `diagnostic`. None of its numbers enter the headline.

**EZI-65 J100 (#27): ORP +22.2%, RASAero +14.1%.**

- Both tools overpredict a 1980s optical track by a wide margin.
- The ALX1 gives a launch weight of 4.9 lb, or 3.14 lb without the motor. The same airframe
  design on the J125 flight (#23) is 7.5 lb with a motor of near-zero mass.
- The file gives no CG. ORP's computed margin is a low 1.28 cal.
- The low or inconsistent airframe mass is the likely input problem. It cannot be checked from
  published data.

**Laser/LOC-2.1 pair (#15, #16).** The two flights fly the same kit on the same motor, at 4.5 and
5.0 lb. Their optical-track apogees are 15818 and 13219 ft, which differ by 18%. Neither tool can
fit both: ORP gives −0.7% and +15.8%, RASAero −6.0% and +10.6%. The spread is
measurement-dominated.

**The J125 (Hist) motor, used by #15, #16 and #23.** Its entry in rasp.eng (and ORP's motor DB
row 1191) gives 1.644 g propellant and 2.425 g total, almost certainly a units slip. The ALX1
files show the original RASAero used the same masses: empty weight is total weight minus 0.005 lb.
So both tools flew these rockets without burning off their propellant, and the inputs are
like-for-like.

Substituting the TMT-certified AeroTech J125 masses (633.9 g / 1288 g):

| Flight | Error |
|---|---|
| Laser/LOC, Brown | −5.7% |
| Laser/LOC, Barber | +12.4% |
| EZI-65 J125 | −0.4% |

With the heavier motor at the tail, ORP's computed CG moves aft, and the Laser/LOC static margin
drops to 0.3–0.6 cal (the ALX1 gives no CG). The direction of this correction is therefore not
even clear without a published CG.

**ALX1 launch lugs (#15, #16, #23, #27).** The ALX1 format gives a lug diameter but no length.
Like RASAero II, ORP's importer makes no lug from a zero length. Two assumed 4-inch lugs would
lower these four apogees by 1.5–2.9%.

**Ray Kinsel's fin-can rockets: Torrent, Rabia, Rabia SFC, Blister, Hubbub.** ORP underpredicts
every one, by 5.4–11.4%. RASAero's errors on them run from −7.5% to +8.2%. These five are the only
files that enter a barometric pressure, and five of the six that enter wind (8–14 mph; Don't Debate
This has 5 mph).

- The importer already reads the pressure as the sea-level-reduced value the RASAero II manual
  defines. That is the only physical reading: 29.92 inHg cannot be the station pressure at
  3400 ft. These pressures change the density by under 0.5%.
- Zeroing the wind recovers only 0.3–1.3 points.
- No input checked against an independent source is in error:
  - The launch masses include the motor. ALX1 total weight minus empty weight equals the
    loaded motor mass exactly.
  - Motor total impulse and propellant mass match certification (thrustcurve.org).
  - "Smooth (Zero Roughness)" is already ORP's lowest-drag finish.
- ORP agrees with RASAero II on most of these files. On identical inputs, ORP's geometric
  apogee is within +0.3% to +3.5% of RASAero II's own CDX1 prediction on three of the four
  rockets that have a CDX1 (Rabia, Rabia SFC, Blister). Its peak velocity is within 1.1% on
  all four. RASAero II itself is −4.3%, −3.4% and −8.0% against those three records.
- Torrent is the exception, at 8.2% below RASAero II with the same peak velocity. Of that gap,
  3.3 points depend on the drag of its 0.05 in fin-can shoulder: a 0.75 in shoulder raises the
  apogee by 3.3%.
- Most of the gap to the records is the barometric comparison itself. Scoring each record as a
  raw standard-atmosphere altimeter reading on an 80–85 °F day lowers ORP's compared apogee by
  4.4–5.9 points (mean 5.0).
  - Scored on geometric apogee, ORP is −1.0% to −6.9% on the five (mean −3.2%).
  - RASAero's published errors compare its geometric apogee with the reading directly. For
    Rabia, the published value is the original-RASAero ALX1 prediction.
- Whether the conversion applies cannot be checked. No source names the altimeter, or says
  whether the readings were temperature-corrected. NAR altitude contests, for example, require
  scaling the reading by (273.15 + T)/288.15.
  - Altimeters on the same flight disagree by 5–7% in three of the corpus's four
    dual-altimeter flights: A-601, Ion Drive and Cancer Descending.
  - A standard-day temperature would raise the compared apogees by only 2.0–3.4%.
- The cause is unresolved. Three things would settle it: the altimeter model and its raw
  pressure trace, the launch time and on-site temperature, and the launch site, which would
  give an upper-air sounding for 2–3 May and 13–14 June 2008.
  `KinselFlightsDiagnosticTest` (tag `diagnostic`) prints each candidate's effect.
- A-601, also Kinsel's and also with a fin can, goes the other way: +13.1%. It is GPS-measured
  with no pressure or wind entered. Its excess is in the supersonic boost (peak velocity 15%
  above RASAero II's), so it says nothing about these five.

**Qu8k (+10.5%) and A-601 (+13.1%).** These are the known corpus outliers, unchanged here.
RASAero's published errors on them are −4.3% and −3.9%.

**Postflight-adjusted inputs.** For MESOS (#1) and AeroPac (#3), RASAero's prediction is a
postflight simulation:

- For MESOS, the sustainer ignition delay and the launch angle were adjusted to the flight.
- For AeroPac, the launch angle was adjusted to match the downrange distance.

ORP flies the same CDX1 files with those adjusted settings. So these two are not fully
independent of the measured flight for either tool.

## Reproduce

```bash
./gradlew :core:test --tests 'info.openrocket.core.aerodynamics.RASAeroPublishedComparisonTest' -Pslow -Pverbose
# sensitivities: add -Pdiagnostics
```

The class skips when the metadata CSV or the validation corpus (`simvreal/`) is absent. The
ALX1, CDX1 and .eng inputs are the third-party files of that corpus, which is not redistributed
with this repository; point `ORP_VALIDATION_DATA` at a copy to run the class (see README.md,
"Validation data"). No third-party file is part of this report.
