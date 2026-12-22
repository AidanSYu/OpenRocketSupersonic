# Supersonic & Hypersonic Aerodynamic Modeling in OpenRocket Plus

This is the technical reference for the aerodynamic and flight models that OpenRocket Plus (ORP) adds to OpenRocket: what each model is, where it comes from, how it was checked against external data, and where it is known to fall short. Numbers in this document were measured on the build described under [Current status](#current-status-2026-12-21) unless a passage says otherwise.

**Contents:** [Current status](#current-status-2026-12-21) · [Validation summary](#validation-summary) · [Model switches](#model-switches) · [Scope and architecture](#scope-and-architecture) · [Model details](#model-details) · [Intentional subsonic differences from upstream](#intentional-subsonic-differences-from-upstream) · [Mach regime transitions](#mach-regime-transitions) · [Model validity ranges](#model-validity-ranges) · [Calibrated and corpus-sized constants](#calibrated-and-corpus-sized-constants) · [Corpus results](#corpus-results) · [Known limitations](#known-limitations) · [Future work](#future-work) · [Key source files](#key-source-files)

---

## Current status (2026-12-21)

### What the build does

OpenRocket Plus keeps OpenRocket's subsonic Barrowman calculator and adds physics-based models for transonic, supersonic and hypersonic flight, tabulated to Mach 10:

- **Drag:** compressible skin friction (Van Driest II) on the transient skin temperature; nose and boattail wave drag from tables of Euler (CFD) solutions; Taylor-Maccoll and second-order shock-expansion wave drag of shoulders and flares; linearized interference of the forebody on a boattail; fin thickness wave drag by the supersonic area rule, with a transonic-similarity drag rise and nonlinear leading-edge terms; planar fin trailing-edge base drag; turbulent base pressure fitted to NACA wind-tunnel points, with a near-wake closure model behind boattails, and laminar base drag, bounded by the vacuum value; boundary-layer-immersed step and rail-button drag; power-on base drag.
- **Stability:** a supersonic shock-expansion pre-pass that gives the local Mach number along the body; finite-panel supersonic fin lift (linear theory with tip relief) with Busemann second- and third-order terms; NACA Report 1307 fin-body interference; supersonic nose-cylinder lift; Jorgensen viscous crossflow.
- **Dynamics:** linear pitch and yaw damping about the CG (supersonic linear theory of the fins, with the transonic lift lag, and the slender-body apparent mass of the body tubes above M 1.1), roll damping, gyroscopic coupling, a Magnus heuristic and a forebody vortex side force.
- **Simulation:** pressure thrust with the nozzle exit area, a skin-temperature model, and RASAero II `.CDX1` import of the launch-site atmosphere and of edge geometry (bevels, leading-edge radius, nose tip radius, protuberances).

Subsonic static stability matches upstream OpenRocket except where upstream has a defect (the tube-fin CP from M 0.5); subsonic drag differs on purpose in the terms listed under [Intentional subsonic differences from upstream](#intentional-subsonic-differences-from-upstream).

### Headline validation

- **24 high-power flights (SimVReal):** mean absolute apogee error **5.29%** (RASAero II on the same files: 5.55%); **87.5%** of flights within ±10% and **58.3%** within ±5%; signed mean +1.2%. The difference from RASAero II is much smaller than the uncertainty of either figure (95% CI of the MAE 3.5-7.4%). **No constant of the model is fitted to these flights** (since 2026-11; see [Cross-validation](#cross-validation-of-the-corpus-sized-constants)). Model-structure switches between physically motivated variants were compared on them, so the corpus is out of sample for constants but not for model selection.
  - *How it is measured.* Each flight is imported from its RASAero II `.CDX1` file and flown in the launch-site atmosphere the file defines (the file's temperature and the standard-day station pressure at the site elevation, as RASAero II does). The 16 barometric records are compared as the reading of a standard-atmosphere altimeter, not as geometric heights; the 8 supersonic records (GPS, optical, accelerometer) are compared as geometric apogees. See [How the corpus is scored](#how-the-corpus-is-scored).
  - Earlier figures (5.45%, and lower ones before that) are not comparable: 5.45% used base-drag and friction constants sized on these flights (in-sample), and the figures below 5% were measured in a test atmosphere 8-14% too dense with barometric records scored as geometric heights.
- **RASAero II's published accuracy table** (31 flights that can be modelled from published files): mean |error| **6.23%** against RASAero II's published 6.06%; on the **7 flights outside the corpus** 9.46% against 7.93% (9.00% before the 2026-12 drag changes).
- **MESOS 293K** (two-stage, M 4.2, 293,488 ft): -7.0% (RASAero II -1.3%; ORP -3.2% before the 2026-12 drag changes).
- **Sounding rockets:** the 12 scored historical solid-motor flights (Nike-Apache, Nike-Deacon, Nike-Cajun) average **5.7%**; the 7-flight sounding set averages **14.0%**, including the two blunt-nose Arcas flights (nose not dimensioned in the source).
- **Wind-tunnel, range and flight component data:** see the generated [Validation summary](#validation-summary). Each row there says whether the data are independent of the model, were used to choose between variants, are the published source of the method implemented, or have a constant fitted to them.

### What is not yet good

- **Supersonic flights still fly a little high:** +3.7% on average (95% CI -0.6 to +9.4%; +7.8% before the 2026-12 drag changes); +1.2% without A-601 Kinsel (+21%), whose experimental motor is known only from the flyer's stylised test-stand curve.
- **Some flights got worse in 2026-12:** MESOS (-3.2 → -7.0%), HEROS 3 (-17.1 → -19.1%), Nike-Deacon no. 1 and 2, and the 7 published flights outside the corpus. The old base-drag law was too low near M 2 and too high above M 4; the new one follows the wind-tunnel points at both ends, and errors it used to offset now show.
- **The 9 development flights fly high** (+6.6%: Kinsel +21%, Raven +16.5%, EZI-65 +11.1%) while the 15 flights added later are close to unbiased (3.93%, mean -2.0%).
- **Finned models are low on drag near M 1.1-1.5:** Basic Finner -11/-7% at M 1.08/1.29, Arcas -12% at M 1.5, RM-10 fore drag -7 to -12% at M 1.1-1.3. The old nose curves, too high there, hid it. Euler solutions of the Arcas fins give less wave drag than the model charges, so the deficit is not thickness wave drag of the fins; its cause is open.
- **Transonic pitch damping** is high near M 1.05-1.3 against the Basic Finner range data (+38..+87%; 10-30% above planar-pitching CFD, which is itself well above the range data there). The model targets the planar derivative; the free-flight data there include coning-motion effects. Apogee moves by under 0.2% if the damping is cut to the range level.
- **Blunt-nose Arcas and HEROS 3** remain far off; both have undocumented inputs.

Details are under [Known limitations](#known-limitations).

---

## Validation summary

The table is generated from the test run: every validation test records its comparison points (`ValidationLedger`), and `scripts/validation_table.py` computes each row's statistics with one set of definitions (error = (ORP - reference) / |reference|; bias is the signed mean). CI fails if this block differs from the committed points. Definitions, row notes and the regeneration commands are in [docs/validation/README.md](docs/validation/README.md).

Two columns say how much a row proves. **Evidence:** an aggregate or per-point gate bounds the error; a *range check* (tolerance 50% or more, or a bound) shows only the right magnitude and is not evidence of accuracy. **Data independence:** *in-sample* rows have a constant fitted to their data and show only the quality of the fit; *method's own source data* rows check the implementation of a published method against the data published with it; only *independent* rows test the physics.

<!-- validation-table:begin (generated by scripts/validation_table.py; do not edit) -->

| Dataset | Quantity | Source | n | ORP mean \|error\| (bias, worst) | Gate | Evidence | Data independence | Test class |
|---|---|---|---:|---|---|---|---|---|
| **Flight** | | | | | | | | |
| SimVReal, 24 HPR flights | Apogee | Flight records; RASAero II .CDX1 inputs | 24 | 5.3% (bias +1.2%, worst +21.0%); 87.5% within 10%, 58.3% within 5% | MAE <= 6.25%, >= 83% within 10%, >= 50% within 5% | Aggregate gate | Out of sample for constants; model choices screened on it | `SimVRealBenchmarkTest` |
| SimVReal, 24 HPR flights | Apogee (RASAero II on the same files) | RASAero II predictions stored in the .CDX1 files | 24 | 5.6% (bias +2.1%, worst +11.5%); 95.8% within 10%, 50.0% within 5% | - | Reference tool | - | `SimVRealBenchmarkTest` |
| MESOS 293K (two-stage) | Apogee | Flight record | 1 | 7.0% (bias -7.0%, worst -7.0%) | apogee > 240,000 ft; peak velocity within 5% | Range check | Independent | `SimVRealBenchmarkTest` |
| Sounding set (7 flights) | Apogee | DTIC AD-235341, Kobald 2018, DTIC AD0733141, NASA TM X-55700 | 7 | 14.0% (bias +3.3%, worst +29.3%) | each <= 25% (blunt Arcas <= 60%), mean <= 18% | Aggregate gate | Independent model; inputs audited after scoring | `SoundingRocketCorpusV2Test` |
| Historical solids (12 scored) | Apogee | NASA X-721-67-103, NACA TN 3739, NACA RM L57D26 | 12 | 5.7% (bias +3.4%, worst +14.8%); 91.7% within 10%, 41.7% within 5% | each <= 20%, mean <= 7.5% | Aggregate gate | Independent model; inputs audited after scoring | `SoundingRocketCorpusV2Test` |
| **Drag** | | | | | | | | |
| Basic Finner (ADA636861) | Zero-yaw drag CX0, M 1.08-4.30 | Free-flight range data | 8 | 4.6% (bias -0.1%, worst -10.9%) | MAPE <= 9% | Aggregate gate | In-sample (a constant is fitted to it) | `BasicFinnerDragBenchmarkTest` |
| RM-10 | Fore drag, M 0.95-3.0 | NACA TN 3320 (free flight) | 16 | 6.1% (bias -0.6%, worst -16.6%) | MAPE <= 10% | Aggregate gate | Independent | `NacaRm10FinnedBodyDragBenchmarkTest` |
| RM-10 | Fin fore-drag increment | NACA Report 1160 Figs. 6 and 8 | 4 | 7.0% (bias -7.0%, worst -11.2%) | each within 12% | Per-point gate | Independent | `NacaReport1160Rm10ComponentDragTest` |
| RM-10 | Body friction drag | NACA Report 1160 Fig. 6 | 4 | 8.0% (bias -8.0%, worst -8.7%) | each within 12% | Per-point gate | Independent | `NacaReport1160Rm10ComponentDragTest` |
| RM-10 | Body forebody pressure drag | NACA Report 1160 Fig. 6 | 4 | 1.8% (bias -1.8%, worst -2.7%) | each within 12% | Per-point gate | Independent | `NacaReport1160Rm10ComponentDragTest` |
| RM-10 | Body base drag | NACA Report 1160 Fig. 6 | 4 | 8.4% (bias -8.4%, worst -19.1%) | each within 20% | Per-point gate | Partly in-sample | `NacaReport1160Rm10ComponentDragTest` |
| Conical boattails | Base pressure, M 1.91-3.24 | NACA RM L53C02 Figs. 23-25 | 14 | 10.6% (bias +4.8%, worst +27.8%) | mean < 20% | Aggregate gate | Partly in-sample | `BoattailBasePressureTest` |
| Arcas | Axial force C_A, M 1.5-4.63 | NASA TN D-4014 Fig. 5(b) | 6 | 9.5% (bias +2.9%, worst +15.5%) | mean < 12%, each within 17% | Aggregate gate | Independent | `ArcasTnD4014AxialForceTest` |
| Delta wings, 8% double wedge | Thickness wave drag | NACA Report 1238 (Love) | 33 | 5.8% (bias +2.5%, worst +27.9%) | mean < 8% | Aggregate gate | Method's own source data | `EdgeSonicAttachmentBandTest` |
| Delta wings, 6% | Thickness wave drag | NACA RM L55D13 (Henderson) | 21 | 6.0% (bias -2.2%, worst +18.2%) | mean < 8% | Aggregate gate | Partly in-sample | `EdgeSonicAttachmentBandTest` |
| 60 deg delta wings, free flight | Wing drag, M 1.2-1.6 | NACA TN 3650 (Welsh) | 20 | 19.8% (bias -7.5%, worst +52.6%) | 3% wing within 0.0035; 6% wings within 25% (Mach-averaged) | Per-point gate | Independent | `NacaTn3650FinWaveDragTest` |
| Conical afterbodies | Wave drag | DATCOM Fig. 4.2.3.1-28 | 8 | 2.7% (bias +2.7%, worst +4.3%) | each within 6% (or 0.05) | Per-point gate | Method's own source data | `AfterbodyWaveDragTest` |
| Parabolic afterbodies | Wave drag | DATCOM Fig. 4.2.3.1-27 | 3 | 16.5% (bias -16.5%, worst -19.0%) | each within 20% | Per-point gate | Method's own source data | `AfterbodyWaveDragTest` |
| Steep conical boattails | Wave drag | DATCOM Fig. 4.2.3.1-65 | 16 | 2.6% (bias -1.9%, worst -5.7%) | each within 10% | Per-point gate | Independent | `AfterbodyWaveDragTest` |
| Planar bases | Base pressure | NACA Report 1109 Fig. 8 | 9 | 1.9% (bias -1.2%, worst -3.6%) | each within 5% | Per-point gate | Method's own source data | `TwoDimensionalBaseDragTest` |
| Planar bases | Base pressure (flight) | NACA TN 3548 Fig. 6 | 4 | 1.9% (bias -1.9%, worst -2.6%) | each within 5% | Per-point gate | Method's own source data | `TwoDimensionalBaseDragTest` |
| Planar bases | Base pressure | NACA RM L53C02 Fig. 5 (compilation) | 8 | 2.8% (bias -2.4%, worst -5.4%) | each within 8% | Per-point gate | Independent | `TwoDimensionalBaseDragTest` |
| Body base (turbulent) | Base pressure, M 2.73-4.48 | NACA TN 3393 | 4 | 3.5% (bias -3.5%, worst -8.6%) | each within 15-30% | Per-point gate | Independent | `BaseDragModelTest` |
| Body base (laminar) | Base pressure, M 2.73-4.48 | NACA TN 3393 | 4 | 4.4% (bias +0.7%, worst +9.1%) | MAPE < 10% | Aggregate gate | In-sample (a constant is fitted to it) | `ChapmanLaminarBaseDragTest` |
| Finless body base | Base drag, M 0.95-1.30 | Hart NACA RM L52E06 | 9 | 5.1% (bias -3.0%, worst +9.3%) | MAPE <= 12% | Aggregate gate | In-sample (a constant is fitted to it) | `BaseDragModelTest` |
| Finless body base (switch off) | Base drag, forebody-viscous law | Hart NACA RM L52E06 Fig. 8 (configuration A) | 11 | 2.9% (bias +2.2%, worst +17.9%) | mean < 6% | Aggregate gate | In-sample (a constant is fitted to it) | `BaseDragForebodyViscousTest` |
| Finned body base (switch off) | Base drag, forebody-viscous law | Hart NACA RM L52E06 Fig. 8 (configuration C) | 8 | 8.5% (bias +6.0%, worst +21.0%) | mean < 12% | Aggregate gate | Independent | `BaseDragForebodyViscousTest` |
| Cold-wall skin friction | C_F / C_Fi | NACA TN 3391 Table II | 5 | 4.7% (bias +3.5%, worst +8.3%) | each within 10% | Per-point gate | Independent | `SkinFrictionWallTemperatureTest` |
| Nose shapes (5) | Foredrag, M 1.24-3.67 | NACA RM A52H28 | 25 | 0.0051 (bias +0.00191, worst +0.0183) | mean \|error\| <= 0.010 in C_D (each within 25-65%) | Aggregate gate | Independent | `NacaRmA52H28BenchmarkTest` |
| AGARD-B | Drag, M 0.2-1.0 | AEDC-TR-70-100 | 6 | 21.5% (bias +14.0%, worst +36.3%) | each within 50-60% | Range check | Independent | `AgardBDragBenchmarkTest` |
| Sharp cones, M 6.5-17.2 | Total drag | DTIC AD0487365 (Grabow 1965) | 11 | 14.7% (bias -5.6%, worst -32.8%) | MAPE < 20% (each within 50%) | Aggregate gate | Independent | `HypersonicConeDragBenchmarkTest` |
| Apache coast | Cd, M 2-3 | NASA X-721-66-568 Case 1 (handbook) | 3 | 5.2% (bias +1.0%, worst +8.9%) | each within 15% | Per-point gate | Independent | `NikeApacheCoastCdDiagnosticTest` |
| **Static stability** | | | | | | | | |
| Basic Finner | CNa, ADA636861 Table IX, at the range yaw | Free-flight range data | 8 | 3.6% (bias -2.4%, worst -8.0%) | MAPE <= 6%, each <= 9% above M 1.5 | Aggregate gate | Independent | `StaticMarginValidationTest` |
| Basic Finner | CNa, transonic single shots M 1.06-1.38 | Free-flight range data | 6 | 6.8% (bias +2.8%, worst +13.2%) | each within 15% | Per-point gate | Partly in-sample | `StaticMarginValidationTest` |
| Rectangular wings (13) | Transonic CL_alpha, M 0.6-1.1 | NACA Report 1253 Fig. 4 | 141 | 7.9% (bias -4.6%, worst -22.1%) | MAE <= 8.5%, worst <= 25% | Aggregate gate | In-sample (a constant is fitted to it) | `TransonicFinLiftReport1253Test` |
| Arcas | CNa, M 1.8-4.63 | NASA TN D-4014 Figs. 5b and 7 | 5 | 5.0% (bias +4.9%, worst +9.5%) | MAPE <= 15% | Aggregate gate | Independent | `StaticMarginValidationTest` |
| Arcas | xCP, M 1.8-4.63 (% of length) | NASA TN D-4014 Fig. 7 | 5 | 0.658 (bias +0.557, worst +2.05) | mean \|error\| <= 3% of length | Aggregate gate | Independent | `StaticMarginValidationTest` |
| NASA TM X-653 delta fins | Fin CNa increment, M 4.06 and 5.82 | NASA TM X-653 Figs. 11a and 3a | 2 | 14.2% (bias +14.2%, worst +17.4%) | each within 20% (reading uncertainty 16-20%) | Per-point gate | Independent | `NasaTmX653K1FloorTest` |
| Cone-cylinders (57) | Body CNa | DATCOM Table 4.2.1.1-B | 57 | 4.9% (bias +0.8%, worst +17.9%) | MAPE <= 5.5% | Aggregate gate | Method's own source data | `SupersonicBodyLiftValidationTest` |
| Wing-body combinations (7) | Combination lift | NACA Report 1307 Table II | 7 | 5.1% (bias -2.2%, worst -11.3%) | MAE <= 6% | Aggregate gate | Method's own source data | `NoAfterbodyCarryOverTest` |
| **Dynamic stability** | | | | | | | | |
| Basic Finner | Cmq + Cm_alpha-dot (47 shots) | Range data, ADA636861 Tables VII-IX | 47 | 20.1% (bias -12.7%, worst -86.1%) | per-shot MAPE <= 21% (Table IX groups <= 17.5%) | Aggregate gate | Independent | `BasicFinnerPitchDampingReferencesTest` |
| Basic Finner (ANF) | Cmq + Cm_alpha-dot | Planar-pitching CFD (ARL-TR-6725) | 13 | 9.1% (bias -8.2%, worst -30.1%) | MAPE <= 10%, <= 12% at M >= 1.1 | Aggregate gate | Independent | `BasicFinnerPitchDampingReferencesTest` |
| ANF | Cmq + Cm_alpha-dot, M >= 1.1 | Planar-pitching CFD (ARL-TR-6725) | 9 | 11.2% (bias -11.2%, worst -30.1%) | MAPE <= 14% | Aggregate gate | Independent | `BhagwandinSahuCmqComparatorTest` |
| AFF | Cmq + Cm_alpha-dot, M >= 1.1 | Planar-pitching CFD (ARL-TR-6725) | 6 | 12.0% (bias -9.6%, worst -19.5%) | MAPE <= 14% | Aggregate gate | Independent | `BhagwandinSahuCmqComparatorTest` |
| Basic Finner | Cm_alpha-dot, transonic lift lag | Forced-oscillation CFD (Sznajder 2025 Fig. 6) | 2 | 21.8% (bias -21.8%, worst -26.6%) | each within 30%; sign at M >= 2 | Per-point gate | Independent | `SznajderCmAlphaDotComparatorTest` |
| 10 deg cone | Cmq, M 1.5-5 | Tobak & Wehrend NACA TN 3788 (linear theory) | 7 | 13.7% (bias +0.4%, worst +28.8%) | each within 35% | Per-point gate | Theory, not data | `TobakCmqBenchmarkTest` |
| **Verification** | | | | | | | | |
| Atmosphere | Speed of sound to 80 km | US Standard Atmosphere 1976 | 20 | 0.001% (bias +0.001%, worst +0.003%) | each within 0.5% | Per-point gate | Verification (standard table) | `AtmosphericConditionsUpgradeTest` |
| Atmosphere | Dynamic viscosity, 100-800 K | Incropera Table A.4 | 12 | 1.0% (bias -0.9%, worst -2.5%) | each within 3% | Per-point gate | Verification (standard table) | `AtmosphericConditionsUpgradeTest` |

Rows by data independence and kind of check (the reference-tool row excluded):

| Data independence | Aggregate gate | Per-point gate | Range check |
|---|---:|---:|---:|
| Independent | 12 | 11 | 2 |
| Out of sample for constants; model choices screened on it | 1 | 0 | 0 |
| Independent model; inputs audited after scoring | 2 | 0 | 0 |
| Partly in-sample | 2 | 2 | 0 |
| Method's own source data | 3 | 4 | 0 |
| In-sample (a constant is fitted to it) | 5 | 0 | 0 |
| Theory, not data | 0 | 1 | 0 |
| Verification (standard table) | 0 | 2 | 0 |

<!-- validation-table:end -->

**Checks without external data (numerical verification):** shock-geometry surface Mach against Taylor-Maccoll and Prandtl-Meyer (`ShockGeometryLocalFlowValidationTest`); Cmq accumulation against an independent strip-theory sum (`DynamicStabilityBenchmarkTest`); Mach continuity of drag, CNa, CP and Cmq (`DragMachContinuityTest`, `FinCNaMachContinuityTest`, `ShockGeometryContinuityTest`, `AfterbodyWaveDragBoundsTest`, and `CampaignFoundRegressionTest`, which pins every defect found by a random-geometry fuzz campaign); subsonic parity with upstream (`SubsonicUpstreamParityTest`); bit-identical corpus outputs (`SimulationGoldenOutputTest`).

**Heuristics with no external validation:** the Magnus side force (order of magnitude and sign; Platou, BRL 1193, gives the body fraction range), the forebody vortex side force (Paul & Wedemeyer ratio), Cm_alpha-dot = 0.4 Cmq up to M 0.8, and every entry in [Calibrated and corpus-sized constants](#calibrated-and-corpus-sized-constants).

---

## Model switches

Model choices that have a physically motivated alternative are switches in `AblationConfig`, each with a `DEFAULT_*` constant. Any switch away from its default raises the warning `ABLATION_ACTIVE` on every evaluation, so a non-default setting cannot silently change user results. "Corpus effect" is the SimVReal MAE before → after the switch was set to its current default (or, for switches that are off, what turning it on did), measured when it was introduced on the model of that day; effects are not additive.

**On: production physics**

| Switch | Default | What it does | Evidence | Corpus effect |
|---|---|---|---|---|
| `rasaeroLaunchSiteAtmosphere` | ON | `.CDX1` imports fly the file temperature at the standard-day station pressure of the site (Section 1) | RASAero II Users Manual, "Launch Site Inputs" | Removed an 8-14% density error; part of the scoring change |
| `finFrictionAtMacReynolds` | ON | Fin Cf and roughness cut-off at the fin's own chord | Raymer 12.5.3; DATCOM 4.1.5.1; Barrowman 1967 | Part of the same change |
| `skinTemperatureFriction` | ON | Van Driest II at the transient wall temperature (Section 6b) | NACA TN 3391; RM L54G14 | 6.25 → 5.67% |
| `railButtonBoundaryLayerImmersion` | ON | Button face drag integrated over the 1/7-power boundary layer | Hoerner p. 5-6 Eq. 9, p. 20-14 | Measured in the old atmosphere |
| `twoDimensionalFinBaseDrag` | ON | Blunt fin trailing edges as planar bases (Section 7j) | Report 1109; TN 3548; RM A51J25; Hoerner Eq. 3-39 | 6.25 → 6.22%; Basic Finner drag 14.3 → 7.6% |
| `transonicFinWaveDrag` | ON | Fin wave-drag rise by transonic similarity (Section 7f) | DATCOM 4.1.5.1-B; TN 3650; TN 3320 | 5.49 → 5.47% (with the next row) |
| `afterbodyWaveDrag` | ON | Wave drag of attached boattails (Section 4g) | DATCOM 4.2.3.1; Report 1160 | Corpus boattails unaffected |
| `exponentialBasePressure` | ON | Cylinder base pressure above M 1.5 fitted to measured points instead of Devan-Ashwood (Section 5a) | RM L53C02 Fig. 21 (19.7 → 5.1%, in-sample); held-out TN 3393 16.4 → 3.5% | 5.92 → 5.29% (these four rows together) |
| `boattailWakeClosure` | ON | Base pressure behind a boattail above M 1.5 from the closure angle of the near wake (Section 5d) | RM L53C02 Figs. 23-26 | As above |
| `eulerNoseDrag` | ON | Nose drag above M 0.8 from Euler solutions (Section 4a) | RM A52H28 9.6 → 4.9%; RM-10 body pressure | As above |
| `eulerBoattailDrag` | ON | Boattail wave drag from Euler solutions; attached up to 15 deg (Section 4g) | DATCOM Fig. 4.2.3.1-65 14.1 → 2.6%; 48 held-out Euler solutions 32 → 7% | As above |
| `finWaveDragAreaRule` | ON | Fin thickness wave drag by the supersonic area rule (Section 7b) | C.P. 313; RM L55D13; TN 3650 | 5.47 → 5.46% |
| `subsonicEdgeWedgeFaceDrag` | ON | Newtonian face drag of steep wedges behind a subsonic edge (Section 7d) | Report 1238; RM L55D13 | 5.46 → 5.42% |
| `finWaveDragAttachmentBand` | ON | Edge-sonic averaging up to shock attachment (Section 7c) | Report 1238 (18.7 → 5.8%) | 5.42 → 5.47% |
| `roundedFinPlateSection` | ON | ROUNDED fins carry no thickness wave drag (Section 7h) | Hoerner Fig. 16-22 | 5.47 → 5.46% |
| `planformStationMach` | ON | Fins average the body flow over their planform (Section 9b) | Whitham 1952 | No change |
| `finitePanelSupersonicLift` | ON | Finite-panel linear-theory fin lift; no transonic universal-curve override (Section 9b) | Arcas CNa 11.5 → 5.0%; DATCOM charts | No change |
| `secondOrderFinThicknessLift` | ON | Busemann thickness lift of blunt-based sections | Basic Finner CNa 11.2 → 9.0% | No change |
| `transonicFinLiftAnchor` | ON | Transonic CNa bridge ends at (M^2-1)/(t/c)^(2/3) = 2; Busemann K2/K3 weighted by shock attachment (Section 9b) | Report 1253; Basic Finner transonic shots 10.7 → 6.8% | No change (with the next row: L500 +2 ft, AeroPac -5 ft) |
| `linearTheoryPitchDamping` | ON | Supersonic linear-theory fin damping and body-tube apparent mass above M 1.1 (Section 10a) | Harmon NACA Report 925; Basic Finner range 34.3 → 20.1%; ARL-TR-6725 CFD | No change |

**Optional models (off by default): physically supported, not yet adopted**

| Switch | Default | What it does | Evidence | Corpus effect when on |
|---|---|---|---|---|
| `finLeadingEdgeCapNormalMach` | OFF | Leading-edge bound at the edge-normal Mach number (Section 7e) | Independence principle (NACA Report 863); no direct data | 5.42 → 5.53% (Kinsel +13.1 → +15.2%) |
| `airfoilNoseRadius` | OFF | AIRFOIL fins above M 0.8 get a NACA four-digit nose radius (Section 7g) | RM L9L16: -3..+11% vs 2.7-2.9x for upstream's cylinder | SimVReal unchanged; sounding gate fails (Nike-Apache 14.210 GI +8.3 → +21.0%, Nike-Cajun UM +16.8 → +48.0%) |
| `thrustCurveSeaLevelReference` | OFF | Pressure thrust referenced to 101325 Pa (Section 15) | RASAero II Users Manual p. 93 | 5.47 → 6.01% |
| `forebodyViscousBaseDrag` | OFF | Body base drag below M 1.5 from the viscous forebody drag (Section 5f) | Hart RM L52E06: 2.9%/8.5% (old model 13%/~75%) | 6.25 → 12.13% |
| `finnedBaseTrailingEdgeLaw` | OFF | Supersonic finned-base increment from the fins' trailing-edge turning (Section 5e) | Love RM L53C02 Figs. 33-34; Basic Finner 8.3% unfitted | 5.49 → 6.38% |
| `slenderBodyPressureDrag` | OFF | Former "Fix C" slender-body pressure drag | None found; sized to corpus residuals | Removed |

**Corpus-sized constants (Section 5e, 6c): off by default since 2026-11**

These were sized against the SimVReal flights, partly while the corpus flew too-dense air and scored barometric records as geometric heights. Off, the model falls back to the underlying law or published value. Their values are numeric knobs (`roundedFinnedBaseK`, `finCanSleeveBaseK`, `subsonicFinnedBaseLevel`, `roundedFinRampLevel`, `roundedFinLowSubsonicBoost`, `laminarHaircutCoefficient`) so that cross-validation can refit them. Why they are off is under [Cross-validation of the corpus-sized constants](#cross-validation-of-the-corpus-sized-constants).

| Switch | Default | What it does when on | Evidence against |
|---|---|---|---|
| `finnedBaseSubsonicAugmentation` | OFF | Finned-base augmentation below M 1.3 (Mach factor 0.30 at M 0.8) | Hart RM L52E06: fins lower the base drag at M 0.7-1.3 |
| `finnedBaseRoundedFinScale` | OFF | Rounded-fin scale 1.00 (0.70 on a sleeve) in place of 0.55 | Hart: the rounded case lowers base drag |
| `finnedBaseRoundedFinRamp` | OFF | Rounded-fin subsonic ramp (0.95) and 1.15 boost | No source |
| `finnedBaseSleeveScale` | OFF | 1.35 for 4+ fins on an expanding sleeve (sized on A-601 Kinsel) | No source (Basic Finner +55%, RM-10 +44%) |
| `finnedBaseFinCountSaturation` | OFF | Fin-count factor (1 - exp(-N/1.4)), cap 1.25, in place of N/4 | No source for either |
| `laminarRunHaircut` | OFF | Friction × (1 - 0.6 min(f_lam, 0.05)) | Niskanen 2009 Sec. 3.4.1: fully turbulent |

**Corpus-sized constants already removed:** `finnedBaseFourFinRamp` OFF (no source; contradicted by Hart's four-fin flights; 6.25 → 6.18%) and `rasaeroSmoothAsOptimumPaint` OFF (RASAero "Smooth (Zero Roughness)" imports at 0 um per the RASAero II Users Manual p. 53 Table 1; 6.25 → 6.19%).

**Sensitivity knobs** (not model choices, used by ablation tests only): `disableShockGeometry`, `disableVanDriestII`, `disableK1Floor`, `disableFinnedBaseCore`, `disableDatcomFinWaveDrag`, `cdScale`, `vd2RecoveryOverride`, `cpMaxScale`, `baseDragAOverride`, `slenderBodyDecayEndOverride`, `atmosphericDensityScale`.

---

## Scope and architecture

The original OpenRocket implementation uses subsonic Barrowman theory augmented with NASA TR-R-100 empirical tables that end around Mach 2-3.6 depending on nose shape. OpenRocket Plus replaces those limits with analytical methods tabulated to Mach 10.

**Design philosophy.** Each supersonic model enters the existing calculator architecture through a blend (smoothstep or cubic Hermite in most places; the exceptions are listed under [Mach regime transitions](#mach-regime-transitions)), so drag and normal-force coefficients have no steps in Mach that would upset the trajectory stepper. Every constant is either taken from a cited source or listed under [Calibrated and corpus-sized constants](#calibrated-and-corpus-sized-constants).

**Subsonic behaviour.** Subsonic static stability (CN, CNa, CP, Cm at M <= 0.8) matches upstream exactly, enforced by `SubsonicUpstreamParityTest`; its stability allow-list holds only the tube-fin CP from M 0.5, where upstream never computes its CP polynomial (Section 14). Subsonic drag differs on purpose in the component terms listed under [Intentional subsonic differences from upstream](#intentional-subsonic-differences-from-upstream), and several simulation-level models (power-on base drag, linear damping about the CG, the gyroscopic term, the forebody vortex side force, the atmosphere-based Reynolds number) also act at subsonic speed. Every drag-term difference is pinned row by row in `core/src/test/resources/upstream-golden/subsonic_fork_deltas.csv`.

```
BarrowmanCalculator (orchestrator; output sanitizer)
  |
  +-- ShockGeometry (per-calculator Mach-grid cache)   [supersonic pre-pass]
  |     Uses: ObliqueShockSolver, PrandtlMeyerExpansion, NormalShockRelations
  |     Output: local Mach, pressure, temperature at each axial station
  |     Second-order shock-expansion pressure recovery behind shoulders (NACA TR 1328)
  |
  +-- BarrowmanStabilityCalculator     [stability]
  |     |-- SymmetricComponentCalc     [Galejs -> Jorgensen crossflow; NoseCylinderSupersonicLift]
  |     |-- FinSetCalc                 [SupersonicFinLift (finite panel), Busemann K1/K2/K3,
  |     |                               planform-averaged local Mach, PittsNielsenKaattari interference]
  |     +-- calculateDampingMoments    [linear Cmq + Cm_alpha-dot about the CG; Magnus; vortex side force]
  |
  +-- BarrowmanDragCalculator          [drag]
        |-- Friction: Van Driest II at the wall temperature (SkinTemperatureModel), Hoerner form factor
        |-- Pressure: TR-R-100 -> Taylor-Maccoll / shock-expansion -> Modified Newtonian;
        |             AfterbodyWaveDrag (boattails)
        |-- Fins: FinThicknessWaveDrag (area rule), TransonicFinWaveDrag, leading-edge terms,
        |         TwoDimensionalBaseDrag, junction drag
        |-- Steps and protuberances: boundary-layer-immersed face drag
        |-- Base: Devan-Ashwood / Hart, Chapman laminar, BL factor, Viswanath boattail,
        |         finned-base augmentation, vacuum bound, power-on reduction
        +-- GeometryCache (per calculator, keyed on configuration + modIDs + stage mask)
```

**Key flow.**

1. `BarrowmanCalculator.getAerodynamicForces()` is called with flight conditions.
2. If M > 1, the shock geometry is taken from the calculator's `ShockGeometry.Cache`: exact solutions on a 0.002 Mach grid, linearly interpolated between nodes so the result is continuous in Mach. `getCP`, `getForceAnalysis` and `getWorstCP` use the geometry of their own conditions.
3. Fin calculators read the local Mach over their planform; flare pressure drag reads local conditions upstream of the flare.
4. Stability and drag are computed. At subsonic speeds `ShockGeometry` is an inert passthrough.

Total CD is exactly CD_friction + CD_pressure + CD_base (+ any user override). No lift-induced term CN sin(alpha) is added to CD or to the axial force; upstream does not report one either.

---

## Model details

### 1. Atmosphere (`AtmosphericConditions.java`)

| Property | Model | Valid range | Reference |
|---|---|---|---|
| Speed of sound | `a = sqrt(gamma R T)` | Ideal gas | US Standard Atmosphere 1976; max error 0.009% at 20 altitudes 0-80 km |
| Dynamic viscosity | Sutherland: `mu = mu_ref (T/T_ref)^1.5 (T_ref + S)/(T + S)` | 100-1900 K | Incropera Table A.4 (NIST/REFPROP), MAPE 0.54% for 150-500 K |
| Effective gamma | Einstein vibrational model for N2/O2 | Up to ~2500 K (no dissociation) | Anderson, *Hypersonic and High-Temperature Gas Dynamics*, Ch. 11 |

Upstream computes viscosity and speed of sound from linear fits; the Sutherland and ideal-gas forms change the Reynolds number slightly at every Mach (see the subsonic table).

**Effective gamma** accounts for vibrational excitation of N2 (theta_v = 3371 K) and O2 (theta_v = 2256 K), weighted 0.79/0.21. It is exactly 1.4 up to 300 K, the vibrational heat capacity is phased in by a C1 smoothstep between 300 and 600 K, and there is a C1-rounded floor at 1.3. Values: 1.3895 at 500 K, 1.354 at 800 K, 1.312 at 1500 K. It is used only in the Modified Newtonian Cp_max (Section 4f), for the isentropic compression behind the normal shock; shock relations, the shock-geometry march, Prandtl-Meyer and skin friction use gamma = 1.4.

**Atmospheric soundings** (`AtmosphericSounding`) interpolate pressure log-linearly and extrapolate hydrostatically (isothermal) above the top and below the bottom level.

**Launch-site atmosphere of RASAero imports** (`rasaeroLaunchSiteAtmosphere`, ON). A `.CDX1` file states the site elevation and temperature, and optionally a pressure. As RASAero II defines its launch-site inputs (Users Manual, "Launch Site Inputs"), the import flies the file's temperature at the site and the station pressure of a standard day at the site elevation; a non-zero file pressure is read as the sea-level-reduced barometric pressure (station pressure = file pressure × p_ISA(h) / p_0). Without this, the application flew pure ISA (ignoring the file temperature), and a harness that turned ISA off flew sea-level pressure at the site elevation, 8-14% too dense at 700-1200 m sites.

### 2. Compressibility factor beta (`FlightConditions.java`)

| Regime | Formula | Notes |
|---|---|---|
| Subsonic (M < 0.95) | `beta = sqrt(1 - M^2)` | Prandtl-Glauert |
| Supersonic (M > 1.05) | `beta = sqrt(M^2 - 1)` | Ackeret |
| Transonic (M 0.95-1.05) | Cubic Hermite spline | C1-continuous, positive floor |

The old implementation clamped beta at 0.25, which distorted all supersonic calculations (beta should be ~4.9 at M 5). The smooth blend through M 1 removes this and the zero crossing that caused numerical instability.

### 3. Shock relations (`aerodynamics/shocks/`)

**Normal shock** (`NormalShockRelations.java`): exact jump conditions, `M2^2 = [(gamma-1) M1^2 + 2] / [2 gamma M1^2 - (gamma-1)]`, `p2/p1 = 1 + 2 gamma/(gamma+1) (M1^2 - 1)`, temperature ratio from the combined jump conditions. Validated against NACA Report 1135 tables to < 0.1%.

**Oblique shock** (`ObliqueShockSolver.java`):
- 2-D wedges: iterative solution of `tan(theta) = 2 cot(beta) (M1^2 sin^2(beta) - 1) / (M1^2 (gamma + cos(2 beta)) + 2)`. Near detachment the bracket scan runs to pi/2 and a golden-section search locates the residual extremum where the weak and strong roots merge. The shock angle at maximum deflection is cached on the exact bits of M1 and gamma.
- Cones (Taylor-Maccoll): iterative solution of the Taylor-Maccoll ODE (1e-9 tolerance, allocation-free stepper, cached on exact inputs). Cones of 57.6 deg or more are rejected immediately; a cone whose wedge would be detached is tested before the solver is called.
- Surface Cp from post-shock conditions; a normal shock where the deflection exceeds the attached maximum.

**Prandtl-Meyer expansion** (`PrandtlMeyerExpansion.java`): `nu(M) = sqrt((gamma+1)/(gamma-1)) atan(sqrt((gamma-1)/(gamma+1) (M^2-1))) - atan(sqrt(M^2-1))`; downstream Mach from `nu(M2) = nu(M1) + delta`; isentropic pressure and temperature ratios.

**Rayleigh pitot Cp,max** (`SymmetricComponentCalc.calculateCpMax`): maximum pressure coefficient from the Rayleigh pitot formula, checked against `NormalShockRelations` plus isentropic recovery at 15 Mach points and against NACA Report 1135 Tables I and II.

### 4. Nose, shoulder and afterbody pressure drag (`SymmetricComponentCalc.java`)

Nose cones and **expanding transitions** (shoulders, flares) share one pressure-drag curve, applied to the annulus area: an expanding transition is a concave turn into the flow and compresses it as a nose does. Curves are tabulated once per geometry in a bounded static cache keyed on the exact bits of every input the build reads (shape, clipping, parameter, fineness, length, radii, frontal area, tip angle, profile radii), so a cached curve is bit for bit the curve the component would build and results do not depend on evaluation order. A flare reads the local Mach and dynamic pressure upstream of it from the shock geometry.

**Noses above M 0.8 (`NoseWaveDragTable`, switch `eulerNoseDrag`, ON)** read a table of Euler solutions; Sections 4b, 4d and 4f then apply only to shoulders and flares, and to noses with the switch off.

- **Table:** 20 profiles (cone, four ogives, three Haack, seven power, four parabolic, ellipsoid) × 10 fineness ratios (0.5-10) × 20 Mach numbers (0.8-10), 4000 solutions of the finite-volume solver in `scripts/numerical-wind-tunnel` with a cylinder behind the nose. Attached cones are stored as Taylor-Maccoll. Raw solutions: `paper/data/csv/nwt_nose_wave_drag.csv`.
- **Solver check:** 0.54% mean from Taylor-Maccoll on 17 cones, M 1.3-8, on the fine grid and 0.87% on the coarser one.
- **Interpolation:** linear in Mach, logarithmic in shape parameter and in fineness (0.4% mean against Taylor-Maccoll between the table's cones). Ogive and parabolic parameter 0 and power 1 are the cone, power 0 the flat face; beyond fineness 10 the last slope is continued, below 0.5 the drag goes to the flat face.
- **Hand-over:** upstream's subsonic law (4e) up to M 0.8, smoothstep to the table over M 0.8-0.95. For rounded noses the law is above the nearly drag-free Euler solution, so their drag dips there (0.022 to 0.002 for a fineness-3 ellipsoid) before the drag rise.
- **What it replaced:** against these solutions the former curves were 28-31% high on tangent ogives at M 1.5-2, 26-29% high on Haack noses at M 4, 12-30% low on pointed curved noses above M 5 (Newtonian blend), and 44% high at M 1.3 and 2.5 times too high at M 1.1 on a fineness-5 cone (fineness scaling of the TR-R-100 data).

**Validation:** NACA RM A52H28 (Report 1386) -- five noses at L/D 3, M 1.24-3.67, 25 points: mean |error| **4.9%** (0.0051 in C_D), bias +1.5%. The friction is that of a laminar boundary layer at the tunnel's Reynolds numbers, as the report's schlieren pictures show and its own estimates assume. The row used turbulent flight friction until 2026-12 and read 20.1%; the correction alone brings the former curves to 9.6%, the table to 4.9%. The paraboloid at M 1.24 is the worst point (+25%).

#### 4a. Taylor-Maccoll cones

For conical noses and flares the supersonic wave drag is the exact Taylor-Maccoll surface pressure coefficient. Past the cone detachment angle a detached-shock law `Cp_det + (Cp_max - Cp_det)(sin^2 theta - sin^2 theta_det)/(1 - sin^2 theta_det)` takes over, so Cp is continuous in angle.

**Slender cones.** Below about 1.5 deg half-angle the root search can report a detached shock or land on the strong root (a 0.25 deg steel taper got Cp = 1.25 at M 2 instead of about 2e-4). A cone is attached wherever the wedge of the same angle is, with a weaker shock, so `calculateConeSurfaceCp` checks the solver against that bound and falls back to linear slender-cone theory `Cp = delta^2 (2 ln(2/(beta delta)) - 1)` (von Karman & Moore 1932), within 2% of Taylor-Maccoll at 2 deg (`SlenderConePressureTest`). The shock-geometry pre-pass uses the same guard (Section 8).

**Range.** M 1.3-10 (tables below M 1.3; curves end at M 10 and are held constant above). A cone with an attached shock keeps the Taylor-Maccoll pressure at every Mach: the Modified Newtonian blend of 4f is 15-35% low on sharp cones of 5-16 deg at M 6-9 (8 deg at M 9: Cp 0.035 against 0.045; a 5.56 deg nose at M 6: 0.017 against 0.026), so it is not applied to cones (`HypersonicConePressureTest`).

#### 4b. Second-order shock-expansion method

For ogive, power, parabolic, Haack and ellipsoid noses, the second-order shock-expansion method (Syvertson & Dennis, NACA Report 1328, 1957) marches along the real profile:

1. Strips (N = 100) are clustered toward the tip.
2. Strips ahead of the sonic angle take tangent-cone pressure, blended to Modified Newtonian near detachment; the two possible starting strips are weighted so the result is continuous in Mach and shape parameter.
3. Downstream, the surface pressure follows the second-order shock-expansion relaxation (Prandtl-Meyer turn, then the Syvertson-Dennis pressure gradient).
4. `Cd = 2 ∫ Cp r dr / (R_aft^2 - R_fore^2)`.

The cone tables (detachment angle, sonic angle, Cp, surface Mach, total pressure at detachment) are built once by Taylor-Maccoll. Ogives between shape parameter 0.75 and 1 blend the secant and tangent curves, so drag is continuous in the parameter. For clipped ellipsoid, power and Haack transitions the strip profile uses the clip length solved to double precision (`Transition` solves it to 0.1 mm), so the first strip has the true surface angle; with the coarse clip a blunt clipped nose started its march from the freestream and its drag fell 47% over M 4.20-4.25 (`ClippedTransitionProfileTest`).

**Validation:** against TR-R-100 at M 2 the march is within 5-10% for Von Karman, LV-Haack and x^3/4, and 17% high for x^1/4.

#### 4c. Blunt nose tip radius

Where a nose states a spherical tip radius (RASAero `BluntRadius`), its drag is the area-weighted blunt-nose estimate `C_D,sharp (1 - b^2) + (Cp_max/2) b^2`, b the tip-to-base radius ratio (Fleeman, *Tactical Missile Design*, Ch. 2); the cap term is phased in from M 0.8. Unstated radii (every native `.ork` file) change nothing.

#### 4d. Empirical tables (NASA TR-R-100)

Retained up to M 1.3, extrapolated from fineness 3 to the actual fineness as upstream does, and blended into the analytical curve by a smoothstep over M 1.3-1.5. Ellipsoids and tangent ogives keep their full tables and are extended past the last table point with the strip march (blended over 0.5 Mach).

#### 4e. Subsonic and transonic nose drag

Below the first transonic table point (noses: up to M 0.8), upstream's law `Cd = a M^b + 0.8 sin^2(phi)` is used, with a and b matching the value and slope of the first table point, so subsonic nose and flare pressure drag equal upstream exactly.

#### 4f. Modified Newtonian theory (M > 4)

`Cp = Cp_max sin^2(theta)`, blended in from the shock-expansion result by a smoothstep over M 4-6, for the shock-expansion shapes only (cones keep Taylor-Maccoll, 4a). Cp_max (`calculateNewtonianCpMax`) is the stagnation pressure behind a frozen (gamma = 1.4) normal shock, compressed isentropically to stagnation with the effective gamma at the post-shock static temperature, and normalised by free-stream q with gamma = 1.4. The geometric integral is stored with the curve; Cp_max is applied at evaluation time.

**Validation:** hypersonic cones against DTIC AD0487365 (Grabow 1965): 11 points, 8/12/16 deg, M 6.5-17.2, MAPE **14.7%** (gate < 20%); it was 19.8% when cones took Modified Newtonian pressure. Worst point: 8 deg cone at M 14.3, -32.8%. The forebody (Taylor-Maccoll pressure + friction) is Mach-independent above M 8 to within 15%, but the measured totals stay flat to M 17 while the vacuum-bounded base drag falls as 1/M^2: the data carry laminar viscous interaction, which the model lacks. The total-drag trend is kept as a disabled known-shortfall test (`totalDragFlattensAboveMach8`).

#### 4g. Afterbody (boattail) wave drag (`AfterbodyWaveDrag`, switch `afterbodyWaveDrag`, ON)

Upstream charges a boattail no pressure drag at a fineness length/(d_fore - d_aft) of 3 or more (attached flow) and a fraction (3 - f)/2 of the base drag below. With attached flow the contraction is a supersonic expansion and carries wave drag: the NACA RM-10's parabolic afterbody carries half of the body's 0.042-0.045 forebody pressure drag (Evans, NACA Report 1160, Fig. 6).

- **Euler table (`BoattailWaveDragTable`, switch `eulerBoattailDrag`, ON):** the drag of the profile's mean angle, diameter ratio and fullness, from 1050 Euler solutions behind an ogive-cylinder (M 1.3-10, mean angle 2.5-15 deg, d_b/D 0.35-0.95, cone to tangent parabola; `paper/data/csv/nwt_conical_boattails.csv`, `nwt_curved_boattails.csv`), stored as a fraction of the two-dimensional Prandtl-Meyer drag, which a short boattail must approach. Linear theory (next item) supplies only the difference between the actual forebody and the table's, bounded to half the drag. Linear theory alone misses the near field: sources on the axis act on the surface only a distance beta R downstream, so for d_b/D above 0.8 it returned 5-35% of the Prandtl-Meyer value. Below M 1.3 the ratio is held and the transonic development below applies.
- **Supersonic (M >= 1.2), linear theory:** linearized flow, a line of sources U S'(x)/2pi from the nose (or the last radius step, ahead of which a semi-infinite cylinder is assumed) to the end of the afterbody; `u/U = -(1/2pi) ∫ S''(xi) dxi / sqrt((x-xi)^2 - beta^2 R^2)` at the surface, `Cp = -2u/U - R'^2`, drag = ∫ Cp dS over the afterbody. The profile is piecewise linear between stations (S'' = 2 pi R'^2 in each of 120 cells, exact jumps of S' at stations), integrated exactly with arccosh, tabulated once per component over beta to M 10. This is the theory of DATCOM 4.2.3.1 Method 1 (Fraenkel, RAE Aero 2420); the forebody's interference is included.
- **Transonic:** the M 1.2 value times the development of parabolic bodies' wave drag, C_Dw(M)/C_Dw(1.2) = 0.52, 0.74, 0.82, 0.93 at M 1.0, 1.025, 1.05, 1.1 (DATCOM Fig. 4.2.3.1-26, mean over fineness 7-11). Below M 1 a cubic from zero (from M 0.91, or DATCOM Fig. 4.2.3.1-25's drag-divergence Mach if lower) to the M 1 value with the chart's slope.
- **Weight:** the attached fraction, (f - 1)/2 clamped to [0, 1] up to M 0.9 (upstream's); from M 1.2 full up to 15 deg (f = 1.87), the steepest boattail of Love's data (RM L53C02), falling to 0 at f = 1. The charge is continuous in geometry. Steep boattails (f <= 1, every SimVReal boattail) are unchanged.
- **Validity bounds.** Applied as it stands to the near-vertical end of a power, ellipsoid, Haack or parabolic boattail of small shape parameter (R ~ s^p, so ∫ R'^2 dS diverges for p < 1/2), or to a short steep transition ahead of the afterbody, linear theory gives transition pressure Cd of 1-50, of either sign. Two physical limits bound it:
  - Sources and pressures are those of the **dividing streamline**, the smallest profile over the body with slope at most 1/2 (the fineness-1 boattail that the upstream charge takes as fully separated). It leaves a steeper aft-facing surface at that slope and rises at that slope ahead of a steeper forward-facing one, enclosing the dead-air regions. The pressure on the actual afterbody surface is the streamline's at the same station (no pressure change across the thin separated layer), integrated over the actual area change. Profiles no steeper than 1/2 (every validation case) are unchanged.
  - Each cell's mean Cp is bounded by the vacuum value -2/(gamma M^2) and the Rayleigh pitot stagnation value (NACA Report 1135 Eq. 100); the evaluated drag is clamped to the same bounds on the annulus. The vacuum line is the steep-boattail asymptote of DATCOM Method 2, Fig. 4.2.3.1-65 (Van Dyke second-order theory and data for conical boattails). Hence a contracting transition's pressure Cd (wave plus separated charge) never exceeds the vacuum value on its annulus.

**Validation:** conical afterbodies within 4% of DATCOM Fig. 4.2.3.1-28, parabolic within 20% of Fig. 4.2.3.1-27 (pointed limit 4.61 vs the slender-body 4.67); RM-10 body pressure drag within 1.8% mean of Report 1160 at M 1.49-1.98 (5.3% before); steep conical boattails within 6% of Fig. 4.2.3.1-65, 2.6% mean (14.1% before); 48 random bodies off the table's grid, with other noses and cylinder lengths, within 6.9% mean of their own Euler solutions (linear theory 32%; worst point 53%, just behind a nose shoulder). `AfterbodyWaveDragBoundsTest` checks the bounds and Mach continuity over 300 random afterbodies.

### 5. Base drag (`BarrowmanDragCalculator.java`, `ChapmanKorstBaseDrag.java`)

Per exposed base:

```
Cd_b = [ f_lam Cd_lam + (1 - f_lam) Cd_turb f_BL ] eta_boattail F_finned k_power(plume base only),   Cd_b <= 2/(gamma M^2)
```

#### 5a. Turbulent base pressure and the vacuum bound

| Regime | Model | Reference |
|---|---|---|
| Subsonic (M <= 0.85) | `Cd_base = 0.12 + 0.13 M^2` | Upstream OpenRocket / Hoerner Ch. 3 |
| Transonic (M 0.85-1.5) | C1 polynomial: peak 0.25 at M 1.05, 0.230 at M 1.3 | Hart, NACA RM L52E06 (free flight, finless) |
| Supersonic (M >= 1.5) | `p_b/p = exp(-0.4016 (M - 0.6498))`, `Cd_base = (1 - p_b/p) / (0.7 M^2)` (switch `exponentialBasePressure`, ON) | Fit to the 33 measured points at M >= 1.45 of Love, NACA RM L53C02 Fig. 21 (5.1% mean) |

The exponential decays to vacuum pressure, so the plain base stays below the vacuum bound at every Mach. The former Devan-Ashwood law `0.064 + 0.186/M^2` (NASA TN D-721; still used with the switch off) is 30% below Love's points near M 2, 20% on average, and crosses the bound at M 4.4.

The transonic polynomial is rebuilt when the `baseDragAOverride` knob is set, so the curve stays continuous at M 1.5.

**Vacuum bound.** The base Cd on the base area is capped at `2/(gamma M^2)` (Hoerner 1965 p. 16-6): the base pressure cannot fall below zero. The bound also applies to the base Cd charged to boattails, aft-facing steps and tube interstices (Devan-Ashwood alone exceeds it from M 4.41, 0.069 against 0.040 at M 6). It is a hard limit, not a base-pressure model; it is active for finned bases at high Mach, where the finned-base augmentation multiplies a base pressure already close to vacuum. See Known limitations.

**Validation:** NACA TN 3393 (Reller & Hamaker 1955), 4 turbulent points M 2.73-4.48 not used in the fit, mean |error| 3.5% (Devan-Ashwood 16.4%).

#### 5b. Chapman laminar base drag

For "perfect finish" rockets (and not when the simulation forces a turbulent boundary layer), `Cpb_lam = C_LAM / (M^2 sqrt(Re_L))`, `C_LAM = 1870` fitted to TN 3393 laminar data (Chapman, NACA TN 2137), weighted by the laminar fraction from the Michel transition Reynolds number `3e6 / (1 + 0.045 M^2)`, blended with the turbulent law over M 1.3-2.5. MAPE 4.4% against the TN 3393 laminar points (Devan-Ashwood: 44%).

#### 5c. Boundary-layer thickness factor (Chapman-Korst / ESDU 77021)

A boundary layer thicker than that of the base-drag calibration bodies raises base pressure and lowers base drag. The factor applies to the turbulent part only:
```
f_BL = 1 + ramp(M) (min(1, g(theta/R) / g(theta_ref/R)) - 1)
g    = 1 - k(M) sqrt(theta/R),  k = 0.8 + 0.2/M      (ChapmanKorstBaseDrag.blReduction, ESDU 77021)
```
theta is the turbulent flat-plate momentum thickness at the base station, R the core-stack maximum radius (so a boattail does not inflate theta/R), theta_ref/R = 0.0165 the estimated boundary layer of the TN 3393 calibration bodies (x/R ~ 10, Re_x ~ 5e6), and ramp(M) a smoothstep over M 0.9-1.1. Subsonic base drag is unaffected; f_BL <= 1 always. Hoerner's subsonic `CDb = 0.029/sqrt(CDf)` is not applied here (see 5f). The Chapman-Korst turbulent base-drag path (`baseDragCoefficient`, thin-BL baseline `0.060 + 0.190/M^2 + 0.005/M^4`) is not used in production: its baseline is a third below Love's points at M 2. Only `blReduction` and `momentumThickness` are wired in.

#### 5d. Boattail base relief

**Above M 1.5 (`BoattailBasePressure`, switch `boattailWakeClosure`, ON):** the near wake closes at an angle set by the approach Mach number (Chapman, NACA Report 1051; Korst 1956). On a cylinder that angle is the whole Prandtl-Meyer turn at the base corner, so the cylinder law of 5a gives it; behind a boattail the flow already converges at the boattail angle, and the corner turns it by the rest, from the local pressure and Mach number at the end of the boattail (Euler solutions). There is no constant beyond those of 5a. The ratio to the cylinder value is held beyond 15 deg and returns to 1 at 30 deg (separated). Love, NACA RM L53C02 Figs. 23-25: 10.6% mean over 14 points (d_b/D 0.46-0.91, 2.5-15 deg, M 1.91-3.24); these points were used to choose the model. RM-10 body base 8.4% (Report 1160).

**Below M 1.3, the Viswanath factor**, smoothstep between the two over M 1.3-1.5:

`calculateViswanathBoattailFactor()`, after the trends reviewed by Viswanath (1996, *Prog. Aerospace Sci.* 32):
```
eta = 1 - 0.5 f(theta) h(l_b/D) p
f   = (theta/8deg) exp(1 - theta/8deg)     zero at 0 deg, peak near 8 deg, decays where the boattail separates
h   = 1 - exp(-(l_b/D) / 0.5)              saturates by about one caliber of boattail length
p   = 1 on the boattail's own base; on the component behind it,
      fades from 1 to 0 as that component's length goes from 1 to 2 base calibers
```
Purely geometric. A reducer far upstream of the base gets exactly 1. The RM-10 (TN 3320) and Peck's converging afterbody (NACA TN 3372, negative base drag below M 1.07) show that long gentle boattails remove more subsonic base drag than the 50% cap allows: the RM-10's modelled base drag is 2-6 times the measured value at M 0.9-1.3.

#### 5e. Finned-base augmentation

Fins whose trailing edge lies at the base change the wake recompression:
```
F_finned = 1 + K finFactor(N) spanFactor machFactor(M)
```
- K = 0.55 (`FINNED_BASE_K`, the ~50% augmentation of the 4-fin Basic Finner at M 2, ADA636861; the Basic Finner drag row of the validation table is therefore in-sample).
- finFactor = N/4, capped at 1.5.
- spanFactor = clamp(span/R, 0.3, 1).
- machFactor: 0 up to M 1.3 (Hart: fins lower the subsonic base drag), smoothstep to 1 at M 1.5 (Spahr & Dickey: they raise it there), 1 to M 3, then 3/M.

The corpus-sized variants (a subsonic ramp to 0.30 at M 0.8, rounded-fin scale 1.00 and ramp, 1.35 for 4+ fins on an expanding sleeve, the saturating fin-count factor) are off by default since 2026-11 ([Model switches](#model-switches), [Cross-validation](#cross-validation-of-the-corpus-sized-constants)).

**External evidence.** Hart's free flights of the same body with and without four fins (NACA RM L52E06, Figs. 7-8) show the fins *lowering* the base drag from M 0.7 to 1.3 (finned/finless 0.77 subsonic, 0.88-0.90 at M 1.05-1.1); Hoerner (1965) p. 16-11 gives about ±10%, either sign, for straight bodies; Spahr & Dickey (NACA TN 2360) measured fins raising base suction at M 1.5 and 2.0, where the augmentation is kept. With the corpus-sized variants on, the model gave Hart's rounded case 1.85-1.99 and his square case 1.17-1.41; by default it gives 1 below M 1.3. The Basic Finner anchor was also set while that vehicle's blunt fin trailing edges were modelled as sharp, so it partly double-counts their base drag now that they are charged (Section 7j).

**Trailing-edge law (switch `finnedBaseTrailingEdgeLaw`, OFF).** A data-derived alternative for the supersonic increment: `-dCp_b = 0.87 theta_TE (n/4) cos^2(Lambda_TE) / (M^2 - 1)`, theta_TE the trailing-edge turning angle (2 t/c biconvex, atan(t/2 x3) for a bevel, the turn to the planar base pressure for a blunt edge), held at 0.2 rad. The 0.87 is a least-squares fit to Love, NACA RM L53C02 Fig. 33 (unswept circular-arc fins 0-10% thick, M 1.5-2.41, within 0.008), and the law reproduces the RM-10's swept fins (Fig. 34) within 0.006 and the Basic Finner drag at 8.3% unfitted (`FinnedBaseTrailingEdgeLawTest`). It takes over from the constant across M 1.3-1.5. It is off because it raises SimVReal MAE 5.49 → 6.38% (Kinsel +13.1 → +20.8%, Don't Debate This +2.5 → +10.9%, Qu8k +11.1 → +13.8%) and the Nike-Apache set by about 8 points: on fin-can rockets the constant and the sleeve scale stand in for drag the model does not otherwise carry.

#### 5f. Forebody-viscous base drag (switch `forebodyViscousBaseDrag`, OFF)

Hoerner (1965) Ch. III Eqs. 33-34 and Ch. XVI Fig. 5: the base drag falls with the viscous forebody drag C_fB = D_viscous/(q S_B) (friction, roughness and protuberances; for a cylinder C_fB = 4 theta/R) as C_fB^(-1/2), subsonically and on the transonic plateau. The level is taken from Hart's sting-free free flights (configuration A, fineness 11, flat base: CD_B = 0.158 at M 0.68-0.88, 0.247 peak at M 1.05, 0.228 at M 1.15-1.28), not from Hoerner's 0.029, which is fitted to support-mounted tunnel models: Hart measured 40% less base suction with a rear sting, and 0.6 × 0.158 = 0.095 is exactly Hoerner's 0.029/sqrt(C_fB) for that body. With the fins' friction in C_fB the law predicts Hart's finned configuration C (C/A 0.82 vs 0.77 measured subsonic, 0.84 vs 0.88-0.90 transonic). The finned-body augmentation is faded out below M 1.3 and kept above M 1.5 (Spahr & Dickey). The C_fB scaling only lowers base drag and hands over to the Chapman-Korst factor at M 1.3-1.5. `HART_REFERENCE_CFB` (0.0986) is the code's C_fB of Hart's body at its flight Reynolds number (`BaseDragForebodyViscousTest.hartReferenceCfB`). It reproduces Hart's finless and finned bases to 2.9% and 8.5% MAPE (old model 13% and ~75%) and Hart's finned total drag to +8-20% (old +30-49%).

It is off because with it the subsonic corpus flights over-predict apogee (SimVReal MAE 6.25 → 12.13%): the corpus needs base drag that Hart's data do not support. The candidates are inputs (motor delivery, masses), the surface condition of real airframes, or drag sources not modelled. `paper/data/csv/naca_rm_l52e06_base_drag.csv` reads Hart's configuration A peak as 0.265; the faired curve of Fig. 8 is at 0.247.

#### 5g. Power-on base drag reduction

During the burn the plume raises the pressure on the base it fills:
```
multiplier = 1 - thrustLevel (1 - k_base(A_e/A_b))
k_base: piecewise linear, 1.0 at A_e/A_b = 0, 0.4 at 0.3, 0 at >= 0.8
```
- k_base follows the trend of Brazzel & Henderson (AGARD CP-10, 1966) and Dempsey (1976) power-on base-pressure data (Hoerner Ch. 3).
- Applied only to the plume base: the exposed base of the aft-most on-axis core component. Fin trailing edges, forward steps and pod bases are not reduced; a component without an exposed base gets no reduction. Applied after the Chapman laminar blend.
- `thrustLevel` = smoothstep(T / (0.15 T_max)) of the burning core motors (coaxial pods count as core), so it is 1 throughout the burn and falls to 0 only in the tail-off; set by the shared stepper class for RK4 and RK6.
- Nozzle ratio = total nozzle exit area of the burning core motors / aft base area; when the exit diameters are unknown, A_e/A_b = 0.3 is assumed (`DEFAULT_NOZZLE_AREA_RATIO`, retained base drag 0.4).

#### 5h. Forward-facing steps

A forward-facing step annulus is charged once, in `BarrowmanDragCalculator.calculatePressureCD`, as `calculateStagnationCD(M) A_step`. `calculateStagnationCD` is a fit to the Rayleigh pitot Cp_max (tends to 1.839) times Hoerner's 0.85 disk factor, within 1% of `NormalShockRelations` for M 1.1-6. A step modelled as a zero-length expanding transition is charged both ways, exactly as upstream does; this is kept for parity.

**Faces inside the boundary layer.** Supersonic face drag of shoulders, flares and steps is inviscid theory (Taylor-Maccoll on the shoulder, Rayleigh pitot on steps), but a fin-can shoulder 3-12 mm high sits inside a 20-40 mm boundary layer. Each strip of the face is charged at the Mach number and dynamic pressure of a turbulent profile at its height (1/7-power velocity, Crocco-Busemann temperature, thickness from the Van Driest II momentum thickness), after Hoerner 1965 p. 5-6 Eq. 9. A 0.02 in step at M 1.6-2 gets face Cd 0.36 against Hoerner's measured 0.14 (Fig. 34) to 0.75 (Fig. 35); before, 1.49. The immersion is phased in over M 1.3-1.5, where the shoulder curve hands over from upstream's empirical data to theory, so subsonic drag is upstream's (`BoundaryLayerImmersedDragTest`).

### 6. Skin friction (`BarrowmanDragCalculator.java`)

#### 6a. Van Driest II compressible transformation

| Regime | Model | Reference |
|---|---|---|
| Subsonic (M <= 0.9) | Upstream incompressible Cf with `1 - 0.1 M^2` correction | Original OpenRocket |
| Transonic (M 0.9-1.1) | Smoothstep blend (C1) | -- |
| Supersonic (M >= 1.1) | Van Driest II average Cf | NASA TN D-6945, Hopkins (1972) |

`vanDriestIICf()`: the length Reynolds number is transformed to an incompressible one, `Re_bar = F_x Re` (Eq. 7), the Karman-Schoenherr formula `0.242/sqrt(CF) = log10(Re CF)` (Eq. 1) is solved by Newton-Raphson for the incompressible **average** coefficient, and `CF = CF_bar / Fc` (Eq. 4) transforms back. The average, not the local cf of Eq. 2, is returned because it multiplies the whole wetted area. Parameters:
- Recovery factor r = 0.88 (TN D-6945 recommendation).
- Adiabatic wall temperature `T_aw = Te (1 + r (gamma-1)/2 M^2)`; the wall temperature Tw is T_aw outside a simulation and the skin temperature of 6b inside one.
- `Fc = r m / (arcsin(alpha) + arcsin(beta))^2` (Eqs. 8, 12-17); `F_theta = mu_e/mu_w` from Sutherland's law (Eq. 10); `F_x = F_theta / Fc`.

With the average Cf and the smoothstep blend, `Cf(1.1)/Cf(0.9)` is 1.01 (it was about 0.86, a friction dip through the blend).

**Perfect finish:** `compressibleTransitionCf` combines turbulent Van Driest II with a compressible laminar Blasius term `1.328/sqrt(Re*) Te/T*` (Eckert reference temperature with laminar recovery factor sqrt(Pr), the Chapman-Rubesin factor), in the Prandtl-Schlichting mixed-plate form.

**Rough-wall floor:** `1 - 0.1 M^2` subsonically, Goddard (1959) `1/(1 + r 0.2 M^2)` supersonically (with the wall-temperature density ratio inside a simulation), blended with the same weight.

**Validation:** `VanDriestIISkinFrictionTest`, including a hand-written TN D-6945 reference; comparison with NASA TN D-5089 floating-element data (12 points, M 6.5-7.4); Loposer & Rumsey (NACA RM L54G14) RM-10 flight C_F is 7% above Van Driest at the test conditions and TN 3391 4% below, so no blanket factor is applied.

#### 6b. Wall temperature and the skin-temperature model (`SkinTemperatureModel`, switch `skinTemperatureFriction`, ON)

A rocket leaves the pad with its skin at the air temperature and reaches supersonic speed within seconds, while the recovery temperature rises to about 2.6 Te at M 3. The skin lags, so for much of the supersonic flight the wall is cold relative to recovery and the friction is higher than the adiabatic-wall value. Sommer & Short's free-flight cold-wall data (NACA TN 3391 Table II, T_w/T_aw 0.3-0.45, M 2.8-5.6) are 18-30% above adiabatic-wall Van Driest II and within 3-8% of Van Driest II at the actual wall temperature (`SkinFrictionWallTemperatureTest`).

The simulation integrates the skin temperature: every body component is a slab of its wall thickness (1-D conduction, implicit Euler, 16 nodes, insulated inner face), heated at the outer face by `q = h (T_aw - T_w) - eps sigma (T_w^4 - T_e^4)`, with h from the Reynolds analogy in Colburn's form `St = (C_F/2) Pr^(-2/3)` and the current Van Driest II C_F (Kays & Crawford, *Convective Heat and Mass Transfer*, Ch. 13), emissivity 0.9. Thermal properties come from the component material (Incropera & DeWitt Table A.1: aluminium, magnesium, carbon and stainless steel, titanium, brass); any other material is taken as glass/epoxy laminate (k = 0.35 W/m K, c = 1100 J/kg K, rho = 1850 kg/m^3). A RASAero import carries no material, so its airframe is 2 mm laminate. The friction wall temperature is the wetted-area mean over the active components, so a sustainer leaves its booster's skin behind at separation; fins take the same wall temperature. Checked against the semi-infinite solid with convection (Carslaw & Jaeger 2.7(9)) and the lumped thin slab (Incropera Eq. 5.6) in `SkinTemperatureModelTest`. Aerodynamic queries outside a simulation stay adiabatic, so subsonic parity is unaffected.

#### 6c. Transition, form factor and the laminar-run haircut

`laminarFraction()` uses the Michel transition Reynolds number `3e6 / (1 + 0.045 M^2)`. Non-perfect-finish rockets are fully turbulent, as in upstream OpenRocket (Niskanen 2009, Sec. 3.4.1: a protrusion above the 0.05 mm critical height at 60 m/s trips the layer, Schlichting p. 348; `CorpusSizedConstantSourcesTest`). The corpus-sized laminar-run haircut, which capped the laminar fraction at 0.05 and multiplied friction by `1 - 0.6 f_lam`, is behind the switch `laminarRunHaircut` (OFF since 2026-11).

Body friction is multiplied by Hoerner's streamlined-body form factor `1 + 1.5/(L/d)^1.5 + 7/(L/d)^3` (Hoerner 1965, Eq. 6-21) in place of upstream's `1 + 1/(2 L/R)`; L and d come from the overall body. For short, wide bodies this is much larger than upstream's factor (+99% body friction on the L/d ~ 1 "Base drag hack" example).

#### 6d. Fin friction at the fin's own chord (switch `finFrictionAtMacReynolds`, ON)

Fin Cf and the roughness cut-off `0.032 (k/l)^0.2` are evaluated at the fin's own chord length l, as in a component build-up (Raymer Sec. 12.5.3; DATCOM 4.1.5.1; Barrowman 1967 uses the fin chord Reynolds number), not at the rocket length. On small model rockets this raises fin friction by 45-130% relative to upstream (subsonic table). Against the RM-10 total drag it reduced the error from 11.5% to 10.1% when introduced.

#### 6e. Surface roughness of RASAero imports

RASAero "Smooth (Zero Roughness)" imports as zero roughness (RASAero II Users Manual p. 53 Table 1: 0.0 in; upstream maps it to MIRROR). "Rough Camouflage" (30.5 um in the manual) still imports as NORMAL paint (60 um).

### 7. Fin drag (`FinSetCalc.java`)

#### 7a. Section geometry

The section is set by the cross-section type and, where known, the edge geometry. RASAero imports supply it (Section 16); native fins leave the edge fields NaN.

- AIRFOIL: biconvex arc (K = 16/3), round leading edge unless a leading-edge radius is stated.
- ROUNDED: a plate with half-round edges.
- SQUARE: a plate with square edges.
- HEXAGONAL: a plate with leading and trailing bevels x1 and x3 (`FinSet.getLeadingEdgeBevelLength()`, `getTrailingEdgeBevelLength()`). An unknown bevel is a symmetric double wedge, x1 = x3 = c/2. With a stated x3 = 0 the trailing wedge is dropped (blunt-base and single-wedge sections; the blunt edge is base drag), and x1 may then exceed c/2. An explicit trailing-edge thickness (`getTrailingEdgeThickness()`) and leading-edge radius (`getLeadingEdgeRadius()`) may also be stated.

The bevels, radius and thickness are saved to `.ork` only when stated, written back to RASAero, and carried through `FinSet.copyFrom` (undo/redo and the trapezoid-to-freeform conversion of the importer); `FinSetBevelPersistenceTest`. They are import-only (not editable in the GUI).

#### 7b. Supersonic thickness wave drag: the supersonic area rule (`FinThicknessWaveDrag`, switch `finWaveDragAreaRule`, ON)

The fin and its mirror image in the body (root chord line as the reflection plane) form a thin planar wing. Its thickness wave drag is the exact linear-theory value from Hayes' supersonic area rule:
```
D/q = (2/pi) ∫_0^beta D(k) dk / sqrt(beta^2 - k^2)
```
with D(k) the von Karman drag of the equivalent bodies cut by the oblique planes x = x0 ± k y. The thickness slope is constant on each planform region (the bevels for HEXAGONAL, with a ridge where they meet on short chords; a 6-segment polygon inscribed in a biconvex arc at t/MAC for AIRFOIL, rescaled to K = 16/3), so S' is piecewise linear and the von Karman integral is closed-form, `(1/2pi) Σ Σ dS'''_p dS'''_q g(x_p - x_q)`, g(u) = u^2 ln|u|/2 - 3u^2/4. D(k) is tabulated once per geometry (clustered about the edge slopes, where it is log-singular) and cached; the planform has at most 5 span stations.

This replaced a simple-sweep estimate that used only the leading-edge sweep: for a subsonic leading edge it charged the constant K tau^2 cot(Lambda_LE) (DATCOM Eq. 4.1.5.1-l), ignoring the ridge lines, trailing edge and tip, and gave TN 3650's 6% 60 deg delta about 55% of Puckett-Stewart theory and of the flight data. The simple-sweep form remains as the switch-off path and for section scaling in 7f:
```
C_Dw = K (t/c)^2 g(m) / beta,     m = beta cot(Lambda_LE)
g(m) = m                          subsonic leading edge, m <= 1
g(m) = m / sqrt(m^2 - 1)          m >= 1.5 (R.T. Jones, NACA Rep. 863); 1 (Ackeret) when unswept
cubic Hermite bridge (C1) for 1 < m < 1.5;   K = c (1/x1 + 1/x3)
```

For HEXAGONAL fins the leading-edge regions' share (their own drag plus half the interaction) is capped at the square-edge stagnation value Cp_stag cos^2(Lambda_LE) (7e) and the trailing share at the blunt-base CD.

#### 7c. Edge-sonic bands (switch `finWaveDragAttachmentBand`, ON)

Linear theory's kinks at sonic edges and ridges "are not realised in practice" (ARC C.P. 313, Sec. 2.2); Hoerner (pp. 16-28/29) finds "extended humps" in their place. Where an edge's flow is nonlinear the drag is the average of linear theory over the band (a moving average in beta whose half-width fades to zero C1 two half-widths away). The band is the small-disturbance band `|M_n^2 - 1| < ((gamma+1) theta_n)^(2/3)` (Spreiter, NACA Report 1153), M_n the edge-normal Mach number and theta_n the normal-plane turning, extended on the supersonic side **to the Mach number at which the edge's normal-plane wedge carries an attached shock** (NACA Report 1135, theta_max(M_n) = theta_n; unbounded above 45.6 deg). Love (Report 1238, p. 7): "until complete attachment of the shock is realized along the wing leading edge, the flow at or near the leading edge is physically similar to the flow over two-dimensional wings at high subsonic Mach numbers". The two criteria agree only for thin edges: Vincenti & Wagoner (NACA TN 2339) give attachment at (M^2 - 1)/((gamma+1) theta)^(2/3) = 1.19, while a 20 deg normal-plane wedge's small-disturbance band ends near M_n 1.4 and its shock attaches only above M_n 1.8. The averaging window may span the band down to M = 1, and an edge sets the window only while its own sonic kink is within reach (fading out C1 over one more window width), so a short, nearly streamwise tip segment cannot set a whole fin's window. Transonic small-disturbance theory (TN 2339 Fig. 6; Hoerner Fig. 17-8) over-predicts the front-wedge drag of these 17-30 deg wedges, so a (t/c)^(2/3) cap was not used.

#### 7d. Face drag of steep wedges behind a subsonic edge (`subsonicEdgeWedgeFaceCD`, switch `subsonicEdgeWedgeFaceDrag`, ON; HEXAGONAL)

With M_n = M cos(Lambda_LE) < 1 linear theory returns the wedge face's compression through the suction round the convex corner at the end of the wedge (an infinite swept wing with subsonic edges has no wave drag). A corner turning the normal flow by `theta_n = atan(tan(theta)/cos(Lambda_LE))` of 20-60 deg (plate bevels) separates, and the face keeps its pressure. By the independence principle (R.T. Jones, NACA Report 863; Hoerner Ch. XV-XVI) the face carries the modified-Newtonian drag of the normal flow, frontal coefficient `Cp_max(M_n) sin^2(theta_n) cos^2(Lambda_LE)` (Cp_max isentropic below M_n = 1). Because the edge-sonic averaging represents the same nonlinear drag as the edge approaches sonic, the term is reduced by the largest lift the averaging has given the leading share at this or any lower Mach (`FinThicknessWaveDrag.leadingAveragingLiftPlanformCD`, a running maximum) and vanishes once that lift reaches it; a smoothstep over M_n 0.85-1 keeps it continuous. An additive Newtonian term at every M_n < 1 makes Report 1238 worse (22.5% → 24.4%, near-sonic points +28%) and was not adopted.

#### 7e. Leading-edge bound at the edge-normal Mach number (switch `finLeadingEdgeCapNormalMach`, OFF)

The leading-edge share's bound Cp_stag cos^2(Lambda_LE) takes Cp_stag at the freestream Mach number. By the independence principle (exact for inviscid flow past an infinite swept edge; also the basis of the yawed-cylinder analyses of Reshotko & Beckwith, NACA Report 1379, and of crossflow drag at the crossflow Mach number, Allen & Perkins, NACA Report 1048) a swept face sees the normal flow alone, so the bound would be 0.85 Cp_max(M_n) cos^2(Lambda_LE), as the leading-edge radius and detached-shock terms already use; Cp_max is then the exact isentropic / Rayleigh pitot coefficient, because upstream's polynomial jumps 0.5% at M = 1. The freestream bound is 19% higher at M 2 on Kinsel's 53.6 deg edge and binds on 45 deg plate bevels from M 1.45. Hoerner (p. 18-16) confirms the cos^2 law on 60 and 70 deg deltas at M 5-7 but cannot separate M from M_n there, and no measured drag of a thin steep bevel strip near M_n 1 was found. It is off by default (corpus effect in [Model switches](#model-switches)).

**Validation of 7b-7e** (`FinThicknessWaveDragTest`, `SubsonicEdgeWedgeFaceDragTest`, `EdgeSonicAttachmentBandTest`, `NacaTn3650FinWaveDragTest`):
- C.P. 313 exact results (rectangular wing 4 tau^2/beta and the infinite swept wing within 1.5%) and its charts (Figs. 2(d), 4(a): 9 points within 3%).
- NACA Report 1238 (Love; eleven 8% double-wedge deltas, ridge at 18%, M 1.62/1.92/2.40) and NACA RM L55D13 (Henderson; seven 6% rhombic deltas), wave drag = measured C_D,min less laminar/turbulent friction: mean |error| 5.8% (Report 1238, bias +2.5%) and 6.0% (L55D13, bias -2.2%), 5.9% over all 54 points. By edge-normal Mach: < 0.7: 5.1%; 0.7-0.9: 6.1%; 0.9-1.1: 3.6%; 1.1-1.4: 5.7%; >= 1.4 (4 points): 14.3%. Linear theory without the band treatment and face drag: 17.9% on the same points; the simple-sweep formula 23% on L55D13.
- NACA TN 3650 (Welsh 1956, free flight, 60 deg deltas, not used in choosing): 6% wings 13.2% mean; the 20% ridge wing at M 1.2/1.3 -20/-26% → -9/-18% with the face drag.
- RM-10 fin increment (Report 1160) -11/-8/-6/-3% at M 1.49/1.59/1.78/1.98.

#### 7f. Transonic wave-drag rise (`TransonicFinWaveDrag`, `transonicWaveDragPlanformCD`, switch `transonicFinWaveDrag`, ON)

A blend from zero at M 0.9 to linear theory at M 1.2 gave thin swept fins a quarter of their supersonic wave drag at M 1.0, where Welsh's 60 deg deltas (NACA TN 3650, Figs. 5-6) and the RM-10 (TN 3320) carry all of it. Now:
- At M = 1 the fin carries W1 = min(transonic-similarity value of an unswept wing of the same aspect ratio and thickness, max(simple-sweep limit K tau^2 cot(Lambda_LE), area-rule M 1.2 value)); in both TN 3650 and TN 3320 the drag at M 1.0-1.05 is at least its M 1.2 level.
- Below M 1: W1 times the subsonic flank of the similarity function `C_Dw/tau^(5/3) = F(xi, A tau^(1/3))`, `xi = sqrt|M^2-1| / tau^(1/3)` (von Karman / Spreiter; DATCOM 4.1.5.1-B, Fig. 4.1.5.1-29, from Rand RM-604 and NACA Report 1253), normalised at M 1. The rise starts at xi = -1.5 (M 0.83 at tau 0.05, M 0.91 at tau 0.02). The last half unit of xi is faired in M (C1, zero slope at M 1), since the chart's finite slope in xi is infinite in M while Hoerner Eq. 16-26 gives a finite dC_D/dM. Below A tau^(1/3) = 0.5, F is taken proportional to A tau^(1/3) (slender-wing limit, Hoerner Fig. 16-41). Nothing below M 0.8, so subsonic parity is unchanged.
- M 1 to 1.2: cubic Hermite from W1 (zero slope) to the supersonic value and slope at M 1.2.

**Validation:** the DATCOM sample problem (TN 3529 A = 4 wing) within 0.2 in F; ten TN 3529 Fig. 14 points for 4% and 8% unswept wings within 35% (the report quotes a similar spread between test techniques) (`TransonicFinWaveDragTest`); TN 3650 rise complete at M 1.0 and small at M 0.9 (`NacaTn3650TransonicFinDragTest`); RM-10 fore drag at M 1.00/1.04 -5%/-2% (was -35%/-26%).

#### 7g. Leading-edge bluntness drag

- ROUNDED: upstream's round-leading-edge correlation (Barrowman; Niskanen Eq. 3.89), the front of a cylinder of diameter t. Holder & Chinneck's semicircular plate edge (1954; Hoerner p. 16-17 Fig. 22) has C_D 0.95 at M 1.4 and 1.085 at M 1.8 on its frontal area, against 0.99 and 1.07 (`AirfoilRoundNoseDragTest`).
- AIRFOIL: the same correlation by default. With `airfoilNoseRadius` (OFF) it keeps that term to M 0.8 and above it charges the modified-Newtonian half cylinder `(2/3) Cp_max(M_n) (2r)` of the NACA four-digit nose radius r = 1.1019 (t/c)^2 c (Abbott & von Doenhoff Sec. 6.4) of each chord strip, with upstream's term faded out over M 0.8-1.0; the section keeps the biconvex wave drag. Against NACA RM L9L16 (two-dimensional NACA 65-009 pressure drag, Fig. 12: 0.0476/0.0430/0.0416 at M 1.62/1.93/2.40) a 9% section gives +11/+7/-3%, where upstream's cylinder gives 2.7-2.9 times the data. With the 65-009's own smaller radius (0.51% c) the structure is 6-24% low, the missing part being the compression just behind the nose. Transonically (M 1.0-1.3) the law is still 60-70% above Alexander's AR 2.7 65-009 wing (NACA RM L6J14 Fig. 6(b)), which was measured below the circular arc there. Off because the sounding corpus's Nike, Apache, Cajun and Deacon fins are AIRFOIL for want of a stated section, and those fins are not subsonic airfoils (RM L57D26: blunt Inconel-capped Cajun edges; X-721-66-568: steel Apache leading-edge cuffs).
- Stated leading-edge radius (HEXAGONAL, or AIRFOIL as a sharp biconvex with a stated radius): the same modified-Newtonian half cylinder of the stated radius (swept-cylinder independence; Lees 1955), smoothstepped in over M_n 0.8-1.0; an AIRFOIL with a stated radius gets no round-nose term.
- SQUARE: stagnation coefficient (Section 5h).
- HEXAGONAL: 7i.
- All times `cos^2(Lambda_LE)` and the `span × thickness` area.

#### 7h. ROUNDED fins carry no thickness wave drag (switch `roundedFinPlateSection`, ON)

A ROUNDED fin is a plate with half-round edges: its flat faces, parallel to the stream, carry no axial force, so the biconvex wave drag formerly added on top of the round-edge cylinder is dropped at every Mach. The cylinder term alone matches Holder & Chinneck within 4%.

#### 7i. Blunt leading-edge wave drag of HEXAGONAL fins (`hexagonalLeadingEdgeCD`)

The cross-section enum cannot distinguish a 2 deg wedge from a 45 deg chamfer, so the bevel length is carried separately (7a). A-601 Kinsel's 0.25 in fins with a 0.125 in bevel have a 45 deg half-angle, the bluntest fin edge in the corpus. Applied only when the bevel is known:
```
M_n     = M cos(Lambda)                         simple sweep (Jones, NACA Rep. 863)
theta_n = atan(tan(theta) / cos(Lambda))
if M_n <= 1                        -> 0 (behind a subsonic edge, 7d applies)
if theta_n <= theta_max(M_n)       -> 0         attached; carried by the wedge term
else  max(0, 0.85 Cp_max(M_n) sin^2(theta_n) - wedge term) weight
```
`theta_max` is the detachment limit from the theta-beta-M relation (NACA Report 1135), tabulated once for M 1-20 (step 0.01). When the shock detaches the attached-wedge drag is kept and only the excess of the Newtonian value is added, so the drag never dips at detachment. Two one-sided smoothstep ramps (M_n 1.0-1.15; theta_max to 1.2 theta_max) exist only for Cd(M) continuity. Where the bevel is unknown the edge is taken as sharp. `HexagonalFinLeadingEdgeTest`: within 10% of a hand-computed modified-Newtonian value; zero for subsonic edges, sharp wedges and unspecified geometry; monotone in bluntness.

#### 7j. Fin base and junction drag

- **Trailing-edge base drag** per fin, `C_DB,2D span t_te / Sref`, multiplied once by the fin count. t_te = t for SQUARE, t/2 for ROUNDED (upstream's value, kept: Hoerner 1965 Fig. 13-10 gives 75-80% for rounded fuselage ends at C_fB ~ 0.5, where rounding matters least, and a section faired into a round edge, the reversed NACA 0012 of Fig. 6-28, keeps about an eighth; fins sit between at C_fB 0.1-0.3), 0 for AIRFOIL/HEXAGONAL with a sharp trailing edge, or the stated trailing-edge thickness.
- **Planar base coefficient** (`TwoDimensionalBaseDrag`, switch `twoDimensionalFinBaseDrag`, ON). A blunt fin trailing edge is a planar base, not an axisymmetric one: planar bases carry two to three times the axisymmetric base drag at low supersonic Mach (Chapman, NACA RM A51J25 p. 17) and a vortex-street suction subsonically:
  ```
  C_DB = R(M) [1 - a(M) (1 - f_v)] - dP(M, X) 2/(gamma M^2),   0 <= C_DB <= vacuum
  ```
  R(M): thin-boundary-layer straight-section curve, the flight data of Morrow & Katz (NACA TN 3548 Fig. 6) to M 1.2 and Chapman's turbulent correlation (RM A51J25 Fig. 7, pb/p') from M 1.3, monotone cubic Hermite; the M 0.98 spike of TN 3548 is represented by its M 1.0 value (0.77). f_v = min(1, 0.135 C_fB^(-1/3) / 0.546): Hoerner Eq. 3-39 for blunt trailing edges, C_fB the fin's own skin friction on the base area; TN 3548's subsonic level is Eq. 3-39 at C_fB = 0.015, a largely laminar layer, as Hoerner (p. 3-22) reads those flights. a(M) = 1 to M 0.95, smoothstep to 0 at M 1.3 (Hoerner Fig. 16-12). dP = 0.0346 (M - 1.32)(X - 0.5), X = c_MAC / (h Re_c^(1/5)): Chapman, Wimbrow & Kester, NACA Report 1109 Fig. 8 (slopes 0.0072, 0.0237, 0.0618 at M 1.5, 2.0, 3.1; M held to 1.32-3.1, X to 0.5-4.5).
  Validation (`TwoDimensionalBaseDragTest`): Report 1109 Fig. 8 within 5% (9 points); TN 3548 flight at M 1.3-1.6 within 3%; the Love RM L53C02 Fig. 5 compilation (Goin RM L52D21) within 5% at M 1.4-3.0; Eq. 3-39 exactly. Whole vehicle: the Basic Finner (ADA636861: single-wedge fins, sharp at the leading edge, 0.08 cal thick at a blunt trailing edge) drag MAPE 14.3% → 7.6% (7.5% now). Chapman's compilation includes the TN 3548 and Goin points, so those checks are partly consistency checks; the Basic Finner fitted nothing.
  Open: straight-section data (TN 3548; Dugan RM A52E01 and Goin RM L52D21 in Hoerner Fig. 16-11; the blunt wedge of Fig. 6-28) put the subsonic planar base at 0.5-0.7, about twice Eq. 3-39 with a turbulent C_fB. Hoerner attributes the high values to laminar layers, so Eq. 3-39 is used. A swept trailing edge has 20-50% higher base pressure at M 1.41 and 1.96 (RM A51J25 p. 17); not modelled.
- **Fin-body junction drag** (Hoerner 1965 p. 8-10 Eq. 12, Fig. 23): `t^2 max(0, 0.75 t/c - 0.0003/(t/c)^2) / Sref` per fin. Hoerner's fit is negative below t/c ~ 7.4% (every HPR fin); it is floored at zero rather than credited. It replaced `Cf 0.28 (t/c_root)^0.33 c_root t`, which had been attributed to Hoerner but is not in the book.
- **Fin-body interference drag:** none. ORP's RM-10 fin foredrag increment matches the Report 1160 tunnel data (body alone vs four fins, M 1.5-2.0) without one, so a Barrowman-type "fin area inside the body" friction term is not supported.

### 8. Shock-geometry pre-pass (`ShockGeometry.java`)

At supersonic speeds the pre-pass computes local flow conditions along the core body chain:

1. **Nose shock.** Taylor-Maccoll cone shock for the tip half-angle. For cones under about 1.5 deg, where the root search fails, the slender-cone law of 4a, with the surface state reached isentropically from freestream (`ShockGeometryTest.testSlenderConeNoseTakesTheWeakShock`). Past the cone's detachment angle, the surface pressure is the Modified Newtonian sin^2 law re-anchored at cone detachment (Lees 1955; the law the nose drag uses), and the total pressure is interpolated in ln(p0) between the cone shock at detachment and the normal shock of a 90 deg face with the same Newtonian fraction. Both ends are exact (NACA Report 1135 Table I pitot pressure and p0 at 90 deg; Taylor-Maccoll at detachment), so the surface stream is continuous through detachment; the interpolation between them is a modelling choice, not a derived law.
2. **Surface marching:** 20 strips per component, tracking M, p, T and the accumulated total-pressure loss. Surface angles are differenced strictly inside each component (at the small end of a clipped reducer the clipped and exact radii differ, which once produced ±90 deg angles and Mach 3.4-5.8 behind the reducer).
3. **Expansions:** Prandtl-Meyer where the surface turns away from the flow. The fan is cut where the static temperature falls to a tenth of freestream (about 20-30 K, the condensation point of nitrogen), below which the perfect-gas expansion no longer describes air.
4. **Compressions:** weak oblique shock up to theta_max; beyond it the detached shock is taken as the strong-branch oblique shock whose wave angle moves linearly in the excess turn from the max-deflection angle to 90 deg (normal shock for a forward-facing step), so the wall state is continuous through detachment (Vincenti & Wagoner, NACA Report 1095).
   - **Aft-facing surfaces** (boattails, reducers): the stream follows the surface only up to the Chapman-Korst free-shear-layer angle for the Mach at the start of the aft-facing run (Korst 1956, *J. Appl. Mech.* 23; turbulent mixing, dividing-streamline velocity ratio 0.587, zero initial boundary layer: 5.0 deg at M 1, 12.4 deg at M 2.5, 5.4 deg at M 10), then runs separated and reattaches on the next tube through a shock of the same angle.
5. **Pressure recovery** downstream of a corner onto a cylinder: `p = 1 + (p2 - 1) exp(-(x - x2)/lambda)`, lambda from the second-order shock-expansion method (Syvertson & Dennis, NACA TR 1328 / TN 3527 Eq. 4): `(dp/ds)_2 = (B_2/r)(Omega_1/Omega_2) sin(delta_1)`, bounded to 0.25-2 body diameters (the upper bound binds for most cases above about M 3). Recovery carries across consecutive tubes.
6. **Behind a detached shock** the subsonic surface flow accelerates to sonic where the surface first turns away from it (at a corner onto a cylinder, or along a shaped nose or transition) and expands by Prandtl-Meyer beyond (blunt-body sonic point; Anderson, *Modern Compressible Flow*, 4.16/12.6).
7. Because the total-pressure loss is kept, **the recovered Mach ends slightly below freestream** (3:1 cone-cylinder at M 2: 2.19 at the shoulder, 2.004 three calibers aft, 1.99998 far aft).
8. **Dynamic pressure ratio** `q_local/q_free = (p_local/p_free)(M_local/M_free)^2` is reported but not applied to fins (9b).
9. **Near-sonic blend:** station values are blended linearly toward freestream between M 1.0 and 1.1 (continuous, not C1). The fin model divides this blend out and applies its own fade (9b).

The station layout depends only on geometry; the per-calculator cache (0.002 Mach grid, 512-node LRU, cleared on `voidAerodynamicCache`) also keeps the body chain, its positions and its aft end per configuration.

**Validation:** `ShockGeometryLocalFlowValidationTest` -- cone surface Mach matches Taylor-Maccoll exactly and the shoulder expansion matches Prandtl-Meyer (6 cases, M 2-5, 10-20 deg); `ShockRecoveryLengthTest` checks the recovery length against a hand computation; `ShockGeometryContinuityTest` checks the detached state against Report 1135 Table I at M 1.5, 2 and 3 and continuity through detachment of a 38.7 deg cone.

### 9. Static stability

#### 9a. Body CNa and CP (`SymmetricComponentCalc.java`)

- **Potential term:** Barrowman area-change CNa at the Barrowman CP, at all Mach. For contracting transitions the negative CNa is faded to zero by a smoothstep over M 0.8-1.3 (as RASAero II does).
- **Viscous crossflow term** at the planform centroid, `k (A_plan/A_ref) sin^2(alpha)`: k = 1.1 (Galejs, upstream) up to M 0.8, blended over M 0.8-1.2 into Jorgensen's `eta Cd_c(M sin alpha)` (NASA TR R-474, Eq. 1), used at every Mach above. eta comes from an Allen & Perkins / TR R-474 table on the L/D of the whole symmetric-component chain. Cd_c is 1.20 at low crossflow Mach, peaks transonically, and above crossflow Mach 1.2 follows measured circular cylinders down to 1.33: Gowen & Perkins (NACA TN 2960) give 1.5 at M 1.6, 1.45 at 2.0 and 1.33-1.34 at 2.8-2.9, and Penland (NACA RM L54A14) finds it constant above M 4, consistent with the modified-Newtonian (2/3) Cp_max plus a near-vacuum base. (It used to rise to the absolute bound 2.0.) Body tubes get the crossflow term again (upstream behaviour).
- The component CP is the normal-force-weighted mean of the two terms at every Mach.
- **Nose-cylinder supersonic lift** (`NoseCylinderSupersonicLift`): a pointed nose carries supersonic lift onto the cylinder behind it. CNa and its CP come from DATCOM figures 4.2.1.1-21a/b and 4.2.2.1-23a/b (digitized), faded in over M 1.0-1.2 and equal to slender-body theory at beta = 0; afterbody length is limited to the charted range (extrapolating beyond f_A/f_N = 2 was worse on the beyond-chart rows, 3.5% vs 2.6%). The afterbody is the cylinder of the active body, cut where it ends. The cone-cylinder chart is used for noses as full as the x^(3/4) power nose or less (volume / enclosing cylinder <= 0.4); others take the ogive-cylinder chart; ellipsoids take the ogive chart.

**Validation** (`SupersonicBodyLiftValidationTest`): finless cone-cylinders against the 57 test rows of DATCOM Table 4.2.1.1-B (pp. 4.2.1.1-13/-14; references 13, 28, 29): MAPE 4.9% (DATCOM's own method claims 5.9%); the growth of CN from 2 to 4 deg against Landrum & Babb (NASA TM-78813, Table I, M 1.6-4.63) within 0.03 at each Mach. Landrum's level at M 1.6-2.96 is 10-14% below DATCOM reference 28's similar body, which the model matches; that level is not gated.

#### 9b. Fin CNa (`FinSetCalc.java`, `SupersonicFinLift.java`)

**Panel lift.** The normal force on a thin panel is the pressure difference between its faces. With Busemann's `Cp = K1 eta + K2 eta^2 + C3 eta^3` on each face:
```
CN = Cp(alpha) - Cp(-alpha) = 2 K1 alpha + 2 K3 alpha^3          (K2 terms cancel)
K1 = 2/beta
K2 = ((gamma+1) M^4 - 4 beta^2) / (2 beta^4)
K3 = (C3,shock + C3,isentropic)/2 = C3 - D/2
C3 = ((gamma+1) M^8 + (2 gamma^2 - 7 gamma - 5) M^6 + 10 (gamma+1) M^4 - 12 M^2 + 8) / (6 beta^7)
D  = (gamma+1) M^4 ((5 - 3 gamma) M^4 + (4 gamma - 12) M^2 + 8) / (48 beta^7)
```
The linear part is Ackeret's 4/beta lift slope (NACA Report 1307; NASA TM X-653 eq. 8). Barrowman's `K1 + K2 alpha + K3 alpha^2` is the windward face alone, half the panel lift; this error was shared by upstream OpenRocket. Barrowman's K2 was half of Busemann's, and his K3 omits the -12 M^2 term and the shock entropy term D; twice it exceeded the exact cubic coefficient by 60% at M 1.5, 13% at M 2 and 3% at M 3. K2, C3 and D are the Taylor coefficients of the exact oblique-shock and Prandtl-Meyer pressures of NACA Report 1135, recovered within 0.3% at M 1.3-6; a flat plate matches exact shock-expansion theory within 0.15% at 5 deg and 3% at 10 deg (M 1.5-4) (`BusemannThicknessLiftTest`). Above M alpha ~ 1 the third-order series is outside its range (hypersonic similarity).

**Thickness lift** (switch `secondOrderFinThicknessLift`, ON). On a section whose faces are inclined by theta_s to the chord, the K2 terms leave `4 K2 theta_s alpha`; integrated over the chord, `4 K2 alpha (t_TE - t_LE)/(2c)`, zero for closed sections and positive for sections that open to a blunt base (Busemann 1935, *Luftfahrtforschung* 12; Liepmann & Roshko 1957). On the Basic Finner's wedge section second-order theory is within 0.4-1.2% of exact shock-expansion lift (Ackeret alone 9-18% low).

**Finite panel** (switch `finitePanelSupersonicLift`, ON). K1 is multiplied by the linear-theory lift ratio of the finite trapezoidal panel pair, `beta CNa / 4`, tabulated over beta A (0.25-20; beta A = 0 is the slender-wing limit pi A/2, Jones, NACA Report 835), A tan(Lambda_LE) (0-8) and taper ratio (0-1) -- the parameters of the DATCOM 4.1.3.2-56 charts -- and interpolated linearly in H = F / R(beta A), R = x/sqrt(1+x^2), x = pi beta A/8, which is exact in the slender limit. The table comes from a steady Mach-box lifting-surface solver (Pines, Dugundji & Neuringer, *J. Aero. Sci.* 22, 1955; Zartarian & Hsu, WADC TR 56-97) in the test sources (`MachBoxWingLift`, regenerated by `SupersonicFinLiftTableGenerator`): diaphragm phi = 0 and wake phi_x = 0, Richardson extrapolation over box sizes, swept-back trailing edges solved in reversed flow. It includes tip Mach-cone relief, subsonic leading edges and the slender-wing limit, and replaces the earlier delta-wing leading-edge ratio (Stewart 1946; Puckett & Stewart, NACA TN 1424), which was exact only for delta panels. Trailing edges swept far inside the Mach cone (A tan Lambda_TE > 4) are read at 4.

Validation (`MachBoxWingLiftTest`, `SupersonicFinLiftTest`): Bonney's rectangular wing at beta A 1-5 exact; Puckett & Stewart deltas within 0.13%; slender-wing limit within 1%; DATCOM 4.1.3.2 sample-problem chart readings within 2% on 7 of 8 wings (+7% where three charts are interpolated), where the two-dimensional slope was off by -6% to +113%.

**Transonic bridge (M 0.9 to the linear-theory anchor; switch `transonicFinLiftAnchor`, ON):** cubic Hermite between the Barrowman subsonic value at M 0.9 and the supersonic value at the Mach number where the section's transonic similarity parameter K = (M^2 - 1)/(t/c)^(2/3) reaches 2, matching value and slope (including the alpha terms); t/c is floored at 0.02 and the anchor capped at M 1.5 (Barrowman's original end point; the switch off restores it). NACA Report 1253 (McDevitt; 22 rectangular wings, NACA 63A sections, A 0.5-6, t/c 0.02-0.10) correlates the measured lift-curve slopes in K and A (t/c)^(1/3): its curves end at K = 1, the transonic hump of the larger A (t/c)^(1/3) is over by K = 1-2, and at sonic speed slender-wing theory (the limit of both Barrowman's formula and the finite-panel table) holds for A (t/c)^(1/3) < 1. Anchor M 1.07 for t/c <= 0.02, 1.17 for the Basic Finner (t/c 0.08). Below M 0.9 fin CNa is exactly Barrowman. With the finite-panel slope the transonic-similarity override of 9d is not applied: the finite-panel slope already has Spreiter's similarity form (NACA Report 1153) and tends to pi A/2 at M → 1.

**Validity of the Busemann terms near M 1** (same switch). Busemann's coefficients are the Taylor coefficients of the oblique-shock pressure in the deflection, and the shock polar has a square-root branch point at the detachment deflection delta_max(M) (NACA Report 1135), so the series converges only below it; K2 and K3 also grow as beta^-4 and beta^-7. The cubic term K3 alpha^2 is weighted by 1 - smoothstep(2 alpha/delta_max - 1) (full below half the detachment angle, zero at it). The second-order thickness lift needs an attached leading-edge shock: it is zero up to the shock-detachment Mach number of the section's face angle (M 1.12 for the Basic Finner's 2.3 deg wedge), faded in (smoothstep) to full at M 1.5, the end of Barrowman's transonic band, and also limited by the series weight. Validation: Basic Finner transonic range shots (`StaticMarginValidationTest`) -8.0/-4.0/+3.3/+2.3/+13.2/+9.9% at M 1.056/1.058/1.116/1.254/1.33/1.38 (bridge onto M 1.5: -17.4/-13.9/-10.3/-5.7/+9.0/+7.8%; mean 6.8% vs 10.7%), Table IX zero-alpha MAPE 7.6 → 6.2%, at the range yaw 4.8 → 3.6% (M 1.08: -13.1 → -0.2%); Report 1253 Fig. 4 single-fin slopes of 13 of its wings over K = -5.9..0.9 (`TransonicFinLiftReport1253Test`): MAE 7.9% (bridge onto M 1.5: 7.8%), worst -22% (the lowest aspect ratios, whose measured slope rises 10-20% above slender-wing theory near M 1 under both bridges).

**Local flow.** CNa, SBLI and CP are evaluated at `M + w (M_panel - M)` with `w = smoothstep(|M_panel - M| / 0.1)`:
- The panel Mach (switch `planformStationMach`, ON) carries the shock-geometry surface Mach over the planform along the Mach lines x = xi + beta y, with the axisymmetric decay (r_b/(r_b + y))^(1/2) (Whitham 1952, F(x - beta r)/sqrt(2 beta r); the axisymmetric term of the characteristic relations of NACA Report 1135), averaged by area over 12 span bands; each band's chord is integrated exactly over the piecewise-linear station Mach (`ShockGeometry.surfaceMachPerturbationIntegral`), so the result is continuous as body waves sweep the panel. At the root it returns the surface value. Fins on pods read the main-body station at their root (Known limitations).
- Between M 1 and 1.3 the station correction is faded in by a smoothstep (zero slope at M 1), after dividing out the pre-pass's near-sonic blend. Just above M 1 the march starts from sonic flow at the first convex turn, so the unblended station Mach behind a nose or reducer is already that of a fully expanded stream; measured transonic flows instead show the local Mach number frozen near M 1 (Bryson, NACA TN 2560 and Report 1094). M 1.3 is where the other transonic hand-overs end. This is a blend width, not a law (`FinLocalMachTransonicFadeTest`).
- The body-surface dynamic-pressure ratio is not applied: the pre-pass describes the stream tube at the body surface (the entropy layer behind a shoulder), while most of the span lies outside it.

**Large incidence.** Fins and tube fins use the effective incidence min(alpha, pi - alpha, stall angle): their attached lift returns to zero in axial reversed flow (alpha = 180 deg), as the bodies' sin alpha terms already did. Nothing changes below 160 deg.

**Roll damping** uses the same two-face, finite-panel sum; the transonic value interpolates linearly between the subsonic branch at M 0.9 and the supersonic branch at M 1.5, so it is continuous at both ends. Mach-cone effective span `min(span, c_root sqrt(M^2 - 1))` supersonically.

**Validation** (`StaticMarginValidationTest`, `NasaTmX653K1FloorTest`, `FinCNaMachContinuityTest`):
- Basic Finner (ADA636861 Table IX, eight multiple-fit groups, M 1.08-4.30): MAPE 6.2% as a zero-alpha slope (7.6% before the transonic anchor). The range reductions held the cubic normal force at zero, and the mean squared yaw is 0.7-1.9 deg^2 below M 3.2 but 10 deg^2 (3.2 deg rms) at M 3.73 and 4.30, so the like-for-like quantity is the secant CN(a)/a at a = sqrt(DBSQ) (Murphy, BRL Report 1216): MAPE **3.6%** (-0.2% at M 1.08, +4.5% at M 1.29, -8.0% at M 2.38, -5.3..-0.4% elsewhere; 4.8% before the transonic anchor). The six transonic single shots: -8.0/-4.0/+3.3/+2.3% at M 1.056/1.058/1.116/1.254, +13.2/+9.9% at M 1.33/1.38 (before: -17.4/-13.9/-10.3/-5.7, +9.0/+7.8%).
- Arcas (NASA TN D-4014 configuration 1, re-digitized from figs. 5b and 7), M 1.8-4.63: CNa MAPE **5.0%**, xCP MAE 0.69% of length (2-D slope: 11.5% and 2.06%). The repository CSV `paper/data/csv/arcas_wind_tunnel_combined_2026_05_02.csv` has supersonic CNa about half the plotted slopes and xCP off by up to 3% of length; `StaticMarginReferenceData` holds the re-digitization.
- NASA TM X-653, sharp-fin increment `N_B C F_S - N_B C` (figs. 11a, 3a): 1.726 vs 1.47 /rad at M 4.06 (+17.4%, outside the ±15.6% reading uncertainty there), 1.277 vs 1.15 at M 5.82 (+11.1%, within ±19.9%); gate ±20%. The forebody is subtracted, so this does not check the nose-cylinder lift.
- Continuity: 16 swept-fin configurations, M 0.1-8 in steps of 0.005, every step below 2% (gate).

#### 9c. Fin-body interference (`PittsNielsenKaattari`, `FinSetCalc.computeFinBodyInterference`)

NACA Report 1307 (Pitts, Nielsen & Kaattari):
- **Below M 0.8:** Barrowman's `1 + tau`, `tau = r/(s + r)`, exactly as upstream.
- **Above M 1.2:** the slender-body `K_W(B)` (eq. 18, recommended at every speed) plus the body carry-over `K_B(W)`: the slender-body value (eq. 21) where the eq. 22 parameter `beta A (1 + lambda)(1/(beta m) + 1)` is below 4, the report's planar-model supersonic carry-over (eq. 23 for supersonic, eq. 25 for subsonic leading edges, integrated numerically in `supersonicCarryOver`) above 5, smoothstepped between and faded in over M 1.0-1.3 (the report and DATCOM 4.3.1.2 use slender-body theory transonically). The carry-over region is cut at the actual body end (active stages only; fins on a pod or side booster use their own body), including a root chord that overhangs the body end, so the long-afterbody and no-afterbody cases (eqs. 24/30) are its two limits; it acts at its own centroid.
- **M 0.8-1.2:** smoothstep blend, so CNa and CP are C1 in Mach.

The numeric integral matches the closed forms eqs. 24 and 26 to 0.2% (`SupersonicCarryOverTest`). For the seven fins-at-the-base combinations of the report's Table II (45 deg delta at M 1.2-1.7; NAVORD 1211 rockets at M 2.0; Langley 9-in. combinations at M 1.93), the truncated carry-over reproduces the report's K_B(W) and the build-up matches the measured combination lift with MAE 5.1% (bias -2.2%), against 10.1% with the slender-body carry-over (`NoAfterbodyCarryOverTest`). The report itself used the truncated value below its applicability-4 boundary; ORP still switches to the slender value there.

**Shape in Mach.** The total factor is Barrowman's 1 + tau to M 0.8, rises toward the slender-body (1 + tau)^2 by M 1.2, and falls where the planar carry-over takes over (parameter 4-5, M 1.1-2 for typical fin cans), whose K_B(W) is 35-75% below the slender-body value there. The rise is the subsonic parity floor (Barrowman leaves out the carry-over); the fall is the report's own switch from slender-body to planar theory. `SupersonicCarryOverTest` pins the shape (no rise above M 1.2, no step above 2% per 0.005 Mach, at most (1 + tau)^2 to a 1e-4 relative tolerance -- the planar with-afterbody carry-over may exceed the slender value, Report 1307 figure 5).

#### 9d. Transonic similarity override (`TransonicSimilarity.java`; only with `finitePanelSupersonicLift` OFF)

With the two-dimensional panel slope, fin CNa is collapsed onto a universal curve:
```
K_trans = (M^2 - 1) / (t/c)^(2/3)       freestream Mach, streamwise t/c (NACA Report 1153)
CNa_TS  = CNa_peak(A, t/c, Lambda_mid) h(K_trans)
```
CNa_peak is Helmbold-Diederich at beta = 0 with the mid-chord sweep (USAF DATCOM 4.1.3.2); h(K) is a monotone C1 cubic through a hand table (1.00 at K = 0, 0.70 at K = -2, 0.62 at K = 3) with no traceable source; the weight is onset (K -2..0) × decay (K 0..8) × Mach fade (M 0.9-1.3) × thickness fade (t/c 0.005-0.015). It only compensated the bridge onto the 2-D Ackeret value at M 1.5 and is not applied in production. `computeKTrans` also offers the sweep-normal form for infinite swept wings.

#### 9e. Fin CP

Upstream Barrowman: quarter chord to M 0.5, polynomial to M 2, `(A beta - 0.67)/(2 A beta - 1)` of the MAC above. That fit is meant for A beta of order one and above; below A beta = 0.84 it moves ahead of the quarter chord and is singular at 0.5. As A beta → 0 supersonic linear theory reduces to the Mach-independent slender-wing theory (Jones, NACA Report 835), so the CP is held at the quarter chord below A beta = 0.84, where the formula equals 0.25 (continuous in Mach). The finite-panel lift does not move the CP; the linear-theory CP of low-aspect-ratio panels with tip relief is not modelled.

### 10. Dynamic stability (`BarrowmanStabilityCalculator.java`)

#### 10a. Pitch and yaw damping

**Applied model:** linear damping `Cm = (Cmq + Cm_alpha-dot) q d / (2V)` about the CG, for pitch and yaw (equal for an axisymmetric body), applied to the body angular rate as in the 6-DOF projectile model of McCoy, *Modern Exterior Ballistics*, Ch. 9. Up to M 0.8 (unchanged):
```
Cmq = Σ components: -2.0 CNa_comp arm^2 / d_ref^2,     arm = xCP_comp - xCG
Cm_alpha-dot = 0.4 Cmq                                  (heuristic, no source)
```
**Supersonic linear theory (switch `linearTheoryPitchDamping`, ON), fully from M 1.1, blended in by a smoothstep over M 0.8-1.1:**
```
fin instance:  Cmq          = -2 CNa (l/d)^2 + 2 CNa (c_r/d)^2 (T_q0 + P_L x_p')
               Cm_alpha-dot =                  2 CNa (c_r/d)^2 (-P_M + A^2 G_M + (P_L - A^2 G_L) x_p')
               x_p' = x_p - x_cp,model + x_cp       (pitch centre measured from the strip term's CP)
body tube:     Cmq and Cm_alpha-dot each gain  J = -4 (S_c / S) ∫ S (x - xCG) dx / (A_ref d^2)
               S_c = A_ref Σ CNa(body ahead) / 2, held to [0, S]   (cross-flow area of the forebody lift)
noses, transitions, other components: the strip term; other components keep Cm_alpha-dot = 0.4 Cmq
```
x_p is the CG in root chords behind the fin root leading edge, CNa the fin's own slope (interference included), A the aspect ratio of the two panels. T_q0, P_L, P_M, G_L, G_M (`SupersonicFinDamping`) are lifting-surface integrals of linear theory tabulated on the lift table's grid (beta A, A tan(Lambda_LE), taper): the pitch-rate term is the steady solution for a downwash varying along the chord, the alpha-dot term the first-order frequency term of the unsteady potential equation, `phi = S[W] f + (M^2/(V beta^2)) (S[xW] - x S[W]) f'`, both from a Mach-box solver (`MachBoxWingDamping`, test sources). In two dimensions the alpha-dot term is the classical lift lag `C_L,alpha-dot = -2/beta^3` per alpha-dot c/V (Garrick & Rubinow, NACA Report 846): for an aft fin a destabilising Cm_alpha-dot that grows as M → 1 and is relieved by the tips. The fin terms are evaluated at max(freestream Mach, 1.1): the station-Mach correction of 9b can move a fin's local Mach several times faster than the freestream near M 1.05, and the lift-lag terms vary as 1/beta^2. The body-tube term is the slender-body apparent mass (Munk; Bryson 1953), the quasi-cylindrical result at any Mach where the incidence varies slowly against beta r; for noses exact cone theory (Tobak & Wehrend, NACA TN 3788) falls to 0.6 of the slender value by beta tan(theta) = 0.4, so noses keep the strip term alone. Two consistency conditions keep the sum damping (fuzz round 8). (1) The pitch-rate terms are a quadratic in x_p, negative for every pitch centre (largest value T_q0 + P_L x_cp + P_L^2/4 < 0 at every table node, `SupersonicFinDampingTest`): about the pitch centre the q moment is minus the pressure drag of the planform cambered to the downwash q (x - x_p), which linear theory makes non-negative (reverse-flow theorem, Heaslet & Spreiter, NACA Report 1119; R. T. Jones, J. Aeronaut. Sci. 18, 1951). That holds only with the strip term at the planform's own linear-theory CP x_cp (now tabulated as `XCP`); the strip term uses the fin's modelled CP (Barrowman's mean-chord CP with the body carry-over), up to 0.3 root chords away for free-form and elliptical fins read as taper-0 trapezoids, and with x_p measured from the leading edge the cross term turned fins that straddle the CG anti-damping near M 1.1 (seed 25003295: Cmq +1.76 at M 1.100). The chord terms therefore take x_p' , the pitch centre's distance from the modelled CP. (2) Half of the cylinder term, -((x_1 - x_m)^2)/2 per unit S, is the reaction to the lift of the forebody ahead of it; by Munk's momentum theorem the cylinder carries the cross-flow mass that lift generated, rho A_ref CNa_fore / 2, not rho S. With rho S a blunt-truncated nose (whose flat face carries no lift in the model) left the tubes ahead of the CG anti-damping at any supersonic Mach, and once the fin damping had fallen as 1/beta the rocket's Cmq turned positive (seeds 26008857 at M 6.45, 25042221 at M 9.48). With a pointed nose S_c = S and nothing changes. The former transonic augmentation `1 + 2.5 exp(-((M-1)/0.15)^2)` (3.5x at M 1, no source) stays removed. The derivative is accumulated per instance in the normal-force pass. The arm is measured from the pitch centre, which the stepper sets to the current CG; upstream never set it, so its heuristic (and the linear model when first tried) measured arms from the nose tip, which made the linear model 2-5 times too strong and light separated stages stiff for the explicit stepper. Switching between the linear model and the heuristic moves the SimVReal MAE by less than 0.1 point.

**Fallback:** upstream's quadratic heuristic `3 mul (q/V)^2` is used only where no derivative is defined (no component has positive CNa away from the CG, or a listener supplied the forces). `mul = 0.275 d_mean (x_cg^4 + (L - x_cg)^4) + 0.6 Σ(min(N,4) A_fin |x_fin - x_cg|^3)`, divided by `A_ref d_ref`; the moment is limited to the static moment magnitude; yaw damping is limited by `hypot(Cm, Cyaw)`.

**Stiffness:** the damping decays lateral rates at `lambda = |Cmq + Cm_alpha-dot| q_dyn S d^2 / (2 V I_long)`. RK4 and RK6 limit the step to 1/lambda; the minimum step is 1/20 of the configured step, and if it still exceeds 1/lambda the applied damping is reduced to `lambda dt_min = 1` (`DAMPING_STEP_LIMIT`; RK4 amplification 0.375 vs exact exp(-1)). Neither bound is reached on the corpus or the example rockets with CG arms; `RotaryDampingTest` exercises it with a listener-imposed derivative.

**Data:** `TYPE_PITCH_DAMPING_MOMENT_COEFF` and `TYPE_YAW_DAMPING_MOMENT_COEFF` hold the moments as applied; `TYPE_PITCH_DAMPING_DERIVATIVE` (`Cmq+Cmα̇`) holds the derivative as applied, including the stiffness cap, and is NaN where the heuristic stood in, under recovery and on the ground.

**Consequences:** the linear damping holds a trim angle of attack proportional to the gravity-turn rate, so the rocket lags its flight path slightly and turns over further at apogee. The pods of the example "Pods--powered with recovery deployment" are statically unstable on their own and now diverge after separation, as an unstable body must; a separated stage or pod set that tumbles under thrust tumbles with the warning "Stage began to tumble under thrust" instead of aborting (only the rocket's own branch aborts, as upstream).

**Reference: the planar derivative, not the free-flight fit.** The equations of motion apply the damping as a quasi-steady derivative of the body rate, so the model targets the derivative of a planar pitching motion, which planar-pitching CFD computes directly. A free-flight range reduction fits one linear coefficient to the measured epicyclic (coning) motion, so it also carries the effects of that motion and of nonlinearity. For the Basic Finner the two kinds of reference agree from M 1.8 up (the ARL-TR-6725 planar CFD lies within 1-27% of the ADA636861 multi-fit groups, 12% on average), but at M 1.05-1.12 the range data lie about 30% below the planar CFD and only the lunar-coning CFD of the same report reproduces them (M 1.08: coning -319, range -322, planar -478). The model sits 10-18% above the planar CFD there and so 40-86% above the range data. `BasicFinnerPitchDampingReferencesTest` reports both comparisons per Mach, each with its own error and gate (the gate locks the measured value plus a small margin):

| Basic Finner, CG 5.5 cal | Points | MAPE | Gate |
|---|---|---|---|
| Range data, per shot (ADA636861 Tables VII-IX, quality ok) | 47 | 20.1% | 21.0% |
| Range data, multi-fit groups (Table IX) | 8 | 16.4% | 17.5% |
| Planar-pitching CFD (ARL-TR-6725 Table A-1), M 0.5-4.5 | 13 | 9.1% | 10.0% |
| Planar-pitching CFD, M >= 1.1 | 9 | 11.2% | 12.0% |
| M 1.05-1.26, range data | 9 | 60.0% | 62.0% |
| M 1.05-1.26, planar CFD (M 1.08, 1.11) | 2 | +10.0%, +18.4% | max 20% |

| Mach (Table IX group) | Range | Model at range yaw | vs range | Planar CFD (interpolated) | vs planar CFD |
|---|---|---|---|---|---|
| 1.077 | -322 | -534 | +65.5% | -479 | +9.5% |
| 1.293 | -487 | -575 | +18.0% | -440 | +30.1% |
| 1.832 | -378 | -380 | +0.6% | -368 | +3.0% |
| 2.375 | -307 | -307 | +0.3% | -302 | +1.5% |
| 2.718 | -336 | -277 | -17.5% | -272 | +1.4% |
| 3.147 | -260 | -248 | -4.7% | -241 | +2.5% |
| 3.734 | -240 | -223 | -7.2% | -207 | +5.8% |
| 4.300 | -247 | -205 | -17.2% | -181 | +11.0% |

The difference matters little for apogee: `PitchDampingApogeeSensitivityTest` (diagnostic) cuts the applied damping to the range level (x 0.60, the range/model ratio at M 1.077) and moves the apogee of the 11 SimVReal flights that pass M 1.05 by at most 0.015% when the cut is applied at M 1.0-1.3, and by at most 0.16% (mean 0.02%) when it is applied at every Mach. It is a known limitation for dynamic-stability studies near M 1.1 (decay of the pitching motion, coning), where the model gives 1.4-1.9 times the free-flight damping.

**Validation:**
- `MachBoxWingDampingTest`: the Mach-box derivatives of rectangular wings against Harmon's closed forms (NACA Report 925, Table II: C_m,q, C_Z,q, C_m,alpha-dot, C_Z,alpha-dot about the midchord, A 1-4, B 0.5-2) within 0.1%; `SupersonicFinDampingTest`: the interpolated table against Harmon between nodes within 2% and against fresh Mach-box solutions within 1%.
- `DynamicStabilityBenchmarkTest`, `BarrowmanCalculatorConsistencyTest`: up to M 0.8 the applied Cmq equals an independent strip-theory recomputation; from M 1.1 it equals the strip sum plus an independent recomputation of the fin and body-tube terms.
- `BasicFinnerPitchDampingReferencesTest`: the range data and the planar-pitching CFD side by side per Mach, with separate errors and gates (tables above), and a check on the references alone: planar CFD +48% on the range at M 1.08, coning CFD within 3%, planar CFD and range groups within 15% on average from M 1.8.
- `BasicFinnerCmqBenchmarkTest`: MAPE **20.1%** against ADA636861 Tables VII-IX (47 quality-filtered points, evaluated at each shot's rms yaw sqrt(DBSQ); 19.7% at zero yaw; gate 21%), was 34.3%. Table IX groups +66% (M 1.08), +18% (1.29), +0.6, +0.3, -17.5, -4.7, -7.2, -17% (M 1.83-4.30). M 1.05-1.25 stays +38..+87% high; there the range data lie below every linear result, including the planar-pitching CFD (next item, -478 at M 1.08 against the range's -322), which only lunar-coning CFD (-319) reproduces.
- `BhagwandinSahuCmqComparatorTest` (planar-pitching CFD, ARL-TR-6725, A = 0.25 deg): ANF at M >= 1.1 MAPE 11.2% (was 29.4%; +13..+30% at M 1.1-1.5, -8..+13% above), AFF 11.8% (was 9.8%; +16..+19% at M 1.1-1.5); all Mach ANF 9.1% (24.2%; +10% at M 1.08, was +38%), AFF 14.6% (15.7%; -22..-27% at M 0.6-0.8 as before).
- `SznajderCmAlphaDotComparatorTest`: the split. Forced-oscillation CFD of the Basic Finner (Sznajder 2025, Fig. 6, CG 6.1 cal) has Cm_alpha-dot +118 / +60 / +10 at M 1.1 / 1.3 / 1.5 and -10..-25 above M 1.7; the model +95 / +44 / +14 and -4..-9 (the heuristic 0.4 Cmq gave -190..-60).
- `TobakCmqBenchmarkTest`: against Tobak & Wehrend's 10 deg cone, -29% at M 1.5, -15% at M 2, +4% at M 3, +20% at M 5 (gate ±35%; noses carry the strip term only). Tobak's derivatives are per q L / V with reference L; ORP's per q d / (2V) with reference d, so Cmq_d = 2 (L/d)^2 Cmq_L. The stub body is 1 mm because Tobak's results are for an isolated cone.
- `RotaryDampingTest`: flight damping is linear in the body rates and taken about the CG.

#### 10b. Roll damping

Analytical integral of `c(y) (r+y)^2 dy` over the fin span (2.0% agreement with the closed-form integral); see 9b for the supersonic and transonic forms.

#### 10c. Magnus effect

Uncited heuristic: `Cy_pa = -(2/3) 0.3 CNa_total`, acting at the overall CP. It only sets the order of magnitude and sign; a validated method (e.g. McCoy, *Modern Exterior Ballistics*, Ch. 10) would replace it. The 0.3 body fraction lies within the 0.3-0.8 range measured by Platou (BRL 1193, 1963). Applied in RK4 and RK6, stored as `TYPE_MAGNUS_SIDE_FORCE`.

#### 10d. Vortex asymmetric side force

Body-fixed forebody vortex side force, after the trends of Ericsson & Reding (AIAA PAA Vol. 104, 1986) and Champigny (AGARD CP-536, 1994):
```
Cy = 0.20 CN_forebody f(alpha) f(spin) sin(theta)
```
CN_forebody is the nose plus the first 2 reference diameters of body; f(alpha) smoothsteps in from 20 to 40 deg and out from 60 to 80 deg; f(spin) smoothsteps out over p d/(2V) 0.005-0.02; theta is the crossflow direction in body coordinates, so the force is deterministic and averages to zero over a roll revolution. Paul & Wedemeyer (EOARD-TR-82-7, 1982) give a bare-body CY/CN of 0.52; Kv = 0.20 implies 62% fin suppression, within the 40-70% expected.

#### 10e. Gyroscopic term

The rigid-body term `omega × (I omega)` (Goldstein, *Classical Mechanics*, 3rd ed., Sec. 5.6) is applied at every dynamic pressure, with a precession step bound, in RK4 and RK6 (RK6 shares the RK4 rotational dynamics). It changes no corpus apogee and no example apogee by more than 0.1 m; a spinning ballistic descent stays bounded (`GyroscopicCouplingTest`).

### 11. Shock-boundary-layer interaction (`FreeInteractionSBLI.java`)

Free-interaction theory (Chapman, Kuehn & Larson 1958, NACA Report 1356) at fin roots: critical pressure coefficient `Cp_critical = 3.5 sqrt(Cf_local / sqrt(M^2 - 1))`; separation ramped in (smoothstep) as `Cp_shock / Cp_critical` goes from 1 to 1.25, and by Mach over M 1.2-1.4 (fin local Mach); effective chord `max(c - L_sep, 0.1 c)` scales fin CNa. SBLI pressure drag is disabled (the interaction height is O(10) momentum thicknesses; full span overestimates drag 5-20x). Because L_sep can exceed the chord, the model can remove up to 90% of a thick fin's CNa; this matters only for t/c above about 15%.

### 12. Aeroelastic coupling (`AeroelasticModel.java`) -- inert

`Q_THRESHOLD = +Infinity`, so the effectiveness reduction never runs. The thin-rectangle torsional stiffness formula underestimates real fin stiffness, and `FinSetCalc` passes a spanwise arm where the model needs the chordwise elastic-axis offset.

### 13. Plume-induced separation (`PlumeModel.java`) -- inactive

`FinSetCalc` reduces fin CNa when `FlightConditions.isPlumeActive()`, but no simulation code sets the plume state.

### 14. Tube fins, rail buttons, launch lugs and protuberances

- **Tube fins:** upstream's drag model at every Mach (interior Darcy-Weisbach friction, `0.7 (stag + base)` on the wall annulus, plus the interstice); the supersonic Ackeret outer term was dropped (a constant-thickness wall has no wedge drag). `KantrowitzLimit` is reference-only; its function is `(A*/A)/(p02/p01)`. **CP:** upstream defines a planar-fin CP polynomial for M 0.5-2 but never computes its coefficients, so the tube CP sat at the leading edge from M 0.5 to 2. The CP is now the quarter chord to M 0.5, the half chord (Ackeret; a ring wing has no tips, so the planar tip-loss fit does not apply) from M 2, and a C2 smootherstep between. This is the one allowed subsonic stability difference.
- **Rail buttons:** the face coefficient in a uniform stream is upstream's Gowen & Perkins cylinder Cd times the stagnation factor below M 0.8 and the shock/expansion front-minus-rear Cp from M 1.1 (pitot Cp on a detached front face), smoothstepped between. With `railButtonBoundaryLayerImmersion` (ON) that coefficient is integrated over the 1/7-power turbulent boundary layer at the button station (Crocco-Busemann temperature, Van Driest II thickness): a protuberance inside the layer feels the layer's dynamic pressure (Hoerner 1965 p. 5-6 Eq. 9, q_eff/q ~ 0.75 (h/delta)^(1/3)). This replaces upstream's mean Mach of a linear profile, which gave a low-profile button q_eff/q ~ 0.01 instead of ~0.5, and the boundary-layer-free supersonic model (drag ~40% too high). Hoerner p. 20-14's free-flight forward steps at M ~1.5 (CD 0.75 on the face vs 1.6 in uniform flow) match the immersion estimate; the rivet heads on the same page (CD 2.0) do not, and Hoerner calls that value high.
- **RASAero launch shoes and protuberances** import as frontal-area-equivalent rail buttons and are written back on export. The former zero-drag override for low-profile rail guides (h/d < 0.55) is gone; it had no data behind it.
- **Launch lugs:** upstream's tube model. RASAero II is about 10 times higher; no measured data were found to support either.

### 15. Propulsion and simulation-level models

**Pressure thrust.** With a known nozzle exit area the thrust is the curve plus `(p_ref - p_amb) A_e` per nozzle (Sutton & Biblarz Eq. 2-14), computed in the shared stepper class (`AbstractSimulationStepper.calculateThrust`), so RK4 and RK6 apply the same correction (`PressureThrustSteppersTest`). p_ref is the launch-site pressure. `thrustCurveSeaLevelReference` (OFF) takes 101325 Pa instead, as RASAero II does ("RASAero II assumes the thrust curve in the rasp.eng file is a sea level thrust curve", Users Manual p. 93); a curve actually holds the pressure thrust of its own test stand, which motor files do not record. With it on, SimVReal MAE rises 5.47 → 6.01% (AeroPac 104K +3.6 → +8.8%, Qu8k +10.5 → +15.5%, Proteus 6 +3.3 → +7.2%, Kinsel +13.1 → +15.6%). The pressure thrust is the largest single contributor to how high the supersonic corpus flights fly (switching it off entirely moved AeroPac from +12.1 to -1.6% on an earlier model), but it is correct physics and RASAero II applies a larger correction.

**Skin temperature** is integrated with the trajectory (Section 6b).

**Tumble detection.** Past the stall angle the engine judges the rocket by the recorded moment about the CG, `Cm_cg = CN (x_cp,eff - x_cg)/L` (stable when Cm_cg and CN share a sign), not by the CNa-weighted CP, a small-angle quantity that keeps the fins' full lift slope although their force is capped at stall. The old comparison remains when |CN| < 1e-3. After rail exit, the crosswind exemption covers only the kinematic transient (AoA falling every step since rod clearance), so a finless rocket in a gusty crosswind is still reported as tumbling (`LaunchTransientTumbleTest`).

**Output sanitizer.** The force coefficients are clamped only far beyond physical values, with ceilings that scale with the rocket: `CN <= max(100, 8 A_side/A_ref)` (no section exceeds a force coefficient of about 2 on its own planform -- flat plate 1.2-2.0, Hoerner; cylinder <= 2.1, Gowen & Perkins NACA TN 2960; fin at stall 2 pi sin 20 deg = 2.1 -- fin-body interference at most doubles a fin's lift, NACA Report 1307, with a factor of two in hand); `Cm <= max(5000, CN_max L/d)`; CD bounded by the frontal stagnation-plus-vacuum value and a friction bound blended by sin^2 alpha into CN_max. A_side and the frontal area are summed over every aerodynamic instance of the active stages. A fixed ceiling of 100 had clamped physical broadside coefficients of long bodies.

**Determinism.** Every corpus flight is bit-identical across thread counts and evaluation orders: caches are keyed on exact input bits, per-component sums run in component-tree order, and corpus tests are seeded (`SimulationGoldenOutputTest`, `SimulationDeterminismTest`).

### 16. RASAero II import

The `.CDX1` importer reads, in addition to upstream's fields:
- **Launch site:** elevation, temperature and pressure, applied as in Section 1 (`rasaeroLaunchSiteAtmosphere`).
- **Nose:** `BluntRadius` as the nose tip radius (4c).
- **Fins:** Double Wedge, Hexagonal Blunt-Base and Single Wedge as HEXAGONAL with the edge geometry of the RASAero II Users Manual Figs. 14-15 (`FX1` leading bevel, `FX3` trailing bevel, trailing-edge thickness); Biconvex as AIRFOIL; `LERadius` as the leading-edge radius. Edge values that RASAero ignores for a section are not imported.
- **Surface finish:** "Smooth (Zero Roughness)" as zero roughness (6e).
- **Nozzle exit diameters** for pressure thrust and power-on base drag.
- **Launch shoes and protuberances** as rail buttons (14).

Every field is written back on export (CDX1 → ORK → CDX1 round trip) and saved to `.ork` only when stated. A RASAero import carries no wall material, so its skin is 2 mm laminate (6b).

### 17. Removed models

`TransonicAreaRule.java` and `RationalBlend.java` were never wired into the drag calculation and were deleted. The Dahlem-Buck nose override (`Cd_cone K_shape (3/f)^1.6`, `DahlemBuckShapeFactors.java`) was removed: its fixed shape factors stepped at n = 0.25/0.26 and did not scale with fineness. The drag-divergence estimate `Mdd = 0.95 - 0.15 sin(theta_tip)^0.4` was removed. The corpus-tuned `THICK_BL` base amplifier (up to x1.8, wrong sign) was replaced by 5c. The "Fix C" slender-body supersonic pressure drag (`SLENDER_BODY_K` 0.0025 above L/D 15) is off: it was sized to corpus residuals, and the source it cited (Hoerner 1965 Ch. XVII-XVIII) books the drag of a cylindrical body portion as skin friction only.

---

## Intentional subsonic differences from upstream

`SubsonicUpstreamParityTest` compares the fork with upstream `unstable` (6916993f8, identical aerodynamics to the fork's merge base) on 10 bundled example rockets and 3 programmatic ones at M 0.1/0.3/0.5/0.7/0.8 and alpha 0/2/8 deg. Stability must match exactly except the tube-fin CP and Cm from M 0.5 (Section 14). The drag-term allow-list below is the complete set of permitted differences; magnitudes are the pinned fork-minus-upstream deltas in `subsonic_fork_deltas.csv`, relative to the upstream term, at alpha 0.

| Component term | Reason (allow-list) | Active from | Range over the parity cases |
|---|---|---|---|
| NoseCone / BodyTube / Transition CDfriction | Hoerner Eq. 6-21 body form factor; Sutherland / ideal-gas Reynolds number | M 0 | +0.3% to +1% typical; +99% on the L/d ~ 1 "Base drag hack" rocket |
| Trapezoid / Freeform / Elliptical FinSet CDfriction | Fin Cf and roughness cut-off at the fin's own chord (6d); Hoerner Eq. 8-12 junction drag, floored at 0; Reynolds number | M 0 | +49% to +137% |
| TubeFinSet CDfriction | Own-chord friction; Reynolds number | M 0 | +50% |
| LaunchLug / TubeFinSet CDpressure | Interior Darcy-Weisbach loss sees the new Reynolds number | M 0 | -0.1% to 0% |
| RailButton CDpressure | Face immersed in the 1/7-power boundary layer (Hoerner p. 5-6 Eq. 9) instead of the linear-profile mean Mach; Reynolds number | M 0 | x4.6 to x21.7 |
| BodyTube CDbase | Finned-base augmentation (5e); zero below M 1.3 by default | M 1.3 | 0% (identical to upstream subsonically) |
| Transition CDbase | Viswanath boattail factor (5d) | M 0 | -33% |
| Trapezoid / Freeform / Elliptical FinSet CDbase | Blunt trailing edge as a planar base (Hoerner Eq. 3-39, TN 3548; 7j) | M 0 | -13% to +94% |

Resulting total CD at alpha = 0 (the same at every alpha, since no CN sin alpha term is added to CD):

| Rocket | M 0.3 | M 0.8 |
|---|---|---|
| A simple model rocket | +10.8% | +6.8% |
| Chute release | +16.1% | +11.7% |
| Pods--airframes and winglets | +13.0% | +7.6% |
| Three stage low power rocket | +22.1% | +12.8% |
| Two stage high power rocket | +13.8% | +10.5% |
| Clustered motors | +7.6% | +4.2% |
| Parallel booster staging | +14.2% | +9.7% |
| Simulation extensions | +9.9% | +6.2% |
| Tube fin rocket | +5.3% | +4.7% |
| Base drag hack (short-wide) | +21.7% | +8.7% |
| prog: cone-cylinder, 4 square fins | +9.8% | +5.7% |
| prog: ogive, 3 rounded fins | +13.4% | +7.0% |
| prog: flare-step-boattail | +0.8% | -2.5% |

The largest subsonic increases come from fin friction at the fin chord (6d) and the planar fin base (7j), both largest on small model rockets with fins at the base. (Until 2026-11 the corpus-sized finned-base augmentation added up to +98% to the body base drag subsonically; it is off.)

**Simulation-level differences that also act subsonically** (not covered by the parity table): power-on base drag during burn (5g), pressure thrust (15), linear pitch and yaw damping about the CG (10a), the gyroscopic term (10e), the forebody vortex side force above 20 deg alpha (10d), the Magnus heuristic, and the post-stall tumble criterion (15).

---

## Mach regime transitions

Most transitions are C1 (smoothstep or cubic Hermite). Discontinuities in Cd or CNa make the stepper oscillate or diverge near M 1. `DragMachContinuityTest` (CD every 0.01 Mach, M 0.1-6, three rockets; fails on any step > 3% of CD or isolated jump > 2%), `FinCNaMachContinuityTest`, `ShockGeometryContinuityTest` and the fuzz-campaign regression cases guard this.

| Transition | Region | Method |
|---|---|---|
| Beta factor | M 0.95-1.05 | Cubic Hermite matching value and slope |
| Skin friction, rough-wall floor | M 0.9-1.1 | Smoothstep from subsonic correction to Van Driest II |
| Base drag | M 0.85-1.5 | C1 polynomial, peak 0.25 at M 1.05, Hart anchor at M 1.3 |
| BL base factor | M 0.9-1.1 | Smoothstep ramp |
| Chapman laminar base | M 1.3-2.5 | Smoothstep from the turbulent law to Chapman |
| Boattail base relief | M 1.3-1.5 | Smoothstep from the Viswanath factor to the wake-closure ratio |
| Finned-base augmentation | M 0.2-0.8-1.3, 3+ | **Piecewise linear** (continuous, slope kinks); rounded-fin scale smoothstep M 1.2-1.4 |
| Finned-base trailing-edge law (off) | M 1.3-1.5 | Smoothstep hand-over from the constant |
| Power-on base drag | Thrust level | Smoothstep in T/(0.15 T_max) |
| Planar fin base | M 0.95-1.3 | Smoothstep of the boundary-layer dependence; monotone Hermite R(M) |
| Fin wave drag | M 0.8-1.2 | Similarity flank (C1 sonic fairing) to M 1, cubic Hermite to the supersonic value at M 1.2 |
| Fin edge-sonic bands | Per edge, to shock attachment | Moving average in beta, window fading C1 |
| Subsonic-edge face drag | M_n 0.85-1 | Smoothstep |
| Hexagonal LE bluntness | M_n 1.0-1.15; theta_max to 1.2 theta_max | Smoothstep ramps |
| Stated LE radius; nose tip radius | M_n 0.8-1.0; M 0.8-1.0 | Smoothstep |
| AIRFOIL nose radius (off) | M 0.8-1.0 | Smoothstep from upstream's cylinder |
| Afterbody wave drag | M 0.91-1.2 | Cubic from zero to DATCOM Fig. 4.2.3.1-26's M 1 value with its slope, then that chart's development to M 1.2 |
| Fin CNa | M 0.9 to (M^2-1)/(t/c)^(2/3) = 2 (M 1.07-1.25) | Cubic Hermite (value and slope) onto the finite-panel slope |
| Fin Busemann thickness lift | Shock attachment of the face angle to M 1.5 | Smoothstep; K3 by alpha/delta_max |
| Pitch damping | M 0.8-1.1 | Smoothstep from strip sum + 0.4 Cmq to supersonic linear theory |
| Fin-body interference | M 0.8-1.2 | Smoothstep from 1 + tau to K_W(B) + K_B(W) |
| Supersonic carry-over | eq. 22 parameter 4-5; M 1.0-1.3 | Smoothstep weights |
| Nose-cylinder supersonic lift | M 1.0-1.2 | Fade in, slender-body value at beta = 0 |
| Shoulder / step boundary-layer immersion | M 1.3-1.5 | Phase-in with the shoulder-curve hand-over |
| Transonic similarity (off with finite-panel lift) | M 0.9-1.3; K -2..0..8; t/c 0.005-0.015 | Smoothstep weights |
| Fin local Mach | M 1-1.3; abs(M_panel - M) 0-0.1 | Smoothstep weights |
| SBLI | M 1.2-1.4; Cp ratio 1-1.25 | Smoothstep |
| Fin roll damping | M 0.9-1.5 | **Linear** interpolation between branches (continuous) |
| Fin CP | M 0.5-2; A beta 0.84 | Upstream polynomial; quarter-chord hold below A beta 0.84 |
| Tube-fin CP | M 0.5-2 | C2 smootherstep from quarter to half chord |
| Nose wave drag | M 0.8-0.95 | Smoothstep from upstream's subsonic law to the Euler table |
| Shoulder and flare wave drag | M 1.3-1.5 | Smoothstep from TR-R-100 tables to the analytical curve |
| Boattail attached fraction | M 0.9-1.2 | Smoothstep from upstream's to attached up to 15 deg |
| Body crossflow lift | M 0.8-1.2 | Smoothstep from Galejs K = 1.1 to Jorgensen eta Cd_c |
| Boattail CNa fade | M 0.8-1.3 | Smoothstep to zero |
| Newtonian theory (shoulders, flares) | M 4.0-6.0 | Smoothstep from shock-expansion (not for cones) |
| Shock geometry | M 1.0-1.1 | **Linear** blend of station values toward freestream |
| Effective gamma | 300-600 K | Smoothstep phase-in, rounded floor at 1.3 |

---

## Model validity ranges

| Model | Valid range | Confidence | Notes |
|---|---|---|---|
| Barrowman CNa/CP | M < 0.8 | High | Matches upstream exactly |
| Supersonic fin CNa (finite panel, Busemann K1-K3) | M 1.5-8; data M 1.8-5.82 | High in M 1.8-5.82 | Arcas 5.0%, Basic Finner 3.6% at range yaw; TM X-653 +11..+17%; no data above M 5.82 |
| Transonic fin CNa bridge | M 0.9-1.25 | Moderate | Basic Finner shots -8% to +13%; Report 1253 wings MAE 7.9% |
| Fin-body interference | All Mach | Moderate | Report 1307 Table II 5.1% |
| Nose-cylinder supersonic lift | M 1.2 up, charted afterbody lengths | Moderate-High | DATCOM 4.2.1.1-B test data 4.9% |
| Taylor-Maccoll cone drag | M 1.3-10 | High | Exact for attached cones; curves held constant above M 10 |
| Euler nose drag | M 0.8-10, fineness 0.5-10 | High supersonic, Moderate transonic | Taylor-Maccoll 0.5%; RM A52H28 4.9% with laminar friction (M 1.24 +8% mean, worst +25%) |
| Second-order shock-expansion wave drag | M 1.5-10 | Moderate | Shoulders and flares; against Euler solutions of noses 28-31% high on tangent ogives at M 1.5-2 |
| Modified Newtonian | M 4-10 tabulated | Moderate | Shock-expansion shapes only. Cones: DTIC AD0487365 MAPE 14.7% to M 17.2 |
| Van Driest II skin friction (wall temperature) | M 1.1-9+ | High | Hopkins & Inouye 1971; TN 3391 within 10%; skin model assumes laminate for unknown airframes |
| Turbulent base pressure (Love fit) | M 1.5-4.5 | Moderate-High | TN 3393 3.5% (held out); extrapolates to vacuum above M 4.5 |
| Boattail base pressure (wake closure) | M 1.5-3.3, up to 15 deg | Moderate | Love 10.6%, worst +28% |
| Chapman laminar base drag | M 2.73-4.48 | High | TN 3393 laminar MAPE 4.4% |
| BL base factor | M > 1.1 | Low-Moderate | ESDU 77021 trend relative to an estimated calibration boundary layer |
| Viswanath boattail factor | M < 1.3 | Low-Moderate | Shape of the reviewed trends, not a fitted correlation; too little relief for long gentle boattails |
| Finned-base augmentation | M > 0.2 | Low; contradicted below M 1.3 | Corpus-sized except K = 0.55; Hart RM L52E06: fins lower the base drag 23% subsonic, ~10% at M 1.05-1.1; the model raises it 17-99% |
| Fin trailing-edge base (planar) | All Mach | Moderate supersonic, Low-Moderate subsonic | Report 1109 / TN 3548 / Love within 3-5% at M 1.3-3.1; subsonic level about half the straight-section flight data |
| Power-on base drag | During burn | Low-Moderate | Default A_e/A_b = 0.3 when the nozzle is unknown |
| Shock-geometry pre-pass | M 1.1-10 | Moderate | Axisymmetric core chain; recovery length capped at 2 diameters; over-expands behind blunt shoulders at low supersonic Mach |
| Body crossflow (Jorgensen) | M > 1.2 | Moderate | TR R-474 eta; cylinder Cd_c from TN 2960 / RM L54A14 |
| Fin wave drag (area rule, attachment band, face drag) | M 1.2-8 | Moderate-High | C.P. 313 within 3%; Report 1238 5.8%; RM L55D13 6.0%; TN 3650 13%; M_n >= 1.4 on thick wings 14% |
| Transonic fin wave drag | M 0.8-1.2 | Moderate | TN 3529 within 35%; TN 3650 and RM-10 rise timing |
| Afterbody wave drag | M 1.3-10 attached boattails up to 15 deg; transonic by chart | Moderate-High | DATCOM Fig. 4.2.3.1-65 2.6%; Report 1160 1.8%; held-out Euler solutions 6.9% |
| Pitch damping | M <= 0.8: heuristic; M >= 1.1: linear theory | Moderate supersonic, Low transonic | Basic Finner range 20% (+38..+87% at M 1.05-1.25); ARL-TR-6725 CFD 11% above M 1.1; Tobak cone -29..+20% |
| Magnus, vortex side force | -- | Heuristic | Order of magnitude and sign |
| Effective gamma | Stag. T 300-2500 K | Moderate | Used only in Newtonian Cp_max; no dissociation |
| Aeroelastic, plume models | -- | Inactive | Not applied in production |

---

## Calibrated and corpus-sized constants

These constants were fitted to a dataset or a single benchmark, or chosen by judgement. **None is externally validated as a physical quantity.** A benchmark that a constant was fitted to is marked *in-sample* in the [Validation summary](#validation-summary) and shows only the quality of the fit: `FINNED_BASE_K` (Basic Finner drag), `C_LAM` (TN 3393 laminar base), the base-drag transonic anchors (Hart RM L52E06), `HART_REFERENCE_CFB` (Hart configuration A, optional law), the transonic lift anchor (Report 1253 Fig. 4). The corpus-sized constants are off by default since 2026-11 (see [Model switches](#model-switches)); `CorpusSizedConstantAuditTest` (`-Pdiagnostics`) prints the corpus and the subsonic parity drag under each of their switches, and `CorpusSizedConstantSourcesTest` reproduces the external sources (Hart's finned/finless base ratio, Niskanen 2009 Eqs. 3.78/3.82, RASAero Table 1).

| Constant | Value | Where | Basis |
|---|---|---|---|
| `FINNED_BASE_K` | 0.55 | Finned-base augmentation | Basic Finner (ADA636861) ~50% at M 2; partly double-counts the now-charged fin trailing-edge base |
| `roundedFinnedBaseK` | 1.00 (0.70 on a sleeve) | Finned-base augmentation (**off**) | Corpus-sized (rounded-fin HPR flights); contradicted by Hart |
| `finCanSleeveBaseK` | 1.35 | Finned-base augmentation (**off**) | Corpus-sized (A-601 Kinsel); no source |
| Rounded-fin subsonic ramp | 0.95 at M 0.8, 1.15 low-subsonic boost | Finned-base augmentation (**off**) | Corpus-sized; no source |
| Four-fin subsonic ramp | 0.38 at M 0.8 | Finned-base augmentation | Corpus-sized; **off** |
| Fin-count saturation | 1.4, cap 1.25 | Finned-base augmentation (**off**; N/4 instead) | Chosen to keep the Basic Finner anchor while raising 3-fin airframes; no source |
| Finned-base Mach factor | 0 below M 1.3 (0.30 at M 0.8 with the subsonic switch), smoothstep to 1 at M 1.5, 3/M above M 3 | Finned-base augmentation | Onset from Hart (M 1.3) and Spahr & Dickey (M 1.5); 3/M chosen |
| `FINNED_BASE_TE_K` | 0.87 | Trailing-edge finned-base law (off) | Least-squares fit to Love RM L53C02 Fig. 33 |
| Laminar cap / haircut | f_lam <= 0.05, `1 - 0.6 f_lam` | Friction, non-perfect finish (**off**) | Corpus-sized; upstream is fully turbulent |
| `SLENDER_BODY_K`, L/D gate, cap, Mach bands | 0.0025, 15, 25; M 1.05-1.3 up, 3-5 down | Fix C (off) | Corpus-sized (Raven, Rabia, Kinsel residuals) |
| Base drag transonic anchors | 0.25 at M 1.05, 0.230 at M 1.3 | Base drag polynomial | Hart RM L52E06 (set slightly below Hart for C1 continuity) |
| `BASE_PRESSURE_DECAY`, `BASE_PRESSURE_MACH` | 0.4016, 0.6498 | Turbulent base pressure above M 1.5 | Least-squares fit to 33 points of Love, RM L53C02 Fig. 21; TN 3393 held out |
| Attached boattail angle | 15 deg | Boattail wave drag and base pressure | Steepest boattail of Love's data; not fitted |
| `MAX_INTERFERENCE` | 0.5 | Boattail wave drag | Judgement: bound on the forebody interference of linear theory |
| `C_LAM` | 1870 | Chapman laminar base | Fit to TN 3393 laminar points |
| `BL_REFERENCE_THETA_OVER_R` | 0.0165 | BL base factor | Estimated from the TN 3393 model geometry, not tuned |
| `HART_REFERENCE_CFB` | 0.0986 | Forebody-viscous base law (off) | The code's C_fB of Hart's body, not tuned |
| `DEFAULT_NOZZLE_AREA_RATIO` | 0.3 | Power-on base drag | Typical HPR motor assumption |
| `FULL_JET_THRUST_FRACTION` | 0.15 | Power-on thrust level | Judgement: jet present above 15% of max thrust |
| Viswanath shape constants | 0.5, 8 deg, 0.5 cal, 1-2 cal | Boattail factor | Shape of the Viswanath (1996) trends; not fitted |
| Skin laminate properties | k 0.35, c 1100, rho 1850; 2 mm for imports | Skin temperature | Representative E-glass/epoxy; assumption for unknown airframes |
| Afterbody dividing-streamline slope | 1/2 | Afterbody wave drag | Upstream's fully separated fineness-1 boattail; not fitted |
| `HEX_LE_MACH_FULL`, detach blend | 1.15, 1.2 theta_max | Hexagonal LE bluntness | Continuity, not a result |
| Face-drag fade | M_n 0.85-1 | Subsonic-edge face drag | Continuity device |
| Edge-sonic window fade | One window width | Fin wave drag | Continuity device |
| Interference and carry-over bands | M 0.8-1.2; parameter 4-5; M 1.0-1.3 | Fin-body interference | Judgement for C1 continuity; 4 is the report's applicability limit |
| Nose-cylinder lift fade; chart fullness | M 1.0-1.2; 0.4 | Body stability | Judgement; 0.4 is the x^(3/4) power nose |
| `LOCAL_MACH_WEIGHT_SCALE` | 0.10 | Fin local Mach | Judgement: ignore small shoulder expansions |
| `LOCAL_MACH_TRANSONIC_FULL` | 1.3 | Fin local Mach | Judgement, consistent with the other transonic bands (Bryson's Mach freeze is qualitative) |
| Station span bands | 12 | Planform station Mach | Numerical |
| Prandtl-Meyer temperature cut | 0.1 T_inf | Shock geometry | Nitrogen condensation, about 20-30 K |
| Detached-nose entropy interpolation | ln p0 linear in the Newtonian fraction | Shock geometry | Modelling choice between two exact limits |
| Boundary-layer immersion phase-in | M 1.3-1.5 | Shoulder and step face drag | Follows the shoulder-curve hand-over |
| `CM_ALPHA_DOT_OVER_CMQ` | 0.4 | Damping derivative, up to M 0.8 | Heuristic; range data resolve only the sum |
| `DAMPING_LINEAR_THEORY_MACH`, `DAMPING_BLEND_START_MACH` | 1.1, 0.8 | Damping blend; fin terms held below 1.1 | (M^2-1)/(t/c)^(2/3) = 1 at t/c 0.10 (Report 1253); 0.8 as the interference blend, and 3% per 0.002 Mach continuity (seed 9001031) |
| `LINEAR_LIFT_SIMILARITY_K`, min t/c | 2, 0.02 | Transonic CNa anchor | Report 1253 Fig. 4 range; thinnest wing of the correlation |
| `DAMPING_MULTIPLIER` | 3.0 | Fallback damping heuristic | Upstream OpenRocket's value |
| `DAMPING_STEP_LIMIT` | 1.0 | Damping step bound | Numerical |
| `MAGNUS_BODY_CNA_FRACTION` | 0.3 | Magnus heuristic | Lower end of BRL 1193 range |
| `VORTEX_KV`; alpha 20/40/60/80 deg; spin 0.005-0.02 | 0.20 | Vortex side force | Paul & Wedemeyer ratio; ramps chosen |
| Transonic-similarity h(K) table | 0.70..1.00..0.62 | Fin CNa (only with finite-panel lift off) | Hand curve, no traceable source |
| `CROSSFLOW_FIN_CD`, fin crossflow efficiency | 1.42, by fin count | High-alpha crossflow drag | Upstream's tumble model (techdoc) |
| Boattail CNa fade | M 0.8-1.3 | Body stability | Follows RASAero II practice |

---

## Corpus results

### How the corpus is scored

**SimVReal** is 24 high-power flights with RASAero II `.CDX1` inputs and a recorded apogee (the third-party validation corpus `simvreal/`, not redistributed; flight table in `paper/data/csv/simvreal_flight_corpus.csv`, see README "Validation data"). 16 records are barometric altimeters (all subsonic and transonic flights), 8 are GPS, optical or accelerometer records (all supersonic flights). Each flight is flown in its launch-site atmosphere (Section 1). A hobby altimeter converts pressure with the standard atmosphere, so on a 100 F day it reads about 8% below the true height gain (hypsometric equation; Nakka's GPS-versus-barometric flights: up to 14% low, under 1% after a temperature correction). `SimVRealBenchmarkTest` therefore compares each barometric record with the reading a standard-atmosphere altimeter would give for the simulated flight, and the other records with the geometric apogee.

Two splits are reported, only to show where the error sits: alphabetical (first half of the names = "train", second half = "held-out"), and by date -- the 9 flights used during development up to 2026-05-01 ("dev-lock", on which the corpus-sized constants were sized) and the 15 added after it.

The scoring matters. On the current model:

| Atmosphere, comparison | MAE | Mean | Within 10% | Within 5% |
|---|---|---|---|---|
| **Site atmosphere, barometric records as altimeter readings (headline)** | **5.29%** | +1.2% | 87.5% | 58.3% |
| Site atmosphere, all records as geometric apogee | 6.76% | +5.4% | 79.2% | 54.2% |

On the model of 2026-10-15 (corpus-sized constants on), the former test atmosphere (8-14% too dense) gave 4.80% (geometric scoring) and 5.02% (altimeter scoring); the dense atmosphere hid a supersonic drag deficit, and the earlier, lower headline figures came from it. Checked on the 2026-10-14 model and ruled out as the cause of the residuals: motor curves (the RASP curves are the TMT certification curves; certified totals disagree among sources, e.g. J570W 973 Ns TMT 1998 vs 1060 Ns current AeroTech vs 1034 Ns curve), lift-off masses (match the CDX1 inputs), rod angle 5 deg (-0.7%), 4 m/s wind (-0.2%), and a uniform 60 um paint finish (MAE 10.3%, mean -6.9%).

### SimVReal per flight

Current model, headline scoring; generated from the test ledger. "Record" is the measured apogee; RASAero II is its own prediction from the same file.

<!-- corpus-flights:begin (generated by scripts/validation_table.py; do not edit) -->

| Rocket | Record (ft) | ORP | RASAero II |
|---|---:|---:|---:|
| A-601 Kinsel | 42,771 | +21.0% | -3.9% |
| AeroPac 104K | 104,659 | +0.5% | +8.7% |
| Blister | 9,026 | -8.0% | -8.0% |
| Byrum | 5,732 | +0.7% | -7.9% |
| Caliber Isp 04 Team 1 | 3,837 | -1.8% | +2.9% |
| Caliber Isp 04 Team 2 | 3,710 | -0.0% | +4.5% |
| Caliber Isp 04 Team 3 | 3,964 | -6.6% | -2.2% |
| Caliber Isp 05 Columbia | 5,085 | -5.9% | -4.7% |
| Caliber Isp 05 Discovery | 4,930 | -3.7% | -1.9% |
| Cancer Descending | 6,188 | -2.3% | +2.3% |
| Don't Debate This | 56,573 | -3.6% | +9.6% |
| EZI-65 J450ST | 3,965 | +11.1% | +6.3% |
| Full Metal Jacket BALLS 005 | 37,981 | +3.3% | +2.1% |
| Full Metal Jacket Black Rock 6 | 30,038 | +5.4% | +8.4% |
| Gibb | 3,913 | +1.1% | +7.5% |
| Ion Drive | 8,027 | -9.0% | +7.7% |
| Kline-Rogers L500 | 24,771 | -2.8% | +7.0% |
| Proteus 6 | 85,067 | -0.7% | -4.2% |
| Qu8k | 121,478 | +6.5% | -1.5% |
| Rabia | 12,745 | +2.7% | -4.3% |
| Rabia Short Fin Can | 10,584 | -4.5% | -3.4% |
| Raven | 8,815 | +16.5% | +5.9% |
| Thunder & Lightning | 3,577 | +6.0% | +11.5% |
| Torrent | 12,807 | +3.3% | +7.1% |

<!-- corpus-flights:end -->

| Split | MAE | Signed mean |
|---|---|---|
| All 24 | 5.29% | +1.22% |
| Alphabetical train / held-out (12 / 12) | 5.42% / 5.16% | +0.12% / +2.31% |
| Development flights (9) / added after 2026-05-01 (15) | 7.56% / 3.93% | +6.62% / -2.02% |

The slow-tier gates are MAE <= 6.25%, within 10% >= 83%, within 5% >= 50%.

**Supersonic flights against RASAero II.** On identical inputs at alpha 0 and M 2, body friction, nose wave drag and body base drag agree with RASAero II within a few percent on every supersonic file; the differences are fin-body interference (RASAero II charges about one fin friction; the RM-10 tunnel data of Report 1160 support none), rail guides (RASAero II about twice ORP; no clean data), fin-can steps, and on Kinsel the fin wave drag. RASAero II's reported Kinsel fin wave drag peaks at 0.62 at M 1.7, where the leading edge goes sonic, and at M 2 exceeds the stagnation-pressure bound of the fin cross-section (4 × 7 in × 0.25 in, 0.45 even unswept); that is linear theory's edge-sonic peak, which Love and Hoerner say "does not come true".

### Cross-validation of the corpus-sized constants

Until 2026-11 five base-drag and friction constants sized on the SimVReal flights were on (Model switches, "Corpus-sized constants"), so the corpus error measured with them was partly in-sample. `CorpusCrossValidationCampaignTest` flies the 24 corpus flights and the 6 single-stage flights of RASAero II's published table outside the corpus under a grid of 960 values of those constants; `paper/data/analysis/corpus_cross_validation/cross_validate.py` refits them inside each fold (least mean |error| on the training flights, as they were sized) and scores the held-out flights. The table is for the model of 2026-11, before the 2026-12 drag changes; the campaign has not been repeated on the current one.

| Estimate (24 corpus flights) | MAE | 95% CI |
|---|---|---|
| Constants at their sized values, in-sample (the former headline) | 5.45% | 4.1-6.9% |
| Same procedure, refitted per fold, leave one flight out | 5.77% | 4.2-7.4% |
| Same procedure, leave one builder group out (16 groups) | 6.14% | 4.6-7.8% |
| **No corpus-sized constants (production)** | **5.92%** | 3.8-8.5% |

Fitted on the 9 development flights alone, the constants make the 15 later flights worse (7.46%; at their sized values 5.65%) than leaving them out (3.71%). Refitting them moves the out-of-sample error by less than its uncertainty, so they are off: the production model has no constant fitted to the flight corpus. On the 7 flights of the published table outside the corpus (n = 7) the constants were better, 8.0% against 9.0%. Full tables: `paper/data/analysis/corpus_cross_validation/cv_summary.md`.

### Compensating errors: component biases against flight residuals

A small integrated error over biased components would mean one term cancels another. `CorpusComponentSensitivityCampaignTest` measures each flight's apogee elasticity to friction, body pressure, fin pressure and base drag (each scaled by 1.10); `paper/data/analysis/corpus_component_bias/component_bias.py` multiplies them by the signed component biases measured on independent wind-tunnel, range and flight data (validation ledger) to predict the apogee bias those component biases alone would cause. The numbers below are for the model of 2026-11; since then the supersonic bias has fallen to +3.7% (+1.2% without A-601 Kinsel), because the nose benchmark's friction and the base law's bias near M 2, neither of which this analysis could see, have been corrected.

- Component biases are small and of mixed sign: friction -1.6% (TN 3391 cold wall +3.5%, RM-10 body friction -8.0%), body pressure +5.3% (RM-10), fin pressure -5.0% (TN 3650 -7.5%, RM L55D13 -2.2%, RM-10 fin increment -7.0%), base -1.8% (TN 3393 turbulent +3.5%, RM-10 -5.9%, planar bases -2.4%). Whole vehicles: Basic Finner -1.9% (in-sample), Arcas -1.4%, RM-10 fore drag +1.4%.
- Propagated, they predict an apogee bias of about +0.5% for both regimes.
- **Subsonic and transonic corpus flights (16):** mean signed error -0.3% (95% CI -3.4 to +3.1%), consistent with the components.
- **Supersonic corpus flights (8):** +7.8% (95% CI +3.5 to +13.7%), not explained by the components; +5.2% (CI +2.7 to +7.6%) without A-601 Kinsel (+26%). Either a drag source the component data do not isolate (fin cans, launch guides, real-airframe surface condition) or the inputs (delivered motor impulse) are short; the model does not hide it with a fitted term.

Full tables: `paper/data/analysis/corpus_component_bias/component_bias_summary.md`.

### Corpus Monte Carlo

`CorpusMonteCarloCampaignTest` (ORP_CAMPAIGN-gated) disperses motor impulse (2%), lift-off mass (1%), rod angle (1 deg) and direction, and wind speed (max(1 m/s, 30%)) and direction, all-factor and one factor at a time, and reports the input-noise sigma and the z-score of each record (barometric records as altimeter readings). Run on the model of 2026-10-15, with the corpus-sized constants on (the z-scores below are for that model; the sigmas depend on the inputs, not the constants):

- Sigma is 1.3-7% of apogee: 1.3-2.3% for subsonic flights, mostly from thrust; 3-7% for the supersonic ones (AeroPac 7.3%, Qu8k 6.0%, Proteus 4.6%).
- Subsonic flights sit 4-6 sigma below their records: Blister and Caliber Isp 05 Columbia 5.7, Ion Drive 4.8, Rabia Short Fin Can 4.4, Torrent 4.0, Caliber Isp 04 Team 3 4.0, Rabia 3.6, Caliber Isp 05 Discovery 3.4.
- Raven sits 4.3 sigma and A-601 Kinsel 3.1 sigma above their records; the other supersonic flights are within about 2 sigma (Qu8k 1.7, FMJ Black Rock 2.2).

So the residuals are bias in the model or in the inputs, not launch scatter.

### MESOS 293K

Two-stage, M 4.19, real 293,488 ft: ORP **-7.0%** (-3.2% before the 2026-12 drag changes), RASAero II 289,789 ft (-1.26%). No tumble on ascent (`SimVRealValidationTest`).

### Sounding-rocket corpus

`SoundingRocketCorpusV2Test` flies each record from its launch site in the standard atmosphere. Every input was audited against its primary source (citations in `paper/data/ork/sounding_rockets/_build_v2_orks.py` and the vehicle YAML files). Notable corrections: the Arcas fins (double wedge, TN D-4014 planform), boattail, secant nose (shape parameter 0.73), parachute housing, instruments, nozzle exit and 80 ft/s closed-breech launcher (AD-235341); HEROS 3's propellant load, tank location, thrust decline, nose and fins (Kobald 2018 JSASS; EUCASS 2017-346); Black Brant V's cone nose and mass budget (AD0733141); the Nike-Deacon steel-section masses (TN 3739); the Cajun thrust table (NASA NTRS 19660014203); the Nike fin span (Handbook Fig. 5, L57D26 Fig. 6).

| Vehicle | Real ft | ORP | Peak M | Notes |
|---|---:|---:|---:|---|
| HEROS 3 | 106,000 | -19.1% | 2.56 | Thrust curve and propellant load reconstructed; 6.3 m/s tailwind not modelled |
| Arcas Flight 2 (blunt) | 78,000 | +26.8% | 3.03 | Known failure: 1.5-cal nose not dimensioned; source reports this configuration's drag 80-100% above expectation |
| Arcas Flight 3 (blunt) | 90,200 | +29.3% | 3.44 | As above |
| Arcas Flight 4 (secant) | 178,000 | -5.7% | 3.62 | Payload mass assumed (6.5 lb, as Flight 2) |
| Arcas Flight 5 (secant) | 171,400 | -2.0% | 3.62 | As above |
| Nike-Apache 14.108 GI | 528,000 | +4.6% | 5.91 | |
| Black Brant V VB | 897,638 | -10.8% | 7.07 | Fin section and planform synthesized; impulse sources disagree; apogee extrapolated |
| **Sounding set (7) mean** | | **14.0%** | | Gates: 25% per flight (blunt Arcas exempt, 60%), 18% mean |
| Nike-Apache 1965 (9 flights) | 470,000-595,000 | -1.6% to +9.8% | 5.5-6.4 | X-721-67-103 |
| Nike-Cajun UM | 426,000 | +14.8% | 6.49 | Booster faster than measured (1,075 vs 1,018 m/s at separation) |
| Nike-Cajun Hurricane | 404,000 | (not scored) | 5.84 | Reference is NACA's calculated curve: reported, not scored |
| Nike-Deacon no. 1 / no. 2 | 356,000 / 350,000 | -5.3% / -6.4% | 5.2-5.3 | Deacon curve synthesized from TN 3739's own flight data (partly circular) |
| **Historical solids (12 scored) mean** | | **5.7%** | | Gates: 20% per flight, 7.5% mean |

Independent check of the Arcas drag: ORP's zero-alpha CD of the TN D-4014 wind-tunnel model is within 9.5% mean of the measured C_A (`ArcasTnD4014AxialForceTest`), so the secant flights' agreement is not a compensation.

### Run time

The 103-flight regression corpus (24 SimVReal flights plus MESOS, 18 sounding-rocket flights, 60 example simulations) flies in about 11 s summed over flights on a laptop, single-threaded; a supersonic HPR flight takes roughly 0.1-0.25 s. Every performance change is gated on bit-identical corpus output.

---

## Known limitations

- **Supersonic flights.** Mean +3.7% (95% CI -0.6 to +9.4%), +1.2% without A-601 Kinsel (Qu8k +6.5%, FMJ Black Rock +5.4%, FMJ BALLS +3.3%, AeroPac +0.5%, Proteus -0.7%, L500 -2.8%, Don't Debate This -3.6%). Until 2026-12 it was +7.8%: the base-drag law was about 30% low near M 2 and boattails carried too little wave drag.
- **Drag deficit of finned bodies at M 1.1-1.5.** Basic Finner -11/-7% at M 1.08/1.29, Arcas -12% at M 1.5, RM-10 fore drag -7 to -12% at M 1.1-1.3 (Report 1160's fin increment -11% at M 1.49). Euler solutions of the Arcas fins on a cylinder give a fin wave drag of 0.041 at M 1.5, less than the model's fin pressure drag, and those of the TN 3650 wings are 14% below the measurements on average, so inviscid wave drag does not supply it.
- **A-601 Kinsel (+21%).** Every instrument on the flight says ORP is high (GPS 42,771 ft, Adept barometric 42,231, ARTS barometric 40,113, ARTS accelerometer 44,924). Until 2026-11 the fin-can sleeve scale 1.35, sized on this flight, held it at +13%; that constant has no source and is off. Its motor (Loki P4935 LR-EX) is experimental with only the flyer's stylised test-stand curve: 58.9 kN s is a Q impulse under a P designation, the implied delivered Isp is 200 s, and 9% of the impulse sits in a flat tail. On the model with the sleeve scale, a 7.7% impulse shortfall closed the case and thrust × 0.95 gave +5%; without it the shortfall needed is larger. The motor's delivered impulse remains the leading explanation, but it no longer closes the case on its own.
- **The development flights fly high.** The 9 flights used during development up to 2026-05-01 average +6.6% (Kinsel +21%, Raven +16.5%, EZI-65 J450ST +11.1%), the 15 added later -2.0% (MAE 3.93%). The removed corpus-sized constants had been sized to bring the first 9 down. Four of the subsonic flights (Torrent, Rabia, Rabia Short Fin Can, Blister) are Ray Kinsel's fin-can rockets, each recorded by a single barometric altimeter of unknown model on an 80-85 °F day; scoring those records as raw standard-atmosphere readings accounts for 4.4-5.9 points of their error, and nothing published says whether they were temperature-corrected (`paper/data/rasaero_published_comparison_2026_10_15.md`).
- **AIRFOIL leading edge for unknown sections.** AIRFOIL fins take upstream's round-edge cylinder, 2.7-2.9 times the measured pressure drag of a NACA 65-009 above M 1.6. The validated nose-radius law is off because the sounding corpus's Nike, Apache, Cajun and Deacon fins are AIRFOIL only for want of a stated section. Users with thin airfoil fins should expect too much supersonic fin drag.
- **Pods read the main-body flow.** Fins on pods and side boosters take the shock-geometry station Mach of the main body at their root, which does not describe their flow.
- **Over-expansion behind blunt shoulders.** The pre-pass starts the Prandtl-Meyer expansion from sonic flow at the first convex turn behind a detached shock. At low supersonic Mach this over-expands (fins mounted on an ellipsoid nose see about M 2.2 at every freestream Mach). The Newtonian-Prandtl-Meyer method (Kaufman 1963; Anderson, *Hypersonic and High-Temperature Gas Dynamics*) would replace it. The detached-nose total pressure between detachment and a 90 deg face is an interpolation between exact limits, not a stand-off/entropy-layer model (Moeckel, NACA TN 1921).
- **Transonic fin lift.** The Basic Finner CNa is -8..-4% at M 1.06 and +10..+13% at M 1.33-1.38 (the latter shots grew in yaw); the Report 1253 low-aspect-ratio wings rise 10-20% above slender-wing theory near M 1, which the bridge does not follow. The fade of the Busemann thickness lift from shock attachment to M 1.5 is a blend width, not a law.
- **Pitch damping at M 1.05-1.3.** The Basic Finner Cmq + Cm_alpha-dot is +38..+87% of the range data there and 10-30% above planar-pitching CFD; the range data agree only with lunar-coning CFD, a motion dependence a linear derivative cannot carry. The model targets the planar derivative (Section 10a); the effect on apogee is under 0.2% on the corpus, but dynamic-stability studies near M 1.1 see 1.4-1.9 times the free-flight damping. Subsonically Cm_alpha-dot is still the 0.4 Cmq heuristic; noses carry no apparent-mass term (exact cone theory gives part of the slender value at low supersonic Mach); the fin lift-lag terms are scaled by the fin's whole CNa including the body carry-over. The subsonic strip sum also lacks the chord-scale pitch-rate term of the fins and the apparent mass of the body tubes, both Mach-independent in slender theory, so where they dominate (finless bodies whose nose strip arm is short, low-aspect-ratio fins that straddle the CG) the M 0.8-1.1 blend multiplies Cmq by 5-30 and changes it by 3-6% per 0.002 of Mach near M 0.83-0.86 (fuzz round 8 seeds 26014908, 26029178, 25014793): smooth and damping, but the subsonic value is the low one.
- **Base pressure at high Mach.** The base drag is capped at the vacuum value, active only where the finned-base augmentation takes the base there; the plain base law tends to vacuum from above M 5 (0.83 of it at M 5); measured base-drag ratios stay at or below 0.73 of vacuum at M 3 and 0.92 at M 5 (Hoerner 1965 fig. 16-6, upper fairing). On the model of 2026-11, bounding the base by that fairing raised the Nike-Apache flights by 3.3 points and lowered the Apache coast Cd at M 3 further below the Handbook; not adopted.
- **Hypersonic viscous interaction** (laminar, `M^3/sqrt(Re)` parameter) is not modelled. Slender cones at M 14-17 are 16-33% low on total drag (DTIC AD0487365), and the Apache coast Cd is 15-32% low at M 6-8 (X-721-66-568 Case 1; mean deficit 0.064 above M 5).
- **Blunt-nose Arcas (+27/+29%) and HEROS 3 (-19.1%)** have undocumented inputs (the blunt nose shape; HEROS 3's thrust and propellant load, wind and rail).
- **Nike-Cajun UM (+14.8%).** The Nike booster reaches about 1,075 m/s against the measured 1,018 m/s; the booster curve is from a 1966 handbook and the Cajun curve from a 1965 production motor.
- **Rotary consistency.** The subsonic roll damping uses the 2-D lift slope `2 pi / beta` while the cant forcing uses the finite-aspect-ratio fin CNa, so the equilibrium tip helix angle of a canted fin set is 0.4-0.7 subsonic and 1.95 supersonic per radian of cant for an aspect-ratio-1.3 fin (`RollMachContinuityTest` geometry); it should be roughly independent of Mach.
- **Unstable example pods.** The separated pods of "Pods--powered with recovery deployment" (CG aft of CP) diverge during the pod motors' tail-off; the simulation completes with the warning "Stage began to tumble under thrust".
- **Skin material of imports.** RASAero files carry no wall material, so every imported airframe is 2 mm glass/epoxy for the skin-temperature model; an aluminium airframe would fly lower (about 3 points for AeroPac).
- **Shock-geometry recovery length** is capped at 2 diameters, which binds for most cases above about M 3. **Analytical nose curves end at M 10** and are held constant above.
- **Plume and aeroelastic models** are inactive.

---

## Future work

- **Transonic fin lift:** a transonic lifting-surface or similarity law for low aspect ratios near M 1 (Report 1253's slopes above slender-wing theory) and a sourced onset of the Busemann thickness lift.
- **Pitch damping derivative:** a subsonic Cm_alpha-dot from lifting-surface theory to replace the 0.4 Cmq heuristic; exact supersonic nose damping (Tobak & Wehrend) in place of the strip term; a second free-flight damping dataset (e.g. Army-Navy Finner wind-tunnel damping, AEDC) as a holdout.
- **Hypersonic viscous interaction:** laminar viscous-interaction induced pressure (Hayes & Probstein; `chi = M^3 sqrt(C/Re)`) for slender bodies above about M 6, validated against DTIC AD0487365 and the Apache Case 1 coast Cd. Hoerner Ch. 17 documents displacement-induced pressure drag on high-L/D bodies at all supersonic Mach; any calibrated term would be another constant. `NikeApacheCoastCdDiagnosticTest` (`-Pdiagnostics -Pverbose`) prints the comparison.
- **Blunt-body flow:** Newtonian-Prandtl-Meyer expansion behind blunt shoulders; a Moeckel stand-off and entropy-layer model for detached nose shocks; the Whitham decay measured from the main axis for pod fins.
- **Fin edges:** a shock-expansion front-wedge term above attachment for thick edges (Report 1238 wings at M_n >= 1.4); a sourced lower end of the edge-sonic band; the same edge-normal treatment for the SQUARE leading-edge branch (moves subsonic drag); sourced sections for the sounding corpus's fins so the AIRFOIL nose-radius law can be enabled.
- **Finned bodies at M 1.1-1.5:** find the missing drag (Known limitations): Euler or RANS solutions of the complete Arcas and RM-10, with the fins over the boattail.
- **`FINNED_BASE_K`:** it was sized on the Basic Finner with the former base law; the trailing-edge law and no augmentation at all are alternatives to compare on component data.
- **Base drag:** a local-slope separated fraction for steep transitions; boattail base relief below M 1.3 for long gentle afterbodies (RM-10, Peck TN 3372); swept-trailing-edge base pressure.
- **Plume model:** set the plume state from the simulation. **Aeroelastic coupling:** chordwise arm and validation against flutter/divergence data.
- **Further extensions:** multi-body shock interference (parallel staging); ring-fin supersonic model (Kantrowitz limit); 3-D protuberance wave drag; full 6-DOF with inertial asymmetries; surrogate models.

---

## Key source files

Paths are relative to `core/src/main/java/info/openrocket/core/`.

| File | Purpose |
|---|---|
| `aerodynamics/BarrowmanCalculator.java` | Orchestrator: shock-geometry cache, stability + drag dispatch, vortex side force, output sanitizer |
| `aerodynamics/BarrowmanDragCalculator.java` | Drag assembly: Van Driest II friction, form factor, base drag (Devan-Ashwood/Hart, Chapman laminar, BL factor, Viswanath, finned base, vacuum bound, power-on), step drag, geometry cache |
| `aerodynamics/BarrowmanStabilityCalculator.java` | Stability: linear Cmq + Cm_alpha-dot damping (heuristic fallback), Magnus, forebody normal force |
| `aerodynamics/ShockGeometry.java` | Supersonic pre-pass: nose shock, surface marching, TR 1328 recovery, Chapman-Korst separation, Mach-grid cache |
| `aerodynamics/ChapmanKorstBaseDrag.java` | Chapman laminar base drag; Chapman-Korst BL reduction and momentum thickness |
| `aerodynamics/AblationConfig.java` | Model switches and sensitivity knobs (any change raises `Warning.ABLATION_ACTIVE`) |
| `aerodynamics/FlightConditions.java` | Mach, beta (Hermite spline), AoA, thrust level, nozzle area ratio |
| `models/atmosphere/AtmosphericConditions.java` | Sutherland viscosity, speed of sound, effective gamma |
| `simulation/SkinTemperatureModel.java` | Transient skin temperature for the friction wall temperature |
| `simulation/AbstractSimulationStepper.java` | Thrust with pressure correction (RK4 and RK6) |
| `aerodynamics/shocks/ObliqueShockSolver.java`, `aerodynamics/shocks/NormalShockRelations.java`, `aerodynamics/shocks/PrandtlMeyerExpansion.java` | Gas-dynamic relations, Taylor-Maccoll cone flow |
| `aerodynamics/barrowman/FinSetCalc.java` | Fin CNa (Busemann K1-K3, finite panel, planform local Mach), interference, wave/LE/base/junction drag, SBLI, roll damping |
| `aerodynamics/barrowman/SupersonicFinLift.java` | Finite-panel linear-theory lift table (from the Mach-box solver in the tests) |
| `aerodynamics/barrowman/FinThicknessWaveDrag.java` | Supersonic-area-rule fin wave drag with edge-sonic bands |
| `aerodynamics/barrowman/TransonicFinWaveDrag.java` | Transonic-similarity fin drag rise |
| `aerodynamics/barrowman/AfterbodyWaveDrag.java` | Afterbody wave drag: Euler table plus linearized forebody interference, dividing streamline and pressure bounds |
| `aerodynamics/barrowman/BoattailWaveDragTable.java`, `NoseWaveDragTable.java` | Euler tables of boattail and nose wave drag (resources `boattail-wave-drag.csv`, `nose-wave-drag.csv`) |
| `aerodynamics/barrowman/BoattailBasePressure.java` | Near-wake closure model of the base pressure behind a boattail |
| `aerodynamics/TwoDimensionalBaseDrag.java` | Planar base drag of blunt fin trailing edges |
| `aerodynamics/barrowman/SymmetricComponentCalc.java` | Nose/flare wave drag (Euler table for noses; TR-R-100, Taylor-Maccoll, shock-expansion, Newtonian), Galejs/Jorgensen crossflow, pressure-curve cache |
| `aerodynamics/barrowman/PittsNielsenKaattari.java` | NACA Report 1307 K_W(B), K_B(W) and the planar supersonic carry-over |
| `aerodynamics/barrowman/NoseCylinderSupersonicLift.java` | DATCOM supersonic nose-cylinder CNa and CP charts |
| `aerodynamics/barrowman/TransonicSimilarity.java` | Transonic similarity rule for fin CNa (switch-off path) |
| `aerodynamics/barrowman/FreeInteractionSBLI.java` | Free-interaction theory at fin roots |
| `aerodynamics/AeroelasticModel.java`, `aerodynamics/PlumeModel.java` | Inert / not wired |
| `aerodynamics/barrowman/TubeFinSetCalc.java`, `aerodynamics/barrowman/RailButtonCalc.java`, `aerodynamics/barrowman/KantrowitzLimit.java` | Tube fins, rail buttons, inlet start limit (reference) |
| `file/rasaero/` (`aerodynamics/importt`, `aerodynamics/export`) | `.CDX1` import and export |
