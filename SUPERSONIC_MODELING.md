# Supersonic & Hypersonic Aerodynamic Modeling in OpenRocket Plus

## Overview

OpenRocket Plus extends the classical Barrowman aerodynamic calculator with physics-based models for supersonic (M > 1) and hypersonic (M > 5) flight. The original OpenRocket implementation uses subsonic Barrowman theory augmented with NASA TR-R-100 empirical tables that max out around Mach 2-3.6 depending on nose shape. This extension replaces those limitations with analytical methods that are tabulated to Mach 10.

**Design philosophy:** Each supersonic model enters the existing calculator architecture through a blend (smoothstep or cubic Hermite in most places; the exceptions are listed under [Mach Regime Transitions](#mach-regime-transitions)), so that drag and normal-force coefficients have no steps in Mach that would upset the trajectory stepper.

**Subsonic behaviour is not identical to upstream OpenRocket.** Subsonic *static stability* (CN, CNa, CP, Cm at M <= 0.7, alpha <= 2 deg) matches upstream exactly; this is enforced by `SubsonicUpstreamParityTest`, whose stability allow-list is empty. Subsonic *drag* differs on purpose in the component terms listed under [Intentional subsonic differences from upstream](#intentional-subsonic-differences-from-upstream), and several simulation-level models (power-on base drag, linear pitch/yaw damping about the CG, the gyroscopic term, the forebody vortex side force, the atmosphere-based Reynolds number) also act at subsonic speed. Every drag-term difference is pinned row by row in `core/src/test/resources/upstream-golden/subsonic_fork_deltas.csv`.

**Current status (2026-10-14):** Release fixes D1-D12 (drag), F1-F14 (fins), B1-B10 (body), S1-S12 (stability), G1-G16 (simulation/files) and T1-T6 (tests) are merged on `release-fixes`, followed by an integration pass, a review pass, a second round (static margin, dynamics, sounding-rocket drag, determinism) and its review; see [Release fixes](#release-fixes-2026-10-13). Default test tier passes; the slow tier has one known failure, the SimVReal mean apogee error of 5.67% against its 5.0% gate. MESOS 293K no longer tumbles (-0.76%). Corpus headline numbers are under [Corpus results](#corpus-results).

---

## Architecture

```
BarrowmanCalculator (orchestrator)
  |
  +-- ShockGeometry (per-calculator Mach-grid Cache)   [supersonic pre-pass]
  |     Uses: ObliqueShockSolver, PrandtlMeyerExpansion, NormalShockRelations
  |     Output: local Mach, pressure, temperature at each axial station
  |     Second-order shock-expansion pressure recovery behind shoulders (NACA TR 1328)
  |
  +-- BarrowmanStabilityCalculator     [supersonic stability]
  |     |-- SymmetricComponentCalc     [Galejs -> Jorgensen crossflow lift, separate potential/crossflow CPs]
  |     |-- FinSetCalc                 [closed-form Busemann K1/K2/K3, subsonic-LE lift ratio,
  |     |                               transonic similarity, local Mach at the fin, Barrowman 1 + tau]
  |     +-- calculateDampingMoments    [linear Cmq + Cm_alpha-dot damping about the CG (upstream heuristic
  |                                     only where no derivative exists); Magnus heuristic; forebody vortex side force]
  |
  +-- BarrowmanDragCalculator          [drag]
        |-- Friction: Van Driest II average Cf (+ Eckert laminar part for perfect finish), Hoerner form factor
        |-- Pressure: TR-R-100 tables -> Taylor-Maccoll / second-order shock-expansion -> Modified Newtonian
        |-- Pressure: linear-theory fin wave drag with sweep factor g(m), bevel-dependent section factor
        |-- Pressure: forward-facing step stagnation drag (charged once), slender-body term (Fix C; off by default since the 2026-10 drag audit)
        |-- Base: Devan-Ashwood / Hart polynomial, Chapman laminar, BL-thickness factor,
        |         Viswanath boattail, finned-base augmentation, power-on reduction on the plume base
        +-- GeometryCache (per calculator, keyed on configuration + modIDs + stage mask)
```

### Key Flow

1. `BarrowmanCalculator.getAerodynamicForces()` is called with flight conditions
2. If M > 1.0, the shock geometry is taken from the calculator's `ShockGeometry.Cache`: exact solutions on a 0.002 Mach grid, linearly interpolated between nodes so the result is continuous in Mach
3. The shock geometry is passed to component calculators alongside flight conditions; `getCP`, `getForceAnalysis` and `getWorstCP` use the geometry of their own conditions
4. Fin calculators read the local Mach at their axial position; nose and flare pressure drag read local conditions upstream of a flare
5. Stability and drag are computed
6. At subsonic speeds `ShockGeometry` is an inert passthrough

Total CD is exactly CDfriction + CDpressure + CDbase (+ any user override). The former lift-induced term CN sin(alpha) is no longer added to CD or to the axial drag (D1); upstream does not report one either.

---

## Model Details

### 1. Atmospheric Model (`AtmosphericConditions.java`)

| Property | Model | Valid Range | Reference |
|----------|-------|-------------|-----------|
| Speed of sound | `a = sqrt(gamma * R * T)` | All T where air is ideal gas | US Standard Atmosphere 1976; validated to max error 0.009% at 20 altitudes 0-80 km |
| Dynamic viscosity | Sutherland's law: `mu = mu_ref * (T/T_ref)^1.5 * (T_ref + S)/(T + S)` | 100-1900 K | Validated against Incropera Table A.4 (NIST/REFPROP), MAPE 0.54% for 150-500 K |
| Effective gamma | Einstein vibrational model for N2/O2 | Up to ~2500 K (no dissociation) | Anderson, *Hypersonic and High-Temperature Gas Dynamics*, Ch. 11 |

Upstream OpenRocket computes viscosity and speed of sound from linear fits; the Sutherland / ideal-gas forms change the Reynolds number slightly at every Mach (see the subsonic table).

**Effective gamma** accounts for vibrational excitation of N2 (theta_v = 3371 K) and O2 (theta_v = 2256 K), weighted 0.79/0.21. It is exactly 1.4 up to 300 K, the vibrational heat capacity is phased in by a C1 smoothstep between 300 and 600 K, and there is a C1-rounded floor at 1.3. Values: 1.3895 at 500 K, 1.354 at 800 K, 1.312 at 1500 K (S7; the former hard onset at 800 K stepped gamma from 1.400 to 1.354).

**Where it is used:** only in the Modified Newtonian Cp_max (Section 4f), for the isentropic compression behind the normal shock. Shock relations, the shock-geometry march, Prandtl-Meyer and skin friction all use gamma = 1.4.

**Atmospheric soundings** (`AtmosphericSounding`) interpolate pressure log-linearly and extrapolate hydrostatically (isothermal) above the top and below the bottom level (S11).

### 2. Compressibility Factor Beta (`FlightConditions.java`)

| Regime | Formula | Notes |
|--------|---------|-------|
| Subsonic (M < 0.95) | `beta = sqrt(1 - M^2)` | Prandtl-Glauert |
| Supersonic (M > 1.05) | `beta = sqrt(M^2 - 1)` | Ackeret |
| Transonic (M 0.95-1.05) | Cubic Hermite spline | C1-continuous, positive floor |

The old implementation clamped beta at `MIN_BETA = 0.25`, which distorted all supersonic calculations (beta should be ~4.9 at M=5). The smooth blending through M=1 eliminates this distortion and prevents the zero crossing that caused numerical instability.

### 3. Shock Relations (`aerodynamics/shocks/` package)

#### 3a. Normal Shock Relations (`NormalShockRelations.java`)

Exact analytical jump conditions across a normal shock:
- Downstream Mach: `M2^2 = [(gamma-1)*M1^2 + 2] / [2*gamma*M1^2 - (gamma-1)]`
- Pressure ratio: `p2/p1 = 1 + 2*gamma/(gamma+1) * (M1^2 - 1)`
- Temperature ratio from combined jump conditions

Validated against NACA Report 1135 tables to < 0.1%.

#### 3b. Oblique Shock Solver (`ObliqueShockSolver.java`)

Solves the theta-beta-Mach relation for oblique shocks:
- **2D wedge shocks**: iterative solution of `tan(theta) = 2*cot(beta) * (M1^2*sin^2(beta) - 1) / (M1^2*(gamma + cos(2*beta)) + 2)`. Near detachment the bracket scan runs to pi/2 and a golden-section search locates the residual extremum where the weak and strong roots merge (S9).
- **Cone shocks (Taylor-Maccoll)**: iterative cone-flow solution of the Taylor-Maccoll ODE (1e-9 tolerance, allocation-free stepper, cached). Cones of 57.6 deg or more are rejected immediately.
- **Pressure coefficients**: exact surface Cp from post-shock conditions
- **Detached shock handling**: falls back to normal shock when the deflection angle exceeds the maximum for attached shock

#### 3c. Prandtl-Meyer Expansion (`PrandtlMeyerExpansion.java`)

Isentropic expansion fan relations:
- `nu(M) = sqrt((gamma+1)/(gamma-1)) * atan(sqrt((gamma-1)/(gamma+1)*(M^2-1))) - atan(sqrt(M^2-1))`
- Downstream Mach from turning angle: `nu(M2) = nu(M1) + delta`
- Pressure and temperature ratios via isentropic relations

#### 3d. Rayleigh Pitot Cp,max

Maximum pressure coefficient from the Rayleigh pitot tube formula (`SymmetricComponentCalc.calculateCpMax`). Independently computed via `NormalShockRelations` + isentropic recovery at 15 Mach points. Validated against NACA Report 1135 Tables I and II.

### 4. Wave Drag -- Nose/Body (`SymmetricComponentCalc.java`)

Nose cones and **expanding transitions** (shoulders, flares) share one pressure-drag curve, applied to the annulus area: an expanding transition is a concave turn into the flow and compresses it as a nose does (B3). Curves are tabulated once per geometry in a bounded static cache (256 entries, keyed on shape, parameter, fineness, tip angle, radius ratio, clip flag and base slope; B10). A flare reads the local Mach and dynamic pressure upstream of it from the shock geometry.

#### 4a. Taylor-Maccoll Cone Solution

For conical noses and conical flares, the supersonic wave drag is the exact Taylor-Maccoll surface pressure coefficient (tabulated by Mach). Past the cone detachment angle a detached-shock law `Cp_det + (Cp_max - Cp_det)(sin^2 theta - sin^2 theta_det)/(1 - sin^2 theta_det)` takes over, so Cp stays continuous in angle.

**Slender cones (round 2, R2):** below about 1.5 deg half-angle the Taylor-Maccoll root search can report a detached shock or land on the strong root (the 0.25 deg Nike-Deacon steel taper got Cp = 1.25 at M 2 instead of about 2e-4). A cone is attached wherever the wedge of the same angle is, with a weaker shock, so `calculateConeSurfaceCp` checks the solver against that bound and falls back to linear slender-cone theory `Cp = delta^2 (2 ln(2/(beta delta)) - 1)` (von Karman & Moore 1932), within 2% of Taylor-Maccoll at 2 deg (`SlenderConePressureTest`).

**Valid range:** M 1.3-10 (tables below M 1.3; curves end at M 10 and are held constant above). A cone with an attached shock keeps the Taylor-Maccoll pressure at every Mach (round-2 review): the Modified Newtonian blend of Section 4f is not applied to cones, because it is 15-35% low on sharp cones of 5-16 deg at M 6-9 (8 deg at M 9: Cp 0.035 against 0.045; the 5.56 deg Nike-Apache nose at M 6: 0.017 against 0.026). Past detachment the cone surface pressure already takes the Newtonian form above. `HypersonicConePressureTest`.

#### 4b. Second-Order Shock-Expansion Method

For ogive, power, parabolic, Haack and ellipsoid noses, the second-order shock-expansion method (Syvertson & Dennis, NACA Report 1328, 1957) marches along the **real profile** (B5):

1. Strips (N = 100) are clustered toward the tip
2. Strips ahead of the sonic angle take tangent-cone pressure, blended to Modified Newtonian near detachment; the two possible starting strips are weighted so the result is continuous in Mach and in the shape parameter
3. Downstream, the surface pressure follows the second-order shock-expansion relaxation (Prandtl-Meyer turn, then the Syvertson-Dennis pressure gradient)
4. `Cd = 2 * integral(Cp * r * dr) / (R_aft^2 - R_fore^2)`

The cone tables (detachment angle, sonic angle, Cp, surface Mach) are built once by Taylor-Maccoll. Ogives between shape parameter 0.75 and 1 blend the secant and tangent curves (review fix B2-ogive), so drag is continuous in the parameter.

**Validation:** NACA RM A52H28 benchmark -- 5 nose shapes (cone, paraboloid, quarter-power, L-D Haack, L-V ogive) at L/D=3, aggregate MAE = **0.024** over 25 points (gate < 0.035). Against TR-R-100 at M 2 the march is within 5-10% for Von Karman, LV-Haack and x^3/4, and 17% high for x^1/4.

#### 4c. Dahlem-Buck Shape Factors (removed)

The Dahlem-Buck override (`Cd_cone * K_shape * (3/f)^1.6`) and `DahlemBuckShapeFactors.java` were removed (B5, review dead-code): its fixed shape factors produced a step at n = 0.25/0.26 and did not scale with fineness. Power, parabolic and Haack noses now use the shock-expansion march above M 1.5.

#### 4d. Empirical Tables (NASA TR-R-100)

Retained up to M 1.3, extrapolated from fineness ratio 3 to the actual fineness as upstream does, and blended into the analytical curve by a smoothstep over M 1.3-1.5. Ellipsoids and tangent ogives keep their full tables and are extended past the last table point with the strip march (blended over 0.5 Mach).

#### 4e. Subsonic and Transonic Nose Drag

Below the first transonic table point, upstream's law `Cd = a*M^b + 0.8 sin^2(phi)` is used, with a and b matching the value and slope of the first table point (B2). Subsonic nose and flare pressure drag therefore equal upstream exactly. The former drag-divergence estimate `Mdd = 0.95 - 0.15 sin(theta_tip)^0.4` and its polynomial were removed (review dead-code).

#### 4g. Afterbody (Boattail) Wave Drag (lane E, 2026-10)

`AfterbodyWaveDrag`, called from `SymmetricComponentCalc.calculatePressureCD` for contracting transitions; switch `AblationConfig.afterbodyWaveDrag`. Upstream charges a boattail no pressure drag at a fineness length/(d_fore - d_aft) of 3 or more (attached flow) and a fraction (3 - f)/2 of the base drag below. With attached flow the contraction is a supersonic expansion and carries wave drag: the NACA RM-10's parabolic afterbody has half of the body's 0.042-0.045 forebody pressure drag (Evans, NACA Report 1160, Fig. 6), which ORP left out.

- Supersonic (M >= 1.2): linearized flow, a line of sources U S'(x)/2pi over the body from its nose (or the last radius step, ahead of which a semi-infinite cylinder is assumed) to the end of the afterbody; u/U = -(1/2pi) Int S''(xi) dxi / sqrt((x-xi)^2 - beta^2 R^2) at the surface, Cp = -2u/U - R'^2, drag = Int Cp dS over the afterbody. S'' piecewise constant between stations plus concentrated jumps at kinks, integrated exactly with arccosh. This is the theory of DATCOM 4.2.3.1 Method 1 (Fraenkel, RAE Aero 2420), reproduced for conical afterbodies within 4 % (Fig. 4.2.3.1-28) and for parabolic ones within 20 % (Fig. 4.2.3.1-27, curve labels ambiguous); the forebody's interference is included. Tabulated once per component over beta.
- Transonic: the M 1.2 value times the development of parabolic bodies' wave drag, C_Dw(M)/C_Dw(1.2) = 0.52, 0.74, 0.82, 0.93 at M 1.0, 1.025, 1.05, 1.1 (DATCOM Fig. 4.2.3.1-26, mean over fineness 7-11). Below M 1 a cubic from zero (from M 0.91, or DATCOM Fig. 4.2.3.1-25's drag-divergence Mach if lower) to the M 1 value with the chart's slope.
- Weighted by the attached fraction (f - 1)/2, clamped to [0, 1], so the charge is continuous in geometry. Steep boattails (f <= 1, every corpus boattail) are unchanged.
- Validity limits (lane L, fuzz round 5). Applied as it stood to the near-vertical end of a power, ellipsoid, Haack or parabolic boattail of small shape parameter (R ~ s^p, so Int R'^2 dS diverges for p < 1/2) or to a short steep transition ahead of the afterbody, linear theory gave transition pressure Cd of 1-50 (10-60 on the annulus area), of either sign, and CD steps of 3-9 % per 0.002 Mach (167 continuity findings on 15 of 48,000 fuzz rockets, all Transition pressure). Two physical limits now bound it:
  - Sources and pressures are those of the dividing streamline, the smallest profile over the body with slope at most 1/2 (the fineness-1 boattail that the upstream charge takes as fully separated): it leaves a steeper aft-facing surface at that slope and rises at that slope ahead of a steeper forward-facing one, enclosing the dead-air regions. The pressure on the actual afterbody surface is the streamline's at the same station (no pressure change across the thin separated layer), integrated over the actual area change. Profiles no steeper than 1/2 (every validation case) are unchanged.
  - Each cell's mean Cp is bounded by the vacuum value -2/(gamma M^2) and the Rayleigh pitot stagnation value (NACA Report 1135 Eq. 100); the evaluated drag is clamped to the same bounds on the annulus. The vacuum line is the steep-boattail asymptote of DATCOM Method 2, Fig. 4.2.3.1-65 (Van Dyke second-order theory and data for conical boattails). Against that chart, at f_A/beta 0.45-0.95 and d_b/d 0-0.6, linear theory alone is 0-90 % high; bounded, it is within 30 % (mostly 10-25 % low; `AfterbodyWaveDragTest.steepConicalBoattailNearFigure65`).
  - Hence a contracting transition's pressure Cd (wave plus separated charge) never exceeds the vacuum value on its annulus. `AfterbodyWaveDragBoundsTest` checks the bounds and Mach continuity over 300 random afterbodies; `CampaignFoundRegressionTest` pins the 15 fuzz rockets.

#### 4f. Modified Newtonian Theory (M > 4)

For hypersonic flow `Cp = Cp_max * sin^2(theta)`, blended in from the shock-expansion result by a smoothstep over M 4-6, for the shock-expansion shapes (ogive, power, parabolic, Haack, ellipsoid) only; cones keep Taylor-Maccoll (Section 4a). Cp_max (`calculateNewtonianCpMax`) is the stagnation pressure behind a frozen (gamma = 1.4) normal shock, compressed isentropically to stagnation with the **effective gamma at the post-shock static temperature** (computed from the ambient temperature at run time), and normalised by free-stream q with gamma = 1.4 (B9). The geometric integral is stored with the curve; Cp_max is applied at evaluation time.

**Validation:** Hypersonic cone drag benchmarked against DTIC AD0487365 (Grabow 1965): 11 points, 3 cone angles (8/12/16 deg), M 6.5-17.2, MAPE **14.7%** (gate < 20%). It was 19.8% while the cones took Modified Newtonian pressure above M 6, and 15.3% before the vacuum base bound of Section 5 (which relied on a base drag above the vacuum value). Worst point: 8 deg cone at M 14.3, -32.8%. The forebody (Taylor-Maccoll pressure + friction) is Mach-independent above M 8 to within 15%, but the measured totals stay flat to M 17 while the vacuum-bounded base drag falls as 1/M^2: the data carry laminar viscous interaction, which the model lacks (see Known limitations). The total-drag trend is kept as a disabled known-shortfall test (`totalDragFlattensAboveMach8`).

### 5. Base Drag (`BarrowmanDragCalculator.java`, `ChapmanKorstBaseDrag.java`)

Per exposed base, in order:

```
Cd_b = [ f_lam * Cd_lam + (1 - f_lam) * Cd_turb * f_BL ] * eta_boattail * F_finned * k_power(plume base only)
```

#### 5a. Turbulent Base Pressure (Devan-Ashwood / Hart)

| Regime | Model | Reference |
|--------|-------|-----------|
| Subsonic (M <= 0.85) | `Cd_base = 0.12 + 0.13*M^2` | Upstream OpenRocket / Hoerner Ch. 3 |
| Transonic (M 0.85-1.5) | C1 polynomial: peak 0.25 at M 1.05, 0.230 at M 1.3 | Hart, NACA RM L52E06 (free-flight, finless) |
| Supersonic (M >= 1.5) | `Cd_base = 0.064 + 0.186/M^2` (Devan-Ashwood) | NASA TN D-721 |

The transonic polynomial is rebuilt from the effective Devan-Ashwood intercept when the `AblationConfig.baseDragAOverride` knob is set, so the curve stays continuous at M 1.5 (D8).

**Vacuum bound (round 2, R1):** the base Cd on the base area is capped at the vacuum value `2 / (gamma M^2)` (Hoerner 1965 p. 16-6): the base pressure cannot fall below zero. The bound also applies to the base Cd charged to boattails, aft-facing steps and tube interstices (round-2 review; Devan-Ashwood alone exceeds it from M 4.41, 0.069 against 0.040 at M 6). It is a hard limit, not a base-pressure model, and it is the active value over much of a sounding-rocket coast: from about M 2.6 for four-fin cans on an expanding sleeve (factor 2.35), M 3.5 for four-fin bases and M 4.41 for plain bases. See Known limitations.

**Validation:** NACA TN 3393 (Reller & Hamaker 1955): 4 turbulent points M 2.73-4.48, MAPE = 15.9% (formula unchanged by the release fixes).

#### 5b. Chapman Laminar Base Drag

For "perfect finish" rockets (and not when the simulation forces a turbulent boundary layer):
```
Cpb_lam = C_LAM / (M^2 * sqrt(Re_L))
```
with `C_LAM = 1870`, fitted to TN 3393 laminar data. Weighted by the laminar fraction from the Michel transition Reynolds number `3e6 / (1 + 0.045 M^2)`, blended with Devan-Ashwood over M 1.3-2.5.

**Validation:** MAPE = 4.4% vs TN 3393 laminar data (4 points M 2.73-4.48), compared to 44% for Devan-Ashwood on the same laminar data.

#### 5c. Boundary-Layer Thickness Factor (Chapman-Korst / ESDU 77021)

A boundary layer thicker than that of the base-drag calibration bodies raises base pressure and **lowers** base drag (D11). The factor applies to the turbulent part only (review fix D11-laminar-double-BL):
```
f_BL = 1 + ramp(M) * (min(1, g(theta/R) / g(theta_ref/R)) - 1)
g    = 1 - k(M) sqrt(theta/R),  k = 0.8 + 0.2/M      (ChapmanKorstBaseDrag.blReduction, ESDU 77021)
```
theta is the turbulent flat-plate momentum thickness at the base station, R the core-stack maximum radius (so a boattail does not inflate theta/R), theta_ref/R = 0.0165 the estimated BL of the TN 3393 calibration bodies (x/R ~ 10, Re_x ~ 5e6), and ramp(M) a smoothstep over M 0.9-1.1. Subsonic base drag is unaffected. f_BL <= 1 always.

This replaces the former corpus-tuned `THICK_BL` amplifier (up to x1.8), which had the wrong sign. Hoerner's subsonic `CDb = 0.029/sqrt(CDf)` is **not** applied, because it would move every rocket's subsonic base drag away from upstream.

The Chapman-Korst turbulent base-drag path (`baseDragCoefficient`, `blendedBaseDrag`, thin-BL baseline `0.060 + 0.190/M^2 + 0.005/M^4`) is **not used in production**: its baseline is within a few percent of Devan-Ashwood. Only `blReduction` and `momentumThickness` are wired in.

#### 5d. Viswanath Boattail Factor

`calculateViswanathBoattailFactor()` (D3, review fix D3-geometry-step), after the trends reviewed by Viswanath (1996, *Prog. Aerospace Sci.* 32):
```
eta = 1 - 0.5 * f(theta) * h(l_b/D) * p
f   = (theta/8deg) exp(1 - theta/8deg)     zero at 0 deg, peak near 8 deg, decays where the boattail separates
h   = 1 - exp(-(l_b/D) / 0.5)              saturates by about one caliber of boattail length
p   = 1 on the boattail's own base; on the component behind it,
      fades from 1 to 0 as that component's length goes from 1 to 2 base calibers
```
It is purely geometric (no Mach dependence) and active at every Mach, including subsonic. A reducer far upstream of the base (e.g. a payload section wider than the booster) gets exactly 1. The former piecewise form (with a jump at 6 deg) and Hoerner's milder boattail factor were removed.

#### 5e. Finned-Base Augmentation

Fins whose trailing edge lies at the base disrupt wake recompression:
```
F_finned = 1 + K * finFactor(N) * spanFactor * machFactor(M)
```
- K = 0.55 (4-fin Basic Finner anchor, ADA636861); rounded fins use 1.00 (0.70 with an expanding fin-can sleeve), handed back to 0.55 by a smoothstep over M 1.2-1.4 (D4); 4+ fins on an expanding sleeve use 1.35
- finFactor = (1 - exp(-N/1.4)) normalised to 1 at N = 4, capped at 1.25
- spanFactor = clamp(span/R, 0.3, 1)
- machFactor: 0 below M 0.2, linear to 0.30 at M 0.8, linear to 1 at M 1.3, 1 to M 3, then 3/M (a larger subsonic ramp for rounded fins; the 4+-fin ramp is off since the corpus-sized constants audit, Section 17)

This term is active from M 0.2 and is the largest subsonic difference from upstream (see the subsonic table). Its constants are corpus-calibrated (see [Calibrated constants](#calibrated-constants)), and `machFactor` is piecewise linear, so CD is continuous but has slope kinks at M 0.8, 1.3 and 3.

#### 5f. Power-On Base Drag Reduction

During burn the plume raises the pressure on the base it fills (D6, G9):
```
multiplier = 1 - thrustLevel * (1 - k_base(A_e/A_b))
k_base(0.3) = 0.4    (piecewise-linear fit, 1.0 at A_e/A_b = 0 to 0 at >= 0.8)
```
- k_base is a piecewise-linear fit to the trend of Brazzel & Henderson (AGARD CP-10, 1966) and Dempsey (1976) power-on base-pressure data (Hoerner Ch. 3)
- applied **only to the plume base**: the exposed base of the aft-most on-axis core component; fin trailing edges, forward steps and pod bases are not reduced. If that component has no exposed base, there is no reduction
- applied after the Chapman laminar blend
- `thrustLevel` = smoothstep(T / (0.15 T_max)) of the burning **core** motors (coaxial pods count as core), so it is 1 throughout the burn and ramps to 0 only in the tail-off; set by the shared stepper class, so RK4 and RK6 both fill it
- nozzle ratio = total nozzle exit area of the burning core motors / aft base area of the aft-most core component; NaN (unknown) unless the RASAero import supplied nozzle exit diameters, in which case A_e/A_b = 0.3 is assumed (retained base drag 0.4; the old default was 0.15)

The reduction applies at all Mach, including subsonic flights. On the merged model switching it off raises the SimVReal mean apogee error from 6.25% to 6.92% (supersonic flights over-dragged without it; Proteus 6 and the over-predicted subsonic flights get worse with it).

**Pressure thrust (round 4 lane N).** With a known nozzle exit area the thrust is the curve plus (p_ref - p_amb) A_e per nozzle (Sutton & Biblarz Eq. 2-14), computed in the shared stepper class (`AbstractSimulationStepper.calculateThrust`), so RK4 and RK6 apply the same correction (RK6 used to leave it out; `PressureThrustSteppersTest`). p_ref is the launch-site pressure; `AblationConfig.thrustCurveSeaLevelReference` (default OFF) takes 101325 Pa instead, as RASAero II does ("RASAero II assumes the thrust curve in the rasp.eng file is a sea level thrust curve", Users Manual p. 93). A curve holds the pressure thrust of its own test stand, which motor files do not record. ON raises SimVReal MAE 5.47 -> 6.01 % (AeroPac 104K +3.6 -> +8.8, Qu8k +10.5 -> +15.5, Proteus 6 +3.3 -> +7.2), past the 5.75 % gate.

#### 5g. Forward-Facing Steps

**Faces inside the boundary layer (round 2, R4-BFLARE):** supersonic face drag of shoulders, flares and steps is inviscid theory (Taylor-Maccoll on the shoulder, Rayleigh pitot on steps), but a fin-can shoulder 3-12 mm high sits inside a 20-40 mm boundary layer. Each strip of the face is now charged at the Mach number and dynamic pressure of a turbulent profile at its height (1/7-power velocity, Crocco-Busemann temperature, delta from the Van Driest II momentum thickness), after Hoerner 1965 p. 5-6 Eq. 9. A 0.02 in step at M 1.6-2 gets face Cd 0.36 against Hoerner's measured 0.14 (Fig. 34) to 0.75 (Fig. 35); before, 1.49. The immersion is phased in over M 1.3-1.5, where the shoulder curve hands over from upstream's empirical data to theory, so subsonic drag is upstream's (`BoundaryLayerImmersedDragTest`).

A forward-facing step annulus is charged once, in `BarrowmanDragCalculator.calculatePressureCD`, as `calculateStagnationCD(M) * A_step`. `calculateStagnationCD` is a fit to the Rayleigh pitot Cp_max (tends to 1.839) times Hoerner's 0.85 disk factor; a test checks it against `NormalShockRelations` to within 1% for M 1.1-6 (D9). The former second stagnation and "recovery" terms in `SymmetricComponentCalc` were removed (B4). A step modelled as a zero-length expanding transition is still charged both ways, exactly as upstream does; this is kept for parity and noted in the code.

### 6. Skin Friction (`BarrowmanDragCalculator.java`)

#### 6a. Van Driest II Compressible Transformation (Production Method)

| Regime | Model | Reference |
|--------|-------|-----------|
| Subsonic (M <= 0.9) | Upstream incompressible Cf with `1 - 0.1 M^2` correction | Original OpenRocket |
| Transonic (M 0.9-1.1) | Smoothstep blend (C1) | -- |
| Supersonic (M >= 1.1) | Van Driest II average Cf | NASA TN D-6945, Hopkins (1972) |

**Van Driest II method** (`vanDriestIICf()`): the length Reynolds number is transformed to an incompressible one, `Re_bar = F_x Re` (Eq. 7), the Karman-Schoenherr formula `0.242/sqrt(CF) = log10(Re CF)` (Eq. 1) is solved by Newton-Raphson for the incompressible **average** coefficient, and `CF = CF_bar / Fc` (Eq. 4) transforms back (D2). The average, not the local cf of Eq. 2, is returned because it multiplies the whole wetted area.

Key parameters:
- Recovery factor: r = 0.88 (TN D-6945 recommendation)
- Adiabatic wall temperature: `Tw = Te * (1 + r*(gamma-1)/2 * M^2)`
- `Fc = r*m / (arcsin(alpha) + arcsin(beta))^2` (Eqs. 8, 12-17)
- `F_theta = mu_e/mu_w` from Sutherland's law (Eq. 10); the Keyes form is an alternative viscosity law, not an extra factor, and the former extra `sqrt(Te/Tw)` is gone
- `F_x = F_theta / Fc`

With the average Cf and the smoothstep blend, `Cf(1.1)/Cf(0.9)` is 1.01; it was about 0.86 before (a friction dip through the blend).

**Perfect finish:** `compressibleTransitionCf` combines turbulent Van Driest II with a compressible laminar Blasius term `1.328/sqrt(Re*) * Te/T*` (Eckert reference temperature with laminar recovery factor sqrt(Pr), i.e. the Chapman-Rubesin factor), in the Prandtl-Schlichting mixed-plate form, so the laminar benefit continues through Mach 1.

**Rough-wall floor:** `1 - 0.1 M^2` subsonically, Goddard (1959) `1/(1 + r*0.2*M^2)` supersonically, blended with the same weight. At M >= 1.1 it differs from the old `1/(1 + 0.18 M^2)` by under 1%.

**Validation:** `VanDriestIISkinFrictionTest`, plus a test against a hand-written TN D-6945 reference (`d2VanDriestReturnsAverageCfWithSutherlandFtheta`). Experimental comparison against NASA TN D-5089 floating-element balance data (12 points M 6.5-7.4).

#### 6b. Boundary Layer Transition and Form Factor

`laminarFraction()` uses the Michel transition Reynolds number `3e6 / (1 + 0.045 M^2)`. For non-perfect-finish rockets the laminar fraction is capped at 0.05 and friction is multiplied by `1 - 0.6 f_lam` (a pragmatic HPR cap; see calibrated constants). Body friction is multiplied by Hoerner's streamlined-body form factor `1 + 1.5/(L/d)^1.5 + 7/(L/d)^3` (Hoerner 1965, Eq. 6-21) in place of upstream's `1 + 1/(2 L/R)`; L and d come from the overall body. For short, wide bodies this is much larger than upstream's factor (+93% body friction on the L/d ~ 1 "Base drag hack" example).

### 7. Fin Pressure, Wave and Base Drag (`FinSetCalc.java`)

#### 7a. Linear-Theory Thickness Wave Drag (Production Method)

`FinSetCalc.waveDragPlanformCD()` (F10), referenced to planform area:
```
C_Dw = K * (t/c)^2 * g(m) / beta,     m = beta * cot(Lambda_LE)
g(m) = m                          subsonic leading edge, m <= 1   (DATCOM Eq. 4.1.5.1-l)
g(m) = m / sqrt(m^2 - 1)          m >= 1.5; simple-sweep theory (R.T. Jones, NACA Rep. 863),
                                  equal to K tau^2 / sqrt(M^2 - sec^2 Lambda); 1 (Ackeret) when unswept
cubic Hermite bridge (C1) for 1 < m < 1.5
```
Section factor `K = c (1/x1 + 1/x3)`:
- AIRFOIL (biconvex): K = 16/3
- ROUNDED: none (a plate with half-round edges; its flat faces carry no axial force, `AblationConfig.roundedFinPlateSection`, default ON since round 4 lane N; OFF charges the biconvex K = 16/3 too)
- HEXAGONAL with unknown bevel: double wedge, x1 = x3 = c/2, K = 4
- HEXAGONAL with a known bevel length (`FinSet.getLeadingEdgeBevelLength()`, from RASAero `FX1`): x1 = x3 = bevel (a symmetric profile is assumed; the RASAero trailing-edge bevel `FX3`, usually shorter, is not imported)

For HEXAGONAL fins the drag is split into leading- and trailing-edge wedge terms. The leading-edge term is capped at the square-edge stagnation value `Cp_stag cos^2(Lambda_LE)`; the trailing-edge term is capped at the blunt base CD.

**Area-rule linear theory (lane G, 2026-10; `FinThicknessWaveDrag`, switch `AblationConfig.finWaveDragAreaRule`, default ON).** The simple-sweep formula above is no longer the production method above M 1.2; it remains as the switch-off path and for the section scaling of the transonic law. The formula charged a subsonic-leading-edge fin K tau^2 cot(Lambda_LE), a constant that ignores the ridge lines, the trailing edge and the tip, and gives the 6 % 60 deg delta of TN 3650 about 55 % of both Puckett-Stewart theory and the flight data. Now:
- The fin and its mirror image in the body form a thin wing; its thickness wave drag is the exact linear-theory value from Hayes' supersonic area rule, D/q = (2/pi) Integral_0^beta D(k) dk / sqrt(beta^2 - k^2), with D(k) the von Karman drag of the equivalent bodies cut by the planes x = x0 +- k y. The thickness slope is constant on each planform region (bevels of the plate for HEXAGONAL, a 6-segment polygon inscribed in a biconvex arc at t/MAC for AIRFOIL/ROUNDED, rescaled to K = 16/3), so S' is piecewise linear and the von Karman integral is closed-form. D(k) is tabulated once per geometry (clustered about the edge slopes, where it is singular) and cached.
- Linear theory's edge-sonic kinks are not realised in practice (ARC C.P. 313, Sec. 2.2). Within each edge's transonic band |M_n^2 - 1| < ((gamma+1) theta_n)^(2/3) the drag is the average of linear theory over the band (a moving average in beta whose half-width fades to zero C1 two half-widths away).
- HEXAGONAL fins keep the former nonlinear bounds: the leading-edge regions' share (their own drag plus half the interaction) is capped at Cp_stag cos^2(Lambda_LE) and the trailing-edge share at the blunt-base CD. Planform from the fin outline (at most 5 span stations), span measured from the root chord line (the body surface is the reflection plane).
- The transonic law's sonic value W1 uses max(simple-sweep limit, area-rule M 1.2 value) as linear theory's sonic value (in both TN 3650 and TN 3320 the drag at M 1.0-1.05 is at least its M 1.2 level); the area rule's own M -> 1 limit (fin-alone slender-wing drag) is not used.

Validation (`FinThicknessWaveDragTest`, `NacaTn3650FinWaveDragTest`): C.P. 313's exact results (rectangular wing 4 tau^2/beta and infinite swept wing within 1.5 %) and its charts (Figs. 2(d), 4(a): 9 points within 3 %); NACA RM L55D13's seven 6 % delta wings at M 1.62/1.93/2.41 (wave drag = measured C_D,min less Henderson's laminar/turbulent friction): mean |error| 10.6 %, against 20 % for unsmoothed linear theory and 23 % for the simple-sweep formula; TN 3650 6 % deltas (ridge 0.2/0.5/0.8) mean error 17 % (simple sweep 28 %). The steep-wedge gap behind a subsonic leading edge (L55D13 wing 6B, 45 deg in the normal plane, 45 % low at M 1.62-1.93) is closed by the face drag below.

**Face drag of steep leading-edge wedges behind a subsonic edge (lane H, 2026-10; `FinSetCalc.subsonicEdgeWedgeFaceCD`, switch `AblationConfig.subsonicEdgeWedgeFaceDrag`, default ON; HEXAGONAL only).** With M_n = M cos(Lambda_LE) < 1 linear theory returns the wedge face's compression through the suction round the convex corner at the end of the wedge (an infinite swept wing with subsonic edges has no wave drag). A corner turning the normal flow by theta_n = atan(tan(theta)/cos(Lambda_LE)) of 20-60 deg (plate bevels) separates, and the face keeps its pressure. By the independence principle the face then carries the modified-Newtonian drag of the normal flow, frontal coefficient Cp_max(M_n) sin^2(theta_n) cos^2(Lambda_LE) (Cp_max the stagnation pressure coefficient, isentropic below M_n = 1). This is the drag the area rule's edge-sonic averaging represents as the edge approaches sonic, so the term is reduced by the largest lift the averaging has given the leading share at this or any lower Mach number (`FinThicknessWaveDrag.leadingAveragingLiftPlanformCD`) and vanishes once that lift reaches it; a mirror of the detached-shock ramp fades it over M_n 0.85-1 for continuity. The leading-edge share stays capped at Cp_stag cos^2(Lambda_LE). Data (`SubsonicEdgeWedgeFaceDragTest`): NACA Report 1238 (Love; eleven 8 % double-wedge deltas, ridge at 18 %, M 1.62/1.92/2.40) and RM L55D13, 54 points. Behind a subsonic edge (36 points) mean |error| 17.0 % -> 10.9 %; with M_n < 0.7 (16 points, theta_n up to 52 deg) bias -22.6 % -> -9.0 %; with M_n 0.7-1 the averaged theory already meets or exceeds the data (Report 1238's thick wings +12 %) and the term is zero there; L55D13 10.6 % -> 6.2 %. Independent check: TN 3650's 20 % ridge wing (free flight) at M 1.2/1.3, -20/-26 % -> -9/-18 %. The simpler additive Newtonian term (applied at every M_n < 1) makes Report 1238 worse (22.5 % -> 24.4 %, near-sonic points +28 %) and was not adopted.

**Edge-sonic band to shock attachment (lane J, 2026-10; `FinThicknessWaveDrag.averagingHalfWidth`, switch `AblationConfig.finWaveDragAttachmentBand`, default ON).** Lane G's averaging was 25-34 % high on Report 1238's thick wings from M_n 0.8 to 1.3, while each wing's measured wave drag is nearly flat in Mach number. Love (Report 1238, p. 7): "until complete attachment of the shock is realized along the wing leading edge, the flow at or near the leading edge is physically similar to the flow over two-dimensional wings at high subsonic Mach numbers"; Hoerner (pp. 16-28/29) finds "extended humps" in place of linear theory's peaks. The small-disturbance band ends near M_n 1.4 for a 20 deg normal-plane wedge, but its shock attaches only above M_n 1.8 (NACA Report 1135, theta_max(M_n) = theta_n); the two agree only for thin edges (TN 2339: attachment at (M^2 - 1)/((gamma+1) theta)^(2/3) = 1.19). A leading edge's band now runs to its attachment Mach number (unbounded above 45.6 deg), the window may span the band down to M = 1 (formerly at most beta/2), and an edge sets the window only while its own sonic kink is within reach (fading out C1 over one more window width; without this a short nearly streamwise tip segment of the RM-10's fin set the whole fin's window). Data (`EdgeSonicAttachmentBandTest`, `NacaTn3650FinWaveDragTest`), mean |error| (bias), lane G band -> attachment band: Report 1238 18.7 % (+12.8) -> 5.8 % (+2.5); RM L55D13 6.2 % (-2.2) -> 6.0 % (-2.2); both, by M_n: < 0.7 9.0 -> 5.1, 0.7-0.9 10.8 -> 6.1, 0.9-1.1 18.6 (+18.6) -> 3.6 (-0.8), 1.1-1.4 22.7 (+21.2) -> 5.7 (+3.6), >= 1.4 (4 points) 9.4 -> 14.3; TN 3650 6 % wings (free flight, not used in choosing) 15.7 % -> 13.2 %; RM-10 fin increment (Report 1160) M 1.49-1.98 -11/-8/-6/-7 % -> -11/-8/-6/-3 %. Corpus: MAE 5.42 -> 5.47 % (L500 -1.9 -> -2.1, FMJ 1/2 +0.3, Qu8k and DDT +0.2).

**Leading-edge bound at the edge-normal Mach number (lane J, 2026-10; `FinSetCalc.leadingEdgeStagnationCapCD`, switch `AblationConfig.finLeadingEdgeCapNormalMach`, default ON; HEXAGONAL).** The leading-edge share's bound Cp_stag cos^2(Lambda_LE) took Cp_stag at the freestream Mach number. By the independence principle (Jones, Report 863; exact for inviscid flow past an infinite swept edge, a Galilean change of frame) a swept face sees the normal flow alone, so the bound is 0.85 Cp_max(M_n) cos^2(Lambda_LE), as the leading-edge radius and detached-shock terms already use; Cp_max is now the exact isentropic / Rayleigh pitot coefficient (the upstream polynomial jumps by 0.5 % at M = 1, which with M_n would put a step at the sonic leading edge). The freestream bound is 19 % higher at M 2 on Kinsel's 53.6 deg edge; the bound binds on 45 deg plate bevels from M 1.45. No measured drag of a thin steep bevel strip near M_n 1 was found to confirm it directly; the delta-wing data above do not bear on it (their leading wedges are 10-55 % of the chord, not edge strips, and the bound is not applied to them). Corpus: MAE 5.42 -> 5.53 % (Kinsel +13.1 -> +15.2, FMJ 1/2 +0.2-0.3). Both changes: 5.57 %.

**Transonic (lane E, 2026-10; `FinSetCalc.transonicWaveDragPlanformCD`, `TransonicFinWaveDrag`, switch `AblationConfig.transonicFinWaveDrag`).** The former blend, zero at M 0.9 to the linear-theory value at M 1.2, gave thin swept fins a quarter of their supersonic wave drag at M 1.0, where Welsh's 60 deg delta wings (NACA TN 3650, Figs. 5-6) and the NACA RM-10 (TN 3320) carry all of it. Now:
- At M = 1 the fin carries W1 = min(linear theory's limit as M -> 1+, the transonic-similarity value of an unswept wing of the same aspect ratio and thickness). A swept edge is subsonic just above M 1, so linear theory has the finite limit K tau^2 cot(Lambda_LE); for an unswept edge it is singular and the similarity value applies, scaled from the chart's section family by the ratio of linear-theory drags at M 1.2.
- Below M 1: W1 times the subsonic flank of the transonic similarity function C_Dw/tau^(5/3) = F(xi, A tau^(1/3)), xi = sqrt|M^2-1|/tau^(1/3) (DATCOM 4.1.5.1-B, Fig. 4.1.5.1-29, from Rand RM-604 and NACA Report 1253), normalised at M 1. The rise starts at xi = -1.5 (M 0.83 at tau 0.05, M 0.91 at tau 0.02). The last half unit of xi is faired in M (C1, zero slope at M 1), since the chart's finite slope in xi is an infinite one in M. Nothing below M 0.8 (fins thicker than about 6 % take up the flank from its M 0.8 value), so subsonic parity is unchanged.
- M 1 to 1.2: cubic Hermite from W1 (zero slope) to linear theory's value and slope at M 1.2 (DATCOM's end of the transonic range). Unchanged from M 1.2 up.

Validation: `TransonicFinWaveDragTest` (the DATCOM sample problem for the TN 3529 A = 4 wing within 0.2 in F; ten TN 3529 Fig. 14 points for 4 % and 8 % unswept wings within 35 %), `NacaTn3650TransonicFinDragTest` (rise complete at M 1.0, small at M 0.9; ORP's supersonic level for the 6 % delta is about 60 % of the measured one, a limit of DATCOM Eq. 4.1.5.1-l for delta wings with subsonic leading edges, not of the transonic law), `NacaRm10FinnedBodyDragBenchmarkTest` (fore drag at M 1.00 / 1.04: -5 % / 0 %, was -35 % / -26 %).

Compared with the former DATCOM implementation (`K/beta tau^2` for supersonic leading edges, `K cot(Lambda) tau^2` for subsonic), swept fins with supersonic leading edges now carry more wave drag (the `m/sqrt(m^2-1)` factor) and steeply beveled fins carry much more. This is the main reason the supersonic beveled HPR flights lost 3-5% apogee (SimVReal MAE 5.96% -> 5.60% with K forced to 4).

**Validation:**
- `AckeretFinWaveDragBenchmarkTest`: the unswept case equals the independent Ackeret formula; swept cases follow the `m/sqrt(m^2-1)` ratio
- `NacaTn3650FinWaveDragTest`: 12 free-flight experimental points from NACA TN 3650 (Welsh 1956), 60-degree delta wing, t/c=0.03 and 0.06, M 1.1-1.6; tau^2 scaling verified at 4.00x

#### 7b. Leading-Edge Bluntness Drag

- ROUNDED: upstream's round-leading-edge correlation (Barrowman; Niskanen Eq. 3.89), the front of a cylinder of diameter t. Holder and Chinneck's semicircular plate edge (Hoerner p. 16-17 Fig. 22, x/t = 0.5) has C_D 0.95 at M 1.4 and 1.09 at M 1.8 on its frontal area, against 0.99 and 1.07 (`AirfoilRoundNoseDragTest`)
- AIRFOIL: the same correlation by default. `AblationConfig.airfoilNoseRadius` (round 4 lane N, default OFF) keeps it to M 0.8 and above that charges the modified-Newtonian half cylinder (2/3) Cp_max(M_n) (2r) of the NACA four-digit nose radius r = 1.1019 (t/c)^2 c (Abbott & von Doenhoff Sec. 6.4) of each chord strip, with upstream's term faded out by a smoothstep over M 0.8-1.0; the rest of the section keeps the biconvex wave drag. Against NACA RM L9L16 (two-dimensional NACA 65-009 pressure drag, Fig. 12: 0.0476 / 0.0430 / 0.0416 at M 1.62 / 1.93 / 2.40) a 9 % section gives 0.0529 / 0.0460 / 0.0403 (+11 / +7 / -3 %), where upstream's cylinder gives 2.7-2.9 times the data. Off by default because the sounding corpus's Nike, Apache, Cajun and Deacon fins are AIRFOIL for want of a stated section and lose most of their edge drag (Nike-Apache 14.210 GI +8.3 -> +21.0 %, past the 20 % ceiling; Nike-Cajun UM +16.8 -> +48.0 %); SimVReal has no AIRFOIL fins. Transonically (M 1.0-1.3) the law is still 60-70 % above the measured drag of Alexander's AR 2.7 NACA 65-009 wing (RM L6J14 Fig. 6(b), less about 0.007 friction), and the 65-009 was measured below the circular arc there, which no additive nose term can give
- SQUARE: stagnation coefficient (Section 5g)
- HEXAGONAL: `hexagonalLeadingEdgeCD()`, below
- All times `cos^2(Lambda_LE)` and the `span * thickness` area

#### 7c. Blunt Leading-Edge Wave Drag for HEXAGONAL Fins

`FinSetCalc.hexagonalLeadingEdgeCD()`. The HEXAGONAL (double-wedge) branch previously returned zero leading-edge drag unconditionally, on the stated assumption that such fins are sharp -- "the thin wedge angles typical of supersonic fin stock (< 5 deg)". That is true of machined airfoil stock and false of fins cut from plate and chamfered. A-601 Kinsel runs 0.25 in fins with a 0.125 in bevel: a **45 degree** half-angle, nine times the assumed limit, and the bluntest fin edge in the validation corpus.

The `CrossSection` enum cannot distinguish a 2 degree wedge from a 45 degree chamfer, so `FinSet.getLeadingEdgeBevelLength()` was added to carry the bevel length (RASAero's `FX1`, DATCOM's x1). It is populated by the CDX1 importer, which previously discarded the field entirely -- `FIN_FX1`, `FIN_FX3` and `FIN_LE_RADIUS` existed as constants but appeared only in the exporter.

Model, applied only when the bevel length is known:

```
M_n     = M cos(Lambda)                         simple sweep (Jones, NACA Rep. 863)
theta_n = atan(tan(theta) / cos(Lambda))
if M_n <= 1                        -> 0         subsonic LE: no bow shock
if theta_n <= theta_max(M_n)       -> 0         attached; carried by the wedge term of 7a
else  max(0, Cp_max(M_n) sin^2(theta_n) - wedge term) * weight
```

`theta_max` is the shock-detachment limit from the theta-beta-M relation (NACA Report 1135), tabulated once for M 1-20 (step 0.01) in `FinSetCalc.ThetaMaxTable` (F14); `Cp_max` is the same stagnation coefficient the SQUARE branch uses. When the shock detaches, the attached-wedge drag of Section 7a is **kept** and only the excess of the Newtonian value over it is added (review fix F10-hex-detached-dip), so the leading-edge drag never dips at detachment. The caller applies the `cos^2(Lambda)` sweep factor and the `span * thickness` reference-area scaling. Two one-sided smoothstep ramps (LE-normal Mach 1.0-1.15, and detachment over `theta_max` to `1.2 theta_max`) exist purely for `Cd(M)` continuity.

**Where the bevel length is unknown the original sharp-edge assumption is retained.**

**Persistence.** The bevel is saved to `.ork` as `<leadingedgebevellength>` and written back to RASAero as `FX1`, but only when it is actually known: fins that never specified one stay `NaN` and emit no element. It is also carried through `FinSet.copyFrom`, which covers undo/redo and the trapezoid-to-freeform conversion that the CDX1 importer performs for any fin mounted on a transition. `FinSetBevelPersistenceTest` pins all of these. The bevel is not editable in the GUI -- it is import-only.

**Validation:** `HexagonalFinLeadingEdgeTest` (now isolating the blunt-edge term with fin wave drag switched off) -- the term matches a hand-computed modified-Newtonian value to within 10%; it is identically zero for a subsonic leading edge, for a sharp (< 5 deg) wedge, and for unspecified geometry; it is monotonic in bluntness; and the sampled slope stays within the smoothstep bound.

**Corpus effect.** When this term was introduced (before the release fixes) A-601 Kinsel moved from +8.7% to +4.2%. After the release fixes (F10 wave drag, power-on base drag) Kinsel is at **-2.2%**.

#### 7d. Fin Base and Junction Drag

- **Trailing-edge base drag** (F3, F4; round 4 lane A): per fin, `C_DB,2D * span * t_te / Sref`, multiplied once by the fin count by the caller. t_te = t for SQUARE, t/2 for ROUNDED (upstream's value, kept: Hoerner 1965 Fig. 13-10 gives 75-80% for rounded fuselage ends at forebody drag C_fB ~ 0.5, where rounding matters least, and a section faired into a round edge, the reversed NACA 0012 of Fig. 6-28, keeps about an eighth; fins sit between at C_fB 0.1-0.3), 0 for AIRFOIL/HEXAGONAL, or the explicit `FinSet.getTrailingEdgeThickness()` when set (RASAero "Hexagonal Blunt Base" and "Single Wedge" imports set it).
- **Two-dimensional base coefficient** `C_DB,2D` (`TwoDimensionalBaseDrag`): a blunt fin trailing edge is a planar base, not the axisymmetric body base the term used before (0.12 + 0.13 M^2, Devan-Ashwood). Planar bases carry two to three times the axisymmetric base drag at low supersonic Mach (Chapman, NACA RM A51J25 p. 17) and a vortex-street suction subsonically:
  ```
  C_DB = R(M) [1 - a(M) (1 - f_v)] - dP(M, X) * 2/(gamma M^2),   0 <= C_DB <= vacuum
  ```
  R(M): thin-boundary-layer straight-section curve, the flight data of Morrow & Katz (NACA TN 3548 Fig. 6) to M 1.2 and Chapman's turbulent correlation (RM A51J25 Fig. 7, pb/p') from M 1.3, monotone cubic Hermite; the M 0.98 spike of TN 3548 is represented by its M 1.0 value (0.77). f_v = min(1, 0.135 C_fB^(-1/3) / 0.546): Hoerner Eq. 3-39 for blunt trailing edges, C_fB being the fin's own skin friction (no junction term) on the base area; TN 3548's subsonic level is Eq. 3-39 at C_fB = 0.015, a largely laminar layer, as Hoerner (p. 3-22) reads those flights. a(M) = 1 to M 0.95, smoothstep to 0 at M 1.3 (Hoerner Fig. 16-12: the supersonic mechanism from about M 1.3). dP = 0.0346 (M - 1.32)(X - 0.5), X = c_MAC / (h Re_c^(1/5)): Chapman, Wimbrow & Kester, NACA Report 1109 Fig. 8 (slopes 0.0072, 0.0237, 0.0618 at M 1.5, 2.0, 3.1; M held to 1.32-3.1 and X to 0.5-4.5). `AblationConfig.twoDimensionalFinBaseDrag` (default on) restores the old charge.
  Validation (`TwoDimensionalBaseDragTest`): Report 1109 Fig. 8 within 5% (9 points), TN 3548 flight at M 1.3-1.6 within 3%, Love RM L53C02 Fig. 5 compilation (Goin RM L52D21) within 5% at M 1.4-3.0, Hoerner Eq. 3-39 exactly. Whole vehicle: Basic Finner (ADA636861, blunt 0.08-cal trailing edges) MAPE 14.3% -> 7.6%. Against RASAero II's FinBase on the probe fins (D9/D11, 0.125 in): ORP 0.032 / 0.051 / 0.066 / 0.050 / 0.034 / 0.018 / 0.010 at M 0.8 / 1.05 / 1.2 / 1.5 / 2 / 3 / 4, RASAero 0.046 / 0.073 / 0.072 / 0.055 / 0.037 / 0.019 / 0.014 (it holds 0.289 on the base area subsonically and is at the vacuum value from M 4).
  Open: straight-section data (TN 3548, Dugan RM A52E01, Goin RM L52D21 in Hoerner Fig. 16-11; the blunt wedge of Hoerner Fig. 6-28) put the subsonic planar base at 0.5-0.7, about twice Eq. 3-39 with a turbulent C_fB. Using that level (f_v = 1) raises SimVReal MAE from 6.22% to 6.82%; not adopted.
- **Fin-body junction drag** (Hoerner 1965 p. 8-10 Eq. 12, Fig. 23): `t^2 * max(0, 0.75 t/c - 0.0003/(t/c)^2) / Sref` **per fin** (`FinSetCalc.junctionDragArea`). Hoerner's fit is negative below t/c ~ 7.4% (every HPR fin); it is floored at zero rather than credited. It replaced `Cf * 0.28 (t/c_root)^0.33 * c_root * t`, which had been attributed to Hoerner but is not in the book (2026-10 drag audit). Corpus effect: none above 0.03%.

### 8. Shock Geometry Pre-Pass (`ShockGeometry.java`)

At supersonic speeds, computes local flow conditions along the core body chain (S1, S5):

1. **Nose shock:** Taylor-Maccoll cone shock for the tip half-angle, or a normal shock when detached
2. **Surface marching:** 20 strips per component, tracking M, p, T and the accumulated total-pressure loss
3. **Expansions:** Prandtl-Meyer where the surface turns away from the flow
4. **Compressions:** weak oblique shock up to theta_max; beyond it the detached shock is taken as the strong-branch oblique shock whose wave angle moves linearly in the excess turn from the max-deflection angle to 90 deg (normal shock for a forward-facing step), so the wall state is continuous through detachment (Vincenti & Wagoner, NACA Report 1095). A hard switch to a normal shock at theta_max used to step fin CNa by 10-20 % (`ShockGeometry.compressionShock`)
   - **Aft-facing surfaces** (boattails, reducers): the stream follows the surface only up to the Chapman-Korst free-shear-layer angle for the Mach at the start of the aft-facing run (Korst 1956, turbulent mixing, phi_d = 0.587, zero initial boundary layer: 5.0 deg at M 1, 12.4 deg at M 2.5, 5.4 deg at M 10), then runs separated and reattaches on the next tube through a shock of the same angle (`ShockGeometry.separationTurnAngle`). Following the vertical aft end of an ellipsoid / Haack / power reducer inviscidly expanded the stream to vacuum and recompressed it by 90 deg.
5. **Pressure recovery downstream of a corner onto a cylinder:** static pressure relaxes exponentially toward freestream, `p = 1 + (p2 - 1) exp(-(x - x2)/lambda)`, with lambda from the second-order shock-expansion method (Syvertson & Dennis, NACA TR 1328 / TN 3527 Eq. 4): `(dp/ds)_2 = (B_2/r)(Omega_1/Omega_2) sin(delta_1)`. lambda is bounded to 0.25-2 body diameters; the upper bound caps the computed length for most cases above about M 3. Recovery carries across consecutive tubes.
6. **Behind a detached shock** the subsonic surface flow accelerates to sonic where the surface first turns away from it (at a corner onto a cylinder, or along a shaped nose or transition) and expands by Prandtl-Meyer beyond, so there is no jump at shock attachment. Before, a shaped nose behind a detached tip shock never re-expanded the flow, and fin CNa jumped by up to 180 % at the attachment Mach.
7. Because the total-pressure loss of the shocks crossed is kept, **the recovered Mach ends slightly below freestream** (3:1 cone-cylinder at M 2: 2.19 at the shoulder, 2.004 three calibers aft, 1.99998 far aft). Fins at M 1.02-1.12 read within 2% of freestream. Before S1, there was no recompression and the fins of Full Metal Jacket read local M 2.3-3.6 at freestream M 1.1-2.1.
8. **Dynamic pressure ratio** `q_local/q_free = (p_local/p_free) * (M_local/M_free)^2` is reported but not applied to fins (Section 9b).
9. **Blending:** all station values are blended **linearly** toward freestream between M 1.0 and 1.1 (continuous, not C1).

The station layout depends only on geometry, which the per-calculator `ShockGeometry.Cache` (0.002 Mach grid, 512-node LRU, cleared on `voidAerodynamicCache`) relies on (S6).

**Validation:** `ShockGeometryLocalFlowValidationTest` -- cone surface Mach matches Taylor-Maccoll exactly and the shoulder expansion matches Prandtl-Meyer, 6 cases M 2-5, theta 10-20 deg (sample point at the shoulder); `ShockRecoveryLengthTest` checks the recovery length against a hand computation (not against the report's tabulated pressures).

### 9. Supersonic Stability Corrections

#### 9a. Body CNa/CP (`SymmetricComponentCalc.java`)

- **Potential term:** Barrowman area-change CNa at the Barrowman CP, at all Mach. For contracting transitions (boattails) the negative CNa is faded to zero by a smoothstep over M 0.8-1.3 (as RASAero II does).
- **Viscous crossflow term** at the planform centroid, `k * (A_plan/A_ref) * sin^2(alpha)`: k = 1.1 (Galejs, upstream) up to M 0.8, blended by a smoothstep over M 0.8-1.2 into Jorgensen's `eta * Cd_c(M sin alpha)` (NASA TR R-474, Eq. 1), used at every Mach above (B1). eta comes from an Allen & Perkins / TR R-474 table on the L/D of the whole symmetric-component chain; Cd_c from a table (1.20 at low crossflow Mach, rising to 2.0 at supersonic crossflow Mach). Body tubes get the crossflow term again (upstream behaviour).
- The component CP is the normal-force-weighted mean of the two terms at every Mach; the former 30% shift toward the planform centroid is gone (B8).
- **Nose-cylinder supersonic lift (round 2, P2, `NoseCylinderSupersonicLift`):** a pointed nose carries supersonic lift onto the cylinder behind it. CNa and its CP come from DATCOM figures 4.2.1.1-21a/b and 4.2.2.1-23a/b (digitized), faded in over M 1.0-1.2 and equal to slender-body theory at beta = 0; afterbody length is limited to the charted range. The afterbody is the cylinder of the active body, cut where it ends (a separated booster no longer counts; round-2 review). The cone-cylinder chart is used for noses as full as the x^(3/4) power nose or less (volume / enclosing cylinder <= 0.4): cones, power n >= 3/4, and near-conical secant ogives and parabolic noses (OpenRocket's ogive and parabolic with parameter 0 are cones); others take the ogive-cylinder chart. Ellipsoid noses are blunt, outside both charts, and take the ogive chart. Arcas fins-off check (TN D-4014 fig. 5a, +/-4 deg secant): M 2.96-4.63 error -13/-20/-28% before, +14/+10/-1% after; at M 1.5-1.8 the model is +62/+53% high because Jorgensen's viscous term overpredicts at low crossflow Mach (not tuned).

Before B1 the fork set the crossflow factor to 0 from M 1.3. Restoring it is physically standard (upstream applies K = 1.1 at all Mach) but moved the CP forward with alpha at supersonic speed, and with the fin lift then at half of linear theory (Section 9b) Proteus 6, the MESOS sustainer and Arcas had a negative margin near peak Mach and MESOS and Arcas diverged. Round 2 traced this to the fins, not the body term: with the two-face fin lift, NACA 1307 carry-over and nose-cylinder lift, the MESOS sustainer margin at M 4.32 goes from -0.97 to +0.96 cal (0 deg), Proteus 6 at M 2.87 from +0.27 to +2.65 cal, the Arcas secant at M 2.54 from -0.34 to +1.27 cal.

#### 9b. Fin CNa (`FinSetCalc.java`)

**Supersonic (M >= 1.5):** Busemann second-order coefficients in **closed form at any Mach** (F8; the tables and their interpolator are gone):
```
K1 = 2/beta
K2 = ((gamma+1) M^4 - 4 beta^2) / (4 beta^4)
K3 = ((gamma+1) M^8 + (2 gamma^2 - 7 gamma - 5) M^6 + 10 (gamma+1) M^4 + 8) / (6 beta^7)
CNa1 = 2 A_fin (K1_eff + K3 alpha^2) / A_ref
```
**Both faces (round 2, P3):** the normal force on a thin panel is the pressure difference between its faces, `Cp(alpha) - Cp(-alpha) = 2 K1 alpha + 2 K3 alpha^3`; the K2 terms cancel. The linear part is Ackeret's 4/beta lift slope (NACA Report 1307; NASA TM X-653 eq. 8). Barrowman's `K1 + K2 alpha + K3 alpha^2` is the windward face alone, half the panel lift; this error was shared by upstream OpenRocket and every earlier fork model. Supersonic roll damping uses the same two-face sum, so the equilibrium spin is unchanged. Basic Finner range CNa against all eight ADA636861 Table IX multiple-fit groups (M 1.08-4.30): MAPE 11.2%, 9.6% for M >= 1.8 (model 10-16% low at M 3.1-4.3, 15-17% low at M 1.08-1.29). The 7.5% quoted before was over eight single shots at M 1.85-3.75 that had been labelled Table IX.

At M 8, K1 = 0.252 (the old table gave 0.417), and an unswept fin now gives CNa(8)/CNa(6) = sqrt(35/63).

**Subsonic leading edge** (F9): `K1_eff = K1 * pi m / (2 E(sqrt(1 - m^2)))` for m = beta cot(Lambda_LE) < 0.9 (Stewart 1946; Puckett & Stewart, NACA TN 1424; E by the arithmetic-geometric mean), 1 (Ackeret) for m > 1.1, cubic Hermite bridge between. This replaces the fitted exponential "K1 floor" (K1_FLOOR_MAX/ASYMPTOTE/DECAY). A 70 deg fin at M 5.82 now gives K1 = 2/beta exactly, where the old floor was 44% higher.

**Transonic (M 0.9-1.5):** cubic Hermite between the Barrowman subsonic value at M 0.9 and the supersonic value at M 1.5, matching value and slope (the slope includes the K2/K3 alpha terms). This replaces Barrowman's quartic with a forced zero second derivative.

**Local flow (F6, review fix F-local-q):** CNa, SBLI and CP are evaluated at `M + w * (M_local - M)` with `w = smoothstep(|M_local - M| / 0.1)`. The body-surface dynamic-pressure ratio is **not** applied: ShockGeometry describes the stream tube at the body surface (the entropy layer behind a shoulder), while most of the fin span lies outside it; applying it moved the CP of fins behind the MESOS flare forward by about 17 cm at M 3. With shoulder recompression (Section 8) local Mach at most fins is within a few percent of freestream, so the correction is small except behind strong compressions.

**CP position:** upstream Barrowman (quarter chord to M 0.5, polynomial to M 2, `(A beta - 0.67)/(2 A beta - 1)` above).

**Roll damping:** subsonic and supersonic branches with the same closed-form K1-K3; the transonic value interpolates linearly between the subsonic branch evaluated at exactly M 0.9 and the supersonic branch at exactly M 1.5, so it is continuous at both ends (F11). Mach-cone effective span `min(span, c_root sqrt(M^2 - 1))` supersonically.

**Validation:** `NasaTmX653K1FloorTest` checks the sharp-fin increment `N_B C F_S - N_B C` of NASA TM X-653 (figs. 11a and 3a) at +/-20%: 1.72 vs 1.47 /rad at M 4.06 (+16.9%, outside the +/-15.6% reading uncertainty there), 1.28 vs 1.15 at M 5.82 (+11%, within +/-19.9%); the one-face model gave 0.66 and 0.46, 55-60% low. The forebody is subtracted, so this does not check the nose-cylinder lift (see Known limitations). The test's former reference values ("NSCFB, fig. 5", 0.078/deg) do not appear in the report and were replaced. `StaticMarginValidationTest` (whole vehicle): Arcas TN D-4014 configuration 1 (re-digitized from figs. 5b and 7), M 1.8-4.63, CNa MAPE 12.2% and xCP MAE 2.2 %L (release: 32.0% and 5.3 %L); Basic Finner CNa MAPE 11.2% (Table IX, M 1.08-4.30), and the transonic single shots at M 1.05-1.38 (-14..-24% to M 1.25, within 5% at M 1.33-1.38) are tracked as a residual. The repo CSV `paper/data/csv/arcas_wind_tunnel_combined_2026_05_02.csv` has supersonic CNa about half the plotted slopes and xCP off by up to 3 %L; it is not used. `FinCNaMachContinuityTest`: 16 configurations, M 0.1-8 in steps of 0.005, largest step 1.66% (the old code failed 11 of 16, with 56-67% steps at M 2.0).

#### 9c. Fin-Body Interference

Round 2 (P1) applies NACA Report 1307 (Pitts, Nielsen & Kaattari) in `FinSetCalc.computeFinBodyInterference`:
- **Below M 0.8:** Barrowman's `1 + tau`, `tau = r/(s + r)`, exactly as upstream (parity gate).
- **Above M 1.2:** the slender-body `K_W(B)` (eq. 18, recommended at every speed) plus the body carry-over `K_B(W)`. The carry-over is the slender-body value (eq. 21) where the eq. 22 parameter `beta A (1 + lambda)(1/(beta m) + 1)` is below 4, and the report's planar-model supersonic carry-over (eq. 23 for supersonic, eq. 25 for subsonic leading edges, integrated numerically in `PittsNielsenKaattari.supersonicCarryOver`) above 5, smoothstepped between and faded in over M 1.0-1.3 (the report and DATCOM 4.3.1.2 use slender-body theory transonically). The carry-over region is cut at the actual body end (`ShockGeometry.getBodyAftX`, active stages only; the component tree when there is no shock pass, and always for fins on a pod or side booster, whose body is not the main one), so the long-afterbody and no-afterbody cases (eqs. 24/30) are its two limits, and it acts at its own centroid. A root chord that overhangs the body end is cut along the chord as well (round-2 review; before, the afterbody was clamped at zero and the overhanging panel kept the flush-fin carry-over, +4-6% fin CNa).
- **M 0.8-1.2:** smoothstep blend, so CNa and CP are C1 in Mach.

The numeric integral matches the closed forms eqs. 24 and 26 to 0.2% (`SupersonicCarryOverTest`).

**Shape in Mach.** The total factor K_W(B) + K_B(W) is Barrowman's 1 + tau to M 0.8, rises to the slender-body (1 + tau)^2 by M 1.2 (up to 33% above 1 + tau), and falls where the planar supersonic carry-over takes over at eq. 22 parameter 4-5 (M 1.1-2 for typical fin cans), whose K_B(W) is 35-75% below the slender-body value there. For the `SupersonicCarryOverTest` fin can it is 1.333 / 1.778 / 1.773 / 1.644 / 1.488 / 1.422 at M 0.8 / 1.2 / 1.3 / 1.4 / 1.5 / 2, so it adds about +22% to the M 1.2-1.4 fin CNa on top of the strip-theory bridge of 9b. The rise is the subsonic parity floor (Barrowman leaves out the carry-over that slender-body theory and the report apply at every subsonic and transonic speed); the fall is Report 1307's own switch from slender-body to planar theory. The fall was not smoothed: carrying the planar value back into the transonic range would lower the M 1.0-1.3 CNa, where the model's Basic Finner CNa is already 14-24% below the range shots. `SupersonicCarryOverTest.interferenceFactorRisesToTheSlenderBodyValueThenFalls` pins the shape (no rise above M 1.2, no step above 2% per 0.005 Mach, never above (1 + tau)^2). The earlier attempt (fins lane, round 1) applied the slender-body K_W(B) alone, without carry-over and with the one-face fin lift; that changed CNa by at most 3.6% and was reverted.

#### 9d. Transonic Similarity (`TransonicSimilarity.java`)

Collapses fin CNa onto a universal curve (F1):
```
K_trans = (M^2 - 1) / (t/c)^(2/3)       freestream Mach, streamwise t/c (NACA Report 1153, finite span)
CNa_TS  = CNa_peak(A, t/c, Lambda_mid) * h(K_trans)
```
- CNa_peak: Helmbold-Diederich at beta = 0 with the mid-chord sweep (USAF DATCOM 4.1.3.2); the former unsourced thickness factor `(1 + 2.5 tau + 8 tau^2)` was removed
- h(K): monotone C1 cubic through a hand table (1.00 at K = 0, 0.70 at K = -2, 0.62 at K = 3); see calibrated constants
- weight = onset(K) (smoothstep over K -2..0) * decay(K) (0..8) * Mach fade (smoothstep over M 0.9-1.3) * thickness fade (smoothstep over t/c 0.005-0.015); the override is fully off by K = 8 (M 1.33 for t/c = 0.03, M 1.72 for t/c = 0.12)
- The old M < 2 gate and the sweep-normal `M cos(Lambda)` form are gone; the normal-plane form put a false second peak at M ~ 1/cos(Lambda) (2.3x linear theory for the TM X-653 fin at M 1.7). `computeKTrans` still offers it for infinite swept wings.

Below M 0.9 fin CNa is exactly Barrowman (F2).

**Transonic hump (known residual):** the cubic Hermite between Barrowman at M 0.9 and the two-face supersonic value at M 1.5, together with the similarity override and the interference factor of 9c (about +22% at M 1.2-1.4), peaks near M 1.3-1.5. It is model- and geometry-specific: the Arcas is +63% at M 1.5, the Basic Finner +5% at M 1.38 (17.2 vs 16.4) but 14-24% low at M 1.05-1.25. Strip theory has no tip losses at low `beta A`; not fixed.

### 10. Dynamic Stability (`BarrowmanStabilityCalculator.java`)

#### 10a. Pitch and Yaw Damping

**Applied model: linear strip-theory damping `Cm = (Cmq + Cm_alpha-dot) q d / (2V)`** about the CG, for pitch and yaw. For an axisymmetric body the yaw derivatives equal the pitch ones. The combined derivative is applied to the body angular rate, as in the 6-DOF projectile model of McCoy, *Modern Exterior Ballistics*, Ch. 9. The moment vanishes with the airspeed.
```
Cmq = sum over components: -2.0 * CNa_comp * arm^2 / d_ref^2,     arm = xCP_comp - xCG
Cm_alpha-dot = 0.4 * Cmq
```
The strip-theory sum (Tobak & Wehrend, NACA TN 3788; DATCOM 7.4.1) is used at every Mach. The former transonic augmentation `k = 1 + 2.5 exp(-((M-1)/0.15)^2)` (3.5x at M 1, no source) was removed in the round-2 integration: on top of the two-face fin lift it put the Basic Finner Cmq + Cm_alpha-dot at 4-6x the ADA636861 range data at M 1.05-1.12, and the data show no such peak (-322 at M 1.08, -307 at M 2.38). `BasicFinnerCmqBenchmarkTest` MAPE: 74.3% (release) / 89.3% (round-2 merge, with k) / **31.9%** (without k; gate ratcheted from 75% to 40%). The remaining error is +84..+124% at M 1.05-1.12, +17..+75% at M 1.25-1.85, and within -27..+28% from M 2.3 to 4.5. The M 1.05-1.12 excess is not a fin CNa excess: the model's Basic Finner CNa is 14-17% below the range data there. It comes from where the strip sum puts the lift (each component weighted by its arm squared; the model CP is 0.2-0.7 cal aft of the range CP, depending on the CG reference of the CMa data) and from the fixed Cm_alpha-dot = 0.4 Cmq; not diagnosed further. SimVReal moves by at most 0.2 pp.
The derivative is accumulated per instance in the normal-force pass, with no second pass. The arm is measured from the pitch centre, which the stepper now sets to the current CG. Before, the pitch centre was never set, so the derivative and upstream's heuristic both measured their arms from the **nose tip** (upstream does the same). With nose-tip arms the linear model was 2-5 times too strong. That is why light separated stages became stiff for the explicit stepper when the model was first tried before the lanes merged (SimVReal 4.38% vs 4.45%, but several stock simulations failed).

**Fallback:** upstream OpenRocket's quadratic heuristic `3 * mul * (q/V)^2` is used only where no damping derivative is defined. That means no component has positive CNa away from the CG, or a listener supplied the forces.
- `mul = 0.275 d_mean (x_cg^4 + (L - x_cg)^4) + 0.6 sum(min(N,4) A_fin |x_fin - x_cg|^3)`, divided by `A_ref d_ref`.
- The moment is limited to the static moment magnitude.
- The factor of 3 is upstream's.
- Yaw damping is limited by `hypot(Cm, Cyaw)`, and its sign in `BarrowmanCalculator` is corrected (S2).

**Stiffness:** the damping decays the lateral rates at `lambda = |Cmq + Cm_alpha-dot| q_dyn S d^2 / (2 V I_long)`.
- The RK4 and RK6 steppers limit the step to `1 / lambda`.
- The minimum step is 1/20 of the configured step. If it still exceeds `1 / lambda`, the applied damping is reduced to `lambda dt_min = 1`. The rate is then removed within a few steps instead of being overshot.
- With CG arms, neither bound is reached on the SimVReal corpus, the sounding-rocket corpus or the example rockets. `RotaryDampingTest` exercises it with a derivative imposed by a listener.

**Data:**
- `TYPE_PITCH_DAMPING_MOMENT_COEFF` and `TYPE_YAW_DAMPING_MOMENT_COEFF` hold the moments as applied.
- `TYPE_PITCH_DAMPING_DERIVATIVE` (`Cmq+Cmα̇`) holds the derivative as applied, including the stiffness cap (round-2 review: it held the uncapped value while the moments were capped). It is NaN where the heuristic stood in, under recovery and on the ground.

**Evaluation (release-fixes dd931ce32, seeded corpus):**

| Model | SimVReal MAE | Holdout (15) | Dev-lock (9) | Within ±10% | MESOS (ft) | Sounding (7 / 20) | Examples vs stored |
|---|---:|---:|---:|---:|---:|---:|---:|
| Heuristic, nose arms (before) | 6.25% | 4.37% | 9.37% | 19/24 | 49,702 | 54.8% / 35.3% | +1.70% |
| Linear, nose arms | 6.30% | 4.27% | 9.68% | 19/24 | 51,142 | 54.1% / 35.2% | +2.19% |
| Heuristic, CG arms | 6.25% | 4.39% | 9.37% | 19/24 | 49,643 | 54.8% / 35.3% | +1.65% |
| **Linear, CG arms (applied)** | **6.26%** | **4.35%** | **9.44%** | **19/24** | **50,139** | **54.7% / 35.3%** | **+1.83%** |

The linear model with nose arms causes 5 example failures if the stiffness bounds are removed. "Examples vs stored" is the mean apogee deviation from the apogee stored in each example file.

No constant was fitted.
- **SimVReal:** only AeroPac 104K moves by more than 0.3 pp (+1.8% to +2.5%). The linear damping holds a trim angle of attack proportional to the gravity-turn rate. The rocket therefore lags its flight path slightly, which lofts the trajectory.
- **Example rockets:** apogees move by -0.1% to +0.7% (mean +0.13 pp). The mean zenith angle at apogee goes from 52 deg to 56 deg, so the rocket turns over further.
- **Example warnings:** three examples change their warning counts (`ExampleFilesTest`).
- **Pods:** the pods of "Pods--powered with recovery deployment" are statically unstable on their own and now diverge after separation, as an unstable body must. The nose-referenced heuristic had held their attitude. In "Powered Pods with Recovery Devices" this happens during the motors' tail-off. A separated stage or pod set that tumbles under thrust now tumbles with the warning "Stage began to tumble under thrust" instead of aborting the simulation (round-2 review); only the rocket's own branch still aborts on tumble under thrust, as upstream. Every bundled example simulation completes (`ExampleFilesTest`).

**Validation:**
- `DynamicStabilityBenchmarkTest`, `BarrowmanCalculatorConsistencyTest`: the applied Cmq equals an independent strip-theory recomputation (6 and 5 Mach points, including M 0.95-1.05)
- `BasicFinnerCmqBenchmarkTest` (slow tier): MAPE 31.9% against ADA636861 Tables VII-IX (gate 40%; Table IX ratios within 0.5-3)
- `TobakCmqBenchmarkTest`: -30% against Tobak & Wehrend (NACA TN 3788, 10 deg cone) at M 1.5, -17% at M 2, +2% at M 3, +18% at M 5 (gate +/-35%). Tobak's derivatives are per q L / V with reference L; ORP's are per q d / (2V) with reference d, so Cmq_d = 2 (L/d)^2 Cmq_L. The test had used (L/d)^2 and reported +40..+137%; with the factor of 2 the strip theory under-predicts at low supersonic Mach (it leaves out the apparent-mass term: -1.0 against the exact -1.5 per q L / V for a slender cone) and over-predicts at high Mach (cone CNa held near 2). The stub body is 1 mm (L/d 0.02) because Tobak's results are for an isolated cone and a supersonic cylinder behind a nose carries lift. On the corpus, switching between the two damping models moves the MAE by less than 0.1 pp.
- `RotaryDampingTest`: flight damping is linear in the body rates and taken about the CG; the heuristic is used only without a derivative; stiff damping stays bounded.

#### 10b. Roll Damping

Computed from fin geometry: analytical integral of `c(y) * (r+y)^2 dy` over fin span; see Section 9b for the transonic interpolation.

**Validation:** 2.0% agreement vs closed-form analytical integral.

#### 10c. Magnus Effect

**Uncited heuristic** (S12): `Cy_pa = -(2/3) * 0.3 * CNa_total`, acting at the overall CP. It only sets the order of magnitude and sign of the Magnus side force; a validated method (e.g. McCoy, *Modern Exterior Ballistics*, Ch. 10) would replace it. Applied in the RK4 stepper and stored as `TYPE_MAGNUS_SIDE_FORCE`.

**Validation:** Exact match (0.00%) vs formula. The 0.3 body fraction lies within the BRL 1193 (Platou 1963) measured range of 0.3-0.8.

#### 10d. Vortex Asymmetric Sideforce

Body-fixed forebody vortex side force (S3), after the trends of Ericsson & Reding (AIAA PAA Vol. 104, 1986) and Champigny (AGARD CP-536, 1994):
```
Cy = 0.20 * CN_forebody * f(alpha) * f(spin) * sin(theta)
```
- CN_forebody: nose plus the first 2 reference diameters of body; the yaw moment acts at the forebody load centre
- f(alpha): smoothstep in from 20 deg to 40 deg, plateau, smoothstep out from 60 deg to 80 deg
- f(spin): smoothstep out over p d/(2V) 0.005-0.02
- theta is the crossflow direction in body coordinates, so the force is deterministic and averages to zero over a roll revolution

**Validation:** Paul & Wedemeyer (1982) EOARD-TR-82-7: bare-body CY/CN = 0.52; Kv = 0.20 implies 62% fin suppression, within the 40-70% expected range.

#### 10e. Gyroscopic Term (RK4 and RK6 steppers)

The rigid-body gyroscopic term `omega x (I omega)` (Goldstein, *Classical Mechanics*, 3rd ed., Sec. 5.6) is applied at every dynamic pressure, with a precession step bound.
- **History:** it had been faded in over 500-1000 Pa (G7), because applying it at all dynamic pressures made 10 of 24 SimVReal flights diverge on descent.
- **Current model:** with either damping model, applying it at all dynamic pressures changes no SimVReal or sounding-rocket apogee, and no example rocket apogee by more than 0.1 m. A spinning ballistic descent stays bounded (`GyroscopicCouplingTest`).
- **Low dynamic pressure:** angular momentum is now conserved without moments at low dynamic pressure as well.
- **RK6:** the RK6 stepper now shares the RK4 rotational dynamics (gyroscopic term, Magnus force and moment, damping step bound). It previously had none of them.

### 11. Shock-Boundary Layer Interaction (`FreeInteractionSBLI.java`, `FinSetCalc.java`)

Free-interaction theory (Chapman, Kuehn & Larson 1958, NACA Report 1356) at fin roots (F12):
- Critical pressure coefficient: `Cp_critical = 3.5 * sqrt(Cf_local / sqrt(M^2 - 1))`
- Separation is ramped in (smoothstep) as `Cp_shock / Cp_critical` goes from 1 to 1.25
- Onset ramped in by a smoothstep over M 1.2-1.4 (at the fin's local Mach)
- Effective chord `max(c - L_sep, 0.1 c)` scales fin CNa
- SBLI pressure drag is disabled (the interaction height is O(10x BL momentum thickness); using full span overestimates drag 5-20x)

Limitation: because L_sep can exceed the chord, the model can remove up to 90% of a thick fin's CNa; this only matters for t/c above about 15%.

### 12. Aeroelastic Coupling (`AeroelasticModel.java`, `FinSetCalc.java`)

**Experimental and inert:** `Q_THRESHOLD = +Infinity`, so the effectiveness reduction never runs. The thin-rectangle torsional stiffness formula dramatically underestimates real fin stiffness, and `FinSetCalc` passes a spanwise arm where the model needs the chordwise elastic-axis offset. The material table is now ordered most-specific first with a locale-independent match (S11).

### 13. Plume-Induced Separation (`PlumeModel.java`, `FinSetCalc.java`)

`FinSetCalc` reduces fin CNa when `FlightConditions.isPlumeActive()`, but **no simulation code sets the plume state**, so the model is inactive in production. It remains available for future wiring.

### 14. Tube Fins, Rail Buttons and Launch Lugs

- **Tube fins** (B6): upstream's model at every Mach (interior Darcy-Weisbach friction, `0.7*(stag + base)` on the wall annulus, plus the interstice). The supersonic Ackeret outer term was dropped (a constant-thickness wall has no wedge drag), which removes the former 50% jump at M 1. `KantrowitzLimit` is reference-only; its function was corrected to `(A*/A)/(p02/p01)`.
- **Rail buttons** (B7, revised 2026-10): the face coefficient in a uniform stream is upstream's Gowen & Perkins cylinder Cd times the stagnation factor below M 0.8 and the shock/expansion front-minus-rear Cp from M 1.1 (pitot Cp on a detached front face), smoothstepped between. Since the 2026-10 drag audit (`AblationConfig.railButtonBoundaryLayerImmersion`, default on) that coefficient is integrated over the 1/7-power turbulent boundary layer at the button station (Crocco-Busemann temperature, Van Driest II thickness, as for steps in `boundaryLayerImmersedCd`): a protuberance inside the layer feels the layer's dynamic pressure (Hoerner 1965 p. 5-6 Eq. 9, q_eff/q ~ 0.75 (h/delta)^(1/3)). This replaces upstream's mean Mach of a LINEAR profile, which gave a low-profile button q_eff/q ~ 0.01 instead of ~0.5 (subsonic drag up 5-10x), and the boundary-layer-free supersonic model (drag down ~40%). Check: Hoerner p. 20-14 free-flight forward steps at M ~1.5, CD 0.75 on the face vs 1.6 in uniform flow, matches the immersion estimate; the rivet heads on the same page (CD 2.0) do not, and Hoerner calls that value high. Corpus: MAE 5.64% -> 5.35% alone (Proteus 6 -14.3% -> -5.5%, Qu8k -5.4% -> +5.8%). The importer's former h/d < 0.55 zero override is gone.

### 15. Removed Utilities

`TransonicAreaRule.java` and `RationalBlend.java` were never wired into the drag calculation and were deleted with their tests (D10). `DahlemBuckShapeFactors.java` was deleted (Section 4c).


### 16. Drag build-up audit (2026-10): base drag, fin friction, protuberances

Each term was checked against external measurements, not the flight corpus. Switches live in `AblationConfig` with a `DEFAULT_*` constant each; anything away from its default raises `ABLATION_ACTIVE`.

| Change | Default | External evidence | SimVReal MAE alone (baseline 5.64%) |
|---|---|---|---|
| Junction drag = Hoerner Eq. 8-12, floored at 0 | on | Hoerner 1965 p. 8-10 | 5.63% |
| Fix C slender-body term removed | on (term off) | none found for the term | 5.15% |
| Rail-button boundary-layer immersion | on | Hoerner p. 5-6 Eq. 9, p. 20-14 steps | 5.35% |
| Fin Cf at the fin MAC Reynolds number (`finFrictionAtMacReynolds`) | **off** | component build-up (Raymer 12.5.3, DATCOM 4.1.5.1); RM-10 total-drag MAPE 11.5% -> 10.1% | 6.38% |
| Forebody-viscous base drag (`forebodyViscousBaseDrag`) | **off** | Hart RM L52E06 A/C base drag 2.9% / 8.5% MAPE (old model 13% / ~75%); Hart total drag of the finned body E +8-20% (old +30-49%) | 11.57% |

**Forebody-viscous base drag.** Hoerner (1965) Ch. III Eqs. 33-34 and Ch. XVI Fig. 5: the base drag falls with the viscous forebody drag C_fB = D_viscous/(q S_B) (friction, roughness and protuberances; for a cylinder C_fB = 4 theta/R) as C_fB^(-1/2), subsonically and on the transonic plateau. The level is taken from Hart's sting-free free flights (configuration A, fineness 11, flat base: CD_B = 0.158 at M 0.68-0.88, 0.247 peak at M 1.05, 0.228 at M 1.15-1.28) and not from Hoerner's 0.029, which is fitted to support-mounted tunnel models: Hart measured 40% less base suction with a rear sting, and 0.6 x 0.158 = 0.095 is exactly Hoerner's 0.029/sqrt(C_fB) for that body. With the fins' skin friction in C_fB the law predicts Hart's finned configuration C (C/A = 0.82 vs 0.77 measured subsonic, 0.84 vs 0.88-0.90 transonic). The finned-body augmentation is faded out below M 1.3 (contradicted by Hart) and kept above M 1.5 (Spahr & Dickey, NACA TN 2360, fins raising base suction at M 1.5 and 2.0). The C_fB scaling only lowers base drag (as the supersonic Chapman-Korst factor), and hands over to it at M 1.3-1.5. `HART_REFERENCE_CFB` (0.0957) is this code's C_fB of Hart's body at its flight Reynolds number, re-derived by `BaseDragForebodyViscousTest.hartReferenceCfB`.

Note: `paper/data/csv/naca_rm_l52e06_base_drag.csv` reads Hart's configuration A peak as 0.265; the faired curve of Fig. 8 is at 0.247 (one grid division is 0.04).

**Why the two physical changes are off.** With the forebody-viscous law the corpus subsonic flights over-predict apogee by 10-25% (EZI +23%, T&L +24%, Raven +36%): the old base model carries 1.4-1.8x augmentation on exactly those rockets (the rounded-fin and 4-fin subsonic boosts were fitted to them), while Hart's free flights say a finned base is lower than a plain one. The corpus therefore needs drag that the external base and total-drag data do not support; the candidates are inputs (motor delivery, masses), surface condition of real HPR airframes, or drag sources not modelled. Fin friction at the MAC Reynolds number is unambiguous physics but adds drag on every flight while the base over-prediction remains; it should be enabled together with the base law once the corpus discrepancy is understood. The owner decides.

**The SimVReal atmosphere and the barometric record (2026-10-14).** The LDRS-26 subsonic over-predictions (Raven, Byrum, T&L, EZI-65, Gibb) come mostly from the atmosphere and from the measurement, not from the drag:
- *Atmosphere.* The RASAero importer leaves the ISA flag and the launch pressure to the preferences. The test preferences (`ServicesForTesting.PreferencesForTesting`) return `false` for every boolean and 101325 Pa for the pressure, so every corpus test flies the file temperature at sea-level pressure at a 700-1200 m site: 8-14% too dense. The app (ISA flag on by default) flies pure ISA and ignores the file temperature. RASAero II (Users Manual, "Launch Site Inputs") uses the file temperature, a standard-day pressure at the site elevation, and reads an entered pressure as sea-level reduced. `AblationConfig.rasaeroLaunchSiteAtmosphere` (OFF) imports the atmosphere that way.
- *Measurement.* 16 of the 24 records are barometric. A hobby altimeter converts pressure with the standard atmosphere, so on a 100 F day it reads about 8% below the true height gain (hypsometric equation; Nakka's GPS-vs-baro flights: baro up to 14% low, under 1% after a temperature correction). The benchmark compares geometric apogee with these readings. `SimVRealBenchmarkTest#testSimVRealSiteAtmosphere` compares them as standard-atmosphere altimeter readings.

SimVReal MAE (alphabetical train / held-out; 2026-05-01 dev-lock / holdout); MESOS:

| Atmosphere, comparison | MAE | mean | alpha train / held | dev-lock / holdout | LDRS-26 (7) | MESOS |
|---|---|---|---|---|---|---|
| Default (test preferences), geometric | [earlier figure] | +0.0% | 4.89 / 5.04 | 5.77 / 4.48 | 6.71% | -2.0% |
| Site atmosphere, geometric | 7.50% | +6.8% | 7.74 / 7.25 | 12.12 / 4.72 | 10.14% | +7.3% |
| Site atmosphere, baro as baro | 6.71% | +2.6% | 6.74 / 6.68 | 9.33 / 5.13 | 5.43% | +7.3% |
| Same + fin friction at MAC Re | 6.25% | +0.1% | 6.53 / 5.98 | 6.71 / 5.98 | 5.08% | +1.6% |
| Same + forebody-viscous base law | 12.13% | +11.9% | 12.02 / 12.23 | 17.40 / 8.97 | 13.25% | |

With the site atmosphere and baro readings, the LDRS-26 errors are T&L +3.0%, Gibb -1.5%, Byrum +4.2%, EZI-65 +7.4%, Raven +10.5%, Cancer Descending -4.3% and Ion Drive -7.1%. Applied to RASAero's own (geometric) predictions, the same baro reading removes most of their shared T&L / Gibb / EZI-65 over-prediction. The price is the supersonic GPS, optical and accelerometer flights, which the dense default atmosphere had hidden: Qu8k +16.8%, A-601 Kinsel +16.3%, AeroPac +17.2%, Proteus 6 +7.6%, FMJ +6/+8%, L500 +4.1%. At equal atmosphere, ORP's supersonic drag is below RASAero's (e.g. AeroPac CD 0.60 vs 0.65 at M 2, 0.45 vs 0.52 at M 3). Fin friction at the MAC Reynolds number reduces these to Qu8k +13.5%, Kinsel +13.6% and AeroPac +12.1%, and it removes the mean bias. The base law over-predicts every class under the site atmosphere too.

Tested and not the cause: motor curves (the RASP curves are the TMT certification curves; certified totals disagree among sources, e.g. J570W 973 Ns TMT 1998 vs 1060 Ns current AeroTech vs 1034 Ns curve, so no correction is supported), lift-off masses (match the CDX1 inputs exactly), rod angle 5 deg (-0.7%), 4 m/s wind (-0.2%), and the finish mapping (60 um paint on all: MAE 10.3%, mean -6.9%).

**Not changed.** Launch lugs (upstream tube model; RASAero is ~10x higher, with no measured data found to support it). Body friction and nose wave drag (within a few percent of RASAero). Viswanath boattail factor: RM-10 (TN 3320) and Peck's converging afterbody (TN 3372, negative base drag below M 1.07) show long gentle boattails remove more subsonic base drag than its 50% cap; not changed here.

### 17. Corpus-sized constants audit (2026-10, lane C)

Constants whose commit or comment justifies them by SimVReal residuals were sized while the corpus flew 8-14% too dense air with barometric records scored as geometric apogees (Section 16), so they absorbed a measurement artefact. Each is now behind an `AblationConfig` switch (ON keeps the constant); `CorpusSizedConstantAuditTest` (`-Pdiagnostics`) prints the corpus and the subsonic parity drag under each switch alone and combined, and `CorpusSizedConstantSourcesTest` reproduces the external sources. Origin class: (a) published value, (b) theory, (c) fitted to the corpus or chosen to improve its MAE.

| Constant | Where | Origin | Source that determines it | Old | Default now | Corpus alone: MAE / w10 / w5 (holdout MAE, mean) |
|---|---|---|---|---|---|---|
| Baseline (57012808e) | | | | | | 6.25% / 83.3% / 41.7% (5.98%, -3.90%) |
| Finned-base subsonic ramp, 0.30 at M 0.8, 1 at M 1.3 (`finnedBaseSubsonicAugmentation`) | `FinnedBaseGeometry.factor` | judgement citing "Hoerner Ch. 16: subsonic ~10-20%" | Hart, NACA RM L52E06 Figs. 7-8: four fins at the base LOWER the base drag from M 0.7 to 1.3 (C/A 0.77 subsonic, 0.88-0.90 at M 1.05-1.1); Hoerner 1965 p. 16-11 gives +-10%, either sign, for straight bodies. Spahr & Dickey (TN 2360): fins raise it at M 1.5-2 | ramp from M 0.2 | see below | 6.53% / 79.2% / 45.8% (4.04%, -0.67%); dev-lock 6.71% -> 10.68% |
| `ROUNDED_FINNED_BASE_K` 1.00, 0.70 on a sleeve, fade M 1.2-1.4 (`finnedBaseRoundedFinScale`) | same | (c) 233a38d89 | Hart's fins are the rounded case (square section, rounded LE): model C/A 1.85-1.99 vs measured 0.77-0.90 | 1.00 | see below | 6.28% / 79.2% / 50.0% (5.38%, -3.30%) |
| Rounded-fin ramp 0.95, low-subsonic boost 1.15 (`finnedBaseRoundedFinRamp`) | same | (c) 233a38d89 | none; contradicted by Hart | on | see below | 6.13% / 79.2% / 45.8% (4.72%, -2.50%) |
| Four-fin ramp 0.38 at M 0.8 (`finnedBaseFourFinRamp`) | same | (c) 233a38d89 | none; contradicted by Hart (four fins) | on | **off** | 6.18% / 83.3% / 41.7% (5.85%, -3.77%) |
| `FIN_CAN_SLEEVE_BASE_K` 1.35 (`finnedBaseSleeveScale`) | same | (c) 233a38d89, A-601 Kinsel closure | none found (Basic Finner +55%, RM-10 +44% per Hoerner p. 16-11; 1.35 gives +135%) | 1.35 | 1.35 (kept, flagged) | 6.75% / 83.3% / 41.7% (Kinsel +13.6% -> +25.5%) |
| Fin-count saturation 1.4, cap 1.25 (`finnedBaseFinCountSaturation`) | same | (c) 233a38d89, "3-fin HPR airframes" | none for either form; off = the earlier N/4 cap 1.5 | on | on (kept, flagged) | 6.46% / 79.2% / 37.5% (5.60%, -3.46%) |
| Laminar cap 0.05 and haircut `1 - 0.6 f_lam` (`laminarRunHaircut`) | `calculateFrictionCD` | (c) cap 27d5d74c5 ("SimVReal benchmark overshoot cluster"), 0.6 unsourced (0d9bbe22d) | Niskanen 2009 Sec. 3.4.1: protrusions above 0.05 mm at 60 m/s trip the layer, fully turbulent (upstream OpenRocket); reproduced exactly in `nonPerfectFinishFrictionIsFullyTurbulent` | on | see below | 6.29% / 83.3% / 41.7% (6.56%, -4.67%) |
| RASAero "Smooth (Zero Roughness)" as Optimum paint 5 um (`rasaeroSmoothAsOptimumPaint`) | `RASAeroCommonConstants` | (c) 200d66c63 ("Going to tune it more") | RASAero II Users Manual p. 53 Table 1: 0.0 in; upstream maps it to MIRROR | 5 um | **0 um** | 6.19% / 83.3% / 41.7% (5.86%, -3.77%) |
| `FINNED_BASE_K` 0.55 | same | (a) single benchmark | Basic Finner ADA636861, ~50% at M 2 | 0.55 | unchanged (supersonic) | |

Combined: the two changed defaults (four-fin ramp off, Smooth at zero roughness) give 6.12% / 83.3% / 45.8% (holdout 5.73%, -3.63%). Adding the finned-base subsonic onset, the rounded-fin scale and ramp removal and the fully turbulent friction (the externally sourced set) gives **6.18% / 79.2% / 50.0%**, holdout **4.01% (mean -1.35%)**, dev-lock 9.79% (+9.79%): the prospective holdout improves and the 2026-05-01 development-lock flights, on which the rounded-fin constants were sized, get worse (Raven +8.3% -> +17.6%, EZI-65 +5.6% -> +12.2%, T&L +1.3% -> +6.0%). That is the signature of constants fitted to the development flights. Removing every listed constant (sleeve and saturation too) gives 6.78% / 79.2% / 41.7%.

Subsonic total CD (alpha 0, M 0.3 / M 0.8) against the previous fork: the finned-base onset alone -0.3/-2.7% (two-stage HPR) to -10.5/-22.8% (Base drag hack), -6.0/-18.7% on the 3-rounded-fin programmatic rocket, which brings the small example rockets back to within about 2% of upstream; the fully turbulent friction +1.0 to +2.3% / +0.4 to +1.6%; the four-fin ramp -0.1/-0.9% on the 4-square-fin rocket. Subsonic stability is unchanged.

---

## Intentional subsonic differences from upstream

`SubsonicUpstreamParityTest` compares the fork with upstream `unstable` (6916993f8, identical aerodynamics to the fork's merge base) on 10 bundled example rockets and 3 programmatic ones at M 0.1/0.3/0.5/0.7/0.8 and alpha 0/2/8 deg. Stability must match exactly (empty allow-list). The drag-term allow-list below is the complete set of permitted differences; magnitudes are the pinned fork-minus-upstream deltas in `subsonic_fork_deltas.csv`, relative to the upstream term.

| Component term | Reason (allow-list) | Active from | Range over the parity cases |
|---|---|---|---|
| NoseCone / BodyTube / Transition CDfriction | Hoerner Eq. 6-21 body form factor; laminar-run haircut `1 - 0.6 min(f_lam, 0.05)`; Sutherland / ideal-gas Reynolds number | M 0 | -2.7% to -1.2% typical; +93% on the L/d ~ 1 "Base drag hack" rocket |
| Trapezoid / Freeform / Elliptical FinSet CDfriction | Hoerner (1965) Eq. 8-12 junction drag per fin, floored at 0; laminar haircut; Reynolds number | M 0 | -3.2% to +11.5% (thick fins, t/c > 7.4%) |
| TubeFinSet CDfriction | laminar haircut; Reynolds number | M 0 | -3.0% |
| LaunchLug / TubeFinSet CDpressure | interior Darcy-Weisbach loss sees the new Reynolds number | M 0 | -0.14% to -0.01% |
| RailButton CDpressure | button face immersed in the 1/7-power boundary layer (Hoerner p. 5-6 Eq. 9) instead of upstream's linear-profile mean Mach; new Reynolds number | M 0 | x4.6 to x21.7 |
| BodyTube CDbase | finned-base augmentation (Section 5e) | M 0.2 | +2% to +98% of the base term |
| Transition CDbase | Viswanath boattail factor (Section 5d), times the finned-base augmentation above M 0.2 | M 0 | -33% to -23% |

Resulting total CD at alpha = 0 (all alpha give the same delta since D1 removed CN sin alpha from CD):

| Rocket | M 0.3 | M 0.8 |
|---|---|---|
| A simple model rocket | +4.1% | +21.4% |
| Chute release | +5.1% | +24.6% |
| Pods--airframes and winglets | +3.8% | +19.1% |
| Three stage low power rocket | +1.0% | +9.7% |
| Two stage high power rocket | -0.8% | +2.1% |
| Clustered motors | -0.2% | +3.5% |
| Parallel booster staging | -0.3% | +2.6% |
| Simulation extensions | -1.0% | +3.3% |
| Tube fin rocket | -1.0% | -0.9% |
| Base drag hack (short-wide) | +28.3% | +38.0% |
| prog: cone-cylinder, 4 square fins | -0.3% | +4.0% |
| prog: ogive, 3 rounded fins | +5.5% | +23.2% |
| prog: flare-step-boattail | -4.5% | -4.3% |

The largest subsonic drag increases come from the finned-base augmentation on small model rockets with fins at the base, a corpus-calibrated term.

**Simulation-level differences that also act subsonically** (not covered by the parity table, which compares aerodynamic coefficients): power-on base drag during burn (Section 5f), linear pitch and yaw damping about the CG in place of upstream's nose-referenced heuristic (Section 10a), the gyroscopic term (Section 10e), the forebody vortex side force above 20 deg alpha (Section 10d), and the Magnus heuristic. With the CG-referenced damping, the Chute release example's sim 3 no longer raises the deployment-speed warning, which matches current upstream.

---

## Mach Regime Transitions

Most transitions are C1 (smoothstep or cubic Hermite). Discontinuities in Cd or CNa cause the stepper to oscillate or diverge near M=1. `DragMachContinuityTest` (CD every 0.01 Mach, M 0.1-6, three rockets; fails on any step > 3% of CD or isolated jump > 2%) and `FinCNaMachContinuityTest` guard this.

| Transition | Region | Method |
|-----------|--------|--------|
| Beta factor | M 0.95-1.05 | Cubic Hermite matching value+slope at both endpoints |
| Skin friction | M 0.9-1.1 | Smoothstep from subsonic correction to Van Driest II |
| Rough-wall floor | M 0.9-1.1 | Same smoothstep weight |
| Base drag | M 0.85-1.5 | C1 polynomial, peak 0.25 at M 1.05, Hart anchor at M 1.3 |
| BL base factor | M 0.9-1.1 | Smoothstep ramp |
| Chapman laminar base | M 1.3-2.5 | Smoothstep from Devan-Ashwood to Chapman laminar |
| Finned-base augmentation | M 0.2-0.8-1.3, 3+ | **Piecewise linear** (continuous, slope kinks); rounded-fin scale smoothstep M 1.2-1.4 |
| Power-on base drag | thrust level | Smoothstep in T/(0.15 T_max) |
| Slender-body term (Fix C) | M 1.05-1.3 up, M 3-5 down | Smoothstep |
| Fin wave drag | M 0.8-1.2; m 1-1.5 | Transonic similarity flank (C1 sonic fairing) to M 1, cubic Hermite to linear theory at M 1.2; Hermite bridge across the sonic leading edge |
| Afterbody wave drag | M 0.91-1.2 | Cubic from zero to DATCOM Fig. 4.2.3.1-26's M 1 value with its slope, then that chart's development to linear theory at M 1.2 |
| Hexagonal LE bluntness | M_n 1.0-1.15; theta_max to 1.2 theta_max | Smoothstep ramps |
| Fin CNa | M 0.9-1.5; m 0.9-1.1 | Cubic Hermite (value+slope); Hermite bridge of the LE lift ratio |
| Fin-body interference | M 0.8-1.2 | Smoothstep from 1 + tau to K_W(B) + K_B(W) |
| Supersonic carry-over | eq. 22 parameter 4-5; M 1.0-1.3 | Smoothstep weights |
| Nose-cylinder supersonic lift | M 1.0-1.2 | Fade in, slender-body value at beta = 0 |
| Shoulder / step boundary-layer immersion | M 1.3-1.5 | Phase-in with the shoulder curve hand-over |
| Transonic similarity | M 0.9-1.3; K -2..0..8; t/c 0.005-0.015 | Smoothstep weights |
| Fin local Mach | abs(M_local - M) 0-0.1 | Smoothstep weight |
| SBLI | M 1.2-1.4; Cp ratio 1-1.25 | Smoothstep |
| Fin roll damping | M 0.9-1.5 | **Linear** interpolation between branches (continuous) |
| Fin CP position | M 0.5-2 | Upstream quintic polynomial |
| Nose wave drag | M 1.3-1.5 | Smoothstep from TR-R-100 tables to analytical curve |
| Body crossflow lift | M 0.8-1.2 | Smoothstep from Galejs K = 1.1 to Jorgensen eta Cd_c |
| Boattail CNa fade | M 0.8-1.3 | Smoothstep to zero |
| Newtonian theory | M 4.0-6.0 | Smoothstep from shock-expansion to Modified Newtonian (not for cones) |
| Shock geometry | M 1.0-1.1 | **Linear** blend of station values toward freestream (continuous) |
| Effective gamma | 300-600 K | Smoothstep phase-in, rounded floor at 1.3 |

---

## Model Validity Ranges

| Model | Valid Range | Confidence | Notes |
|-------|------------|------------|-------|
| Barrowman CNa/CP | M < 0.8 | High | Original theory; matches upstream exactly |
| Supersonic fin CNa (two-face Busemann K1/K3) | M 1.5-8 continuous; data M 1.8-5.82 | High in M 1.8-5.82, unvalidated above; over-predicted at M 1.3-1.5 | Closed form at any Mach; no wind-tunnel data beyond M 5.82 |
| Subsonic-LE lift ratio | m = beta cot(Lambda_LE) < 0.9 | Moderate | Linear delta-wing theory applied to trapezoidal panels |
| Fin-body interference | All Mach | Moderate | Barrowman 1 + tau below M 0.8; NACA 1307 K_W(B) + K_B(W) above M 1.2 (planar-model carry-over, closed forms to 0.2%) |
| Nose-cylinder supersonic lift | M 1.2 up, charted afterbody lengths | Moderate | DATCOM 4.2.1.1 / 4.2.2.1 charts |
| Taylor-Maccoll cone drag | M 1.3-10 | High | Exact for attached cones at every Mach (no Newtonian blend for cones); curves held constant above M 10 |
| Second-order shock-expansion wave drag | M 1.5-10 | Moderate-High | RM A52H28 MAE 0.024; 17% high for x^1/4 at M 2 |
| Modified Newtonian | M 4-10 tabulated | Moderate | Shock-expansion shapes only; curves constant above M 10. Cones: DTIC AD0487365 MAPE 14.7% to M 17.2 with Taylor-Maccoll |
| Van Driest II skin friction | M 1.1-9+ | High | Hopkins & Inouye 1971 |
| Devan-Ashwood base drag | M 1.5-4.4 | Moderate | Turbulent cylindrical afterbody, TN 3393 MAPE 15.9%; above M 4.4 (finned: 2.6-3.5) held at the vacuum bound |
| Chapman laminar base drag | M 2.73-4.48 | High | TN 3393 laminar MAPE 4.4% |
| BL base factor | M > 1.1 | Low-Moderate | ESDU 77021 trend relative to an estimated calibration BL |
| Viswanath boattail factor | All Mach | Low-Moderate | Shape of the reviewed trends, not a fitted correlation |
| Finned-base augmentation | M > 0.2 | Low (calibrated); contradicted below M 1.3 | Basic Finner anchor plus corpus-calibrated variants. Hart RM L52E06 (same body with/without fins, free flight): fins LOWER the base drag 23% subsonic, ~10% at M 1.05-1.1; the model raises it 35-70%. The Basic Finner anchor was set while that vehicle's blunt fin trailing edges were modelled as sharp, so it partly double-counts their base drag now that they are charged (round 4). See Section 16 |
| Fin trailing-edge base (planar) | All Mach | Moderate supersonic, Low-Moderate subsonic | Report 1109 / TN 3548 / Love Fig. 5 within 3-5% at M 1.3-3.1; subsonic Hoerner Eq. 3-39, about half the straight-section flight data (Section 7d) |
| Power-on base drag | During burn | Low-Moderate | Default A_e/A_b = 0.3 when the nozzle is unknown |
| Slender-body term (Fix C) | L/D > 15, M 1.05-5 | Off by default (2026-10) | Corpus-calibrated; no external support found |
| Shock geometry pre-pass | M 1.1-10 | Moderate | Axisymmetric core chain; recovery length capped at 2 diameters (binding above about M 3) |
| Body crossflow (Jorgensen) | M > 1.2 | Moderate | TR R-474 eta and Cd_c tables |
| Fin wave drag (area-rule linear theory, edge-sonic band to shock attachment, subsonic-edge wedge face drag) | M 1.2-8 | Moderate-High | C.P. 313 charts within 3 %; RM L55D13 deltas 6 % mean; Report 1238 8 % deltas 6 % mean (M_n 0.9-1.4 within 6 %); TN 3650 13 % mean |
| Transonic fin wave drag (similarity) | M 0.8-1.2 | Moderate | TN 3529 within 35 %; TN 3650 and RM-10 rise timing |
| Afterbody wave drag (linear theory) | M 1.2-10 attached boattails, slope <= 1/2; transonic by chart | Moderate | DATCOM Fig. 4.2.3.1-28 within 4 %, -27 within 20 %; Report 1160 RM-10 body pressure within 8 %; steep cones vacuum-bounded, Fig. 4.2.3.1-65 within 30 % |
| Transonic similarity | M 0.9-1.7 (t/c dependent) | Low-Moderate | Hand universal curve |
| Pitch damping | All Mach | Linear strip-theory Cmq + Cm_alpha-dot about the CG | Tobak-Wehrend cone: -30% at M 1.5 to +18% at M 5; Basic Finner range: about 2x at M 1.05-1.12 |
| Magnus, vortex side force | -- | Heuristic | Order of magnitude and sign |
| Effective gamma | Stag. T 300-2500 K | Moderate | Used only in Newtonian Cp_max; no dissociation |
| Aeroelastic, plume models | -- | Inactive | Not applied in production |

---

## Calibrated constants

These constants were tuned to make the trajectory corpus (SimVReal, the sounding-rocket corpus) or a single benchmark agree, or chosen by judgement. **None of them is externally validated as a physical quantity**; corpus agreement that depends on them is not independent evidence for the underlying models.

| Constant | Value | Where | Tuned on / basis |
|---|---|---|---|
| `FINNED_BASE_K` | 0.55 | Finned-base augmentation | Basic Finner (ADA636861) ~50% base augmentation at M 2 |
| `ROUNDED_FINNED_BASE_K` | 1.00 | Finned-base augmentation | SimVReal rounded-fin HPR flights (commit 233a38d89) |
| Fin-can sleeve scales | 0.70 (rounded), 1.35 (4+ fins) | Finned-base augmentation | SimVReal fin-can flights (commit 233a38d89) |
| Rounded / 4-fin subsonic Mach ramps | 0.95, 1.15 boost, 0.38 (0.38 off since the Section 17 audit) | Finned-base augmentation | SimVReal subsonic flights (commit 233a38d89) |
| Fin-count saturation | 1.4, cap 1.25 | Finned-base augmentation | Chosen to keep the 4-fin Basic Finner anchor while raising 3-fin HPR airframes |
| Finned-base Mach factor | 0.30 at M 0.8, 1 at M 1.3, 3/M above M 3 | Finned-base augmentation | Hoerner Ch. 16 / ADA636861 magnitudes; breakpoints chosen |
| `SLENDER_BODY_K`, L/D gate, cap | 0.0025, 15, 25 | Fix C slender-body pressure drag (off by default since 2026-10) | Raven, Rabia, A-601 Kinsel residuals. Turning it off: MAE 5.64% -> 5.15%, Proteus 6 -14.3% -> -10.8% |
| `SLENDER_BODY_MACH_*` | 1.05-1.3 up, 3-5 down | Fix C | Judgement (Mach cone shrinks the shock-radiating area) |
| Laminar cap / haircut | f_lam <= 0.05, `1 - 0.6 f_lam` | Body/fin friction, non-perfect finish | SimVReal subsonic overshoot cluster |
| Base drag transonic anchors | 0.25 at M 1.05, 0.230 at M 1.3, blend to M 1.5 | Base drag polynomial | Hart NACA RM L52E06 (external data; anchor set slightly below Hart for C1 continuity) |
| `C_LAM` | 1870 | Chapman laminar base drag | Fit to NACA TN 3393 laminar points |
| `BL_REFERENCE_THETA_OVER_R` | 0.0165 | BL base factor | Estimated from the TN 3393 model geometry (x/R ~ 10, Re_x ~ 5e6), not tuned |
| `DEFAULT_NOZZLE_AREA_RATIO` | 0.3 | Power-on base drag | Typical HPR motor assumption |
| `FULL_JET_THRUST_FRACTION` | 0.15 | Power-on thrust level | Judgement: jet present above 15% of max thrust |
| Viswanath shape constants | 0.5, 8 deg, 0.5 cal, 1-2 cal | Boattail factor | Shape of the Viswanath (1996) trends; not fitted |
| `HEX_LE_MACH_FULL`, detach blend | 1.15, 1.2 theta_max | Hexagonal LE bluntness | Stepper stability, not a result |
| Interference and carry-over blend bands | M 0.8-1.2; eq. 22 parameter 4-5; M 1.0-1.3 | Fin-body interference | Judgement for C1 continuity; the 4 is the report's applicability limit; not fitted |
| Nose-cylinder lift fade | M 1.0-1.2 | Body stability | Judgement; not fitted |
| Cone-cylinder chart fullness | 0.4 | Nose-cylinder lift chart choice | The fullness of the x^(3/4) power nose, where the existing power-nose rule switched charts; not fitted |
| Boundary-layer immersion phase-in | M 1.3-1.5 | Shoulder and step face drag | Follows the existing shoulder-curve hand-over; not fitted |
| `CM_ALPHA_DOT_OVER_CMQ` | 0.4 | Applied damping derivative | Heuristic; range data resolve only the sum |
| `DAMPING_MULTIPLIER` | 3.0 | Fallback damping heuristic | Upstream OpenRocket's value, unchanged |
| `DAMPING_STEP_LIMIT` | 1.0 | Damping step bound (lambda dt) | Numerical: RK4 amplification 0.375 vs exact exp(-1) |
| `MAGNUS_BODY_CNA_FRACTION` | 0.3 | Magnus heuristic | Lower end of BRL 1193 range |
| `VORTEX_KV`, alpha 20/40/60/80 deg, spin 0.005-0.02 | 0.20 | Vortex side force | Paul & Wedemeyer ratio; ramps chosen |
| Transonic-similarity h(K) table | 0.70..1.00..0.62 | Fin CNa | Hand universal curve; decay end K = 8 chosen |
| `LOCAL_MACH_WEIGHT_SCALE` | 0.10 | Fin local Mach | Judgement: ignore small shoulder expansions |
| `CROSSFLOW_FIN_CD`, fin crossflow efficiency table | 1.42, by fin count | High-alpha crossflow drag | From upstream's tumble model (techdoc) |
| Boattail CNa fade | M 0.8-1.3 | Body stability | Follows RASAero II practice |

---

## Validation Summary

### Externally Benchmarked Claims

| # | Subsystem | Primary source | Key metric (2026-10-14) |
|---|-----------|---------------|------------|
| 1 | Speed of sound | US Std Atm 1976 | max error 0.009% |
| 2 | Sutherland viscosity | Incropera Table A.4 (NIST) | MAPE 0.54% |
| 3 | Normal shock relations | NACA Report 1135 | exact match |
| 4 | Oblique shock solver | NACA Report 1135 | exact match |
| 5 | Prandtl-Meyer expansion | NACA Report 1135 | exact match |
| 6 | Taylor-Maccoll cone flow | Published tables | exact match |
| 7 | Rayleigh pitot Cp,max | NACA Report 1135 | 15-point derivation |
| 8 | Nose/body foredrag | NACA RM A52H28 | MAE 0.024, 5 shapes, 25 points (was 0.029) |
| 9 | AGARD-B transonic drag | AEDC-TR-70-100 | 6 Mach points, gates pass |
| 10 | Base drag (turbulent) | NACA TN 3393 | MAPE 15.9% |
| 11 | Base drag (laminar) | Chapman TN 2137 / TN 3393 | MAPE 4.4% |
| 12 | Fin wave drag | TN 3650 | 12 experimental points, gates pass |
| 13 | ShockGeometry pre-pass | NACA 1135 + Taylor-Maccoll | exact cone surface Mach |
| 14 | Fin CNa increment | NASA TM X-653 figs. 11a/3a | 1.72 vs 1.47 /rad (M 4.06, +16.9%, outside the +/-15.6% reading uncertainty), 1.28 vs 1.15 (M 5.82); gate +/-20% |
| 14a | Whole-vehicle CNa / xCP | Arcas TN D-4014 config 1 (re-digitized) | M 1.8-4.63: CNa MAPE 12.2%, xCP MAE 2.2 %L (M 1.5: +63%, +7.0 %L) |
| 14b | Whole-vehicle CNa | ADA636861 Basic Finner Table IX (all 8 multiple-fit groups) | MAPE 11.2%, M 1.08-4.30 (9.6% for M >= 1.8); transonic shots M 1.05-1.25 -14..-24% |
| 15 | Cmq accumulation | Strip-theory recomputation | exact (Tobak TN 3788 cone: -30% at M 1.5 to +18% at M 5) |
| 15a | Cmq + Cm_alpha-dot | ADA636861 Basic Finner Tables VII-IX | MAPE 31.9% (gate 40%) |
| 16 | Crossflow body Cd | Jorgensen TR R-474 | exact match (1.20) |
| 17 | Crossflow fin Cd | Hoerner Ch.3 + Jorgensen | 1.42 vs 1.43 |
| 19 | Magnus body fraction | BRL 1193 | 0.3 within 0.3-0.8 range |
| 20 | Vortex sideforce | Paul & Wedemeyer EOARD-TR-82-7 | Kv=0.20 ratio |
| 21 | Hypersonic cone drag | DTIC AD0487365 | MAPE 14.7%, M 6.5-17.2 (19.8% with Newtonian cone pressure; viscous interaction missing) |
| 22 | Finned vehicle total drag | ADA636861 Basic Finner (single-wedge fins, blunt 0.08-cal trailing edges) | MAPE 7.6%, M 1.08-4.30 (+8/+15% at M 1.08/1.29, -7..-8% at M 1.8-2.7); 14.3% with the fins taken as sharp double wedges |
| 22b | Planar (fin trailing-edge) base drag | NACA Report 1109 Fig. 8; TN 3548 Fig. 6; Love RM L53C02 Fig. 5 | Within 5% / 3% / 5% (`TwoDimensionalBaseDragTest`) |
| 23 | Step face drag | Hoerner 1965 figs. 20-34/35 | 0.02 in step at M 1.6-2: Cd 0.36 vs 0.14-0.75 measured (1.49 before) |
| 24 | Apache coast Cd | NASA X-721-66-568 Case 1 | M 2/2.5/3: 0.760/0.657/0.549 vs 0.704/0.643/0.590; M 5-8 still 4-36% low |

Plus: Van Driest II skin friction (now checked against a hand-computed TN D-6945 reference).

### Heuristic Claims (Not Externally Validated)

| Claim | Status |
|-------|--------|
| Pitch damping | Linear strip-theory Cmq + Cm_alpha-dot about the CG; upstream's heuristic only without a derivative |
| Magnus | Uncited heuristic, order of magnitude and sign only |
| Hypersonic thin cones (theta <= 8 deg) | Friction/base dominated; turbulent model on laminar data |
| Every entry in [Calibrated constants](#calibrated-constants) | Corpus-tuned or judgement |

### Phase 1: Foundation
- Shock solver matches NACA 1135 to < 0.1% for M 1.2-10, deflection angles 5-40 deg
- Atmosphere model matches US Standard Atmosphere 1976 to < 0.5% for alt 0-80 km
- Beta is continuous through M=1 and asymptotes to sqrt(M^2-1) by M=1.3

### Phase 2: Drag Models
- Cone pressure drag matches Taylor-Maccoll exact solution to < 1%
- No Cd steps across regime transitions (`DragMachContinuityTest`)
- Base drag trend and magnitude match published data
- Van Driest II skin friction: ~50% reduction at M=5 vs incompressible

### Phase 3: Stability & Shock Interaction
- CP moves aft at supersonic speeds as predicted by crossflow theory at small alpha
- Body CNa increases with Mach per slender body theory
- Fin CNa is continuous M 0.1-8 (`FinCNaMachContinuityTest`, largest step 1.66%)
- Fin local Mach is within a few percent of freestream behind ordinary shoulders after S1

### Phase 4: Hypersonic Extensions
- Modified Newtonian Cp_max matches Rayleigh pitot values to < 1% for M 2-50 (gamma = 1.4)
- Effective gamma is C1 in temperature and matches the vibrational partition function outside the 300-600 K phase-in (up to 0.005 above it inside)
- No NaN, Infinity, or divergence at M = 0, 0.999, 1.0, 1.001, 10.0, AoA = 0-20 deg

### Phase 5: Integration
- All standard rocket geometries produce valid results at M=10
- ShockGeometry subsonic: no overhead
- Regime transition continuity verified across full Mach sweep

---

## Corpus results

Seeded trajectory corpus on `release-fixes` after round 2 and its review (two consecutive `-Pslow` runs give identical output), against the pre-fix baseline (`f4e93b1ca`) and round 1 (`dd931ce32`). These numbers depend on the calibrated constants above. No constant was fitted to corpus data in round 2 or its review. The review fixes leave every SimVReal flight and MESOS unchanged to the printed digit; only the sounding rockets above M 4 move (Taylor-Maccoll pressure on sharp cones, vacuum bound on step and boattail base drag).

**SimVReal (24 HPR flights, RASAero II CDX1 imports):**

| Metric | Now | Round 1 | Pre-fix | RASAero II |
|---|---|---|---|---|
| Mean absolute apogee error | **5.67%** | 6.25% | 4.52% | 5.55% |
| Alphabetical split: even (train) / odd (held-out) | 4.75% / 6.59% | 5.71% / 6.78% | 4.24% / 4.81% | |
| 2026-05-01 split: dev-lock (9) / prospective holdout (15) | 8.17% / 4.17% | 9.37% / 4.37% | 4.94% / 4.27% | |
| Within +/-5% | 11/24 | 11/24 | 15/24 | 12/24 |
| Within +/-10% | 20/24 | 19/24 | 24/24 | 23/24 |

The slow-tier gate (mean < 5.0%) still fails. Since no constant was fitted, the splits only report where the error sits: the development-lock flights (supersonic closure cases and the subsonic outliers) carry it.

| Rocket | Real ft | Pre-fix | Round 1 | Now | Peak M | Split (alphabetical / 2026-05-01) |
|---|---:|---:|---:|---:|---:|---|
| A-601 Kinsel | 42771 | +4.2% | -2.2% | -0.1% | 2.17 | train / dev-lock |
| AeroPac 104K | 104659 | -1.2% | +1.8% | +2.3% | 3.08 | held-out / dev-lock |
| Blister | 9026 | -8.4% | -5.9% | -5.8% | 0.84 | train / holdout |
| Byrum | 5732 | +7.5% | +10.6% | +10.6% | 0.76 | held-out / holdout |
| Caliber Isp 04 Team 1 | 3837 | +3.2% | +3.8% | +3.8% | 0.67 | train / holdout |
| Caliber Isp 04 Team 2 | 3710 | +4.9% | +5.4% | +5.5% | 0.64 | held-out / holdout |
| Caliber Isp 04 Team 3 | 3964 | -1.9% | -1.4% | -1.3% | 0.64 | train / holdout |
| Caliber Isp 05 Columbia | 5085 | -6.1% | -5.5% | -5.4% | 0.85 | held-out / holdout |
| Caliber Isp 05 Discovery | 4930 | -3.2% | -2.6% | -2.6% | 0.81 | train / holdout |
| Cancer Descending | 6188 | -2.3% | +2.5% | +2.5% | 0.57 | held-out / holdout |
| Don't Debate This | 56573 | -6.1% | -9.0% | -6.5% | 3.14 | train / dev-lock |
| EZI-65 J450ST | 3965 | +4.9% | +9.4% | +9.4% | 0.61 | held-out / dev-lock |
| Full Metal Jacket BALLS 005 | 37981 | -1.9% | -10.9% | -7.0% | 2.32 | train / dev-lock |
| Full Metal Jacket Black Rock 6 | 30038 | -2.8% | -8.0% | -5.2% | 2.48 | held-out / dev-lock |
| Gibb | 3913 | +1.9% | +5.2% | +5.2% | 0.56 | train / holdout |
| Ion Drive | 8027 | -3.7% | -1.4% | -1.4% | 0.80 | held-out / holdout |
| Kline-Rogers L500 | 24771 | -2.4% | -3.8% | -3.8% | 2.00 | train / holdout |
| Proteus 6 | 85067 | +7.4% | +16.6% | +16.6% | 2.99 | held-out / dev-lock |
| Qu8k | 121478 | -3.0% | -8.0% | -5.4% | 3.54 | train / holdout |
| Rabia | 12745 | -6.5% | -0.9% | -0.9% | 1.19 | held-out / holdout |
| Rabia Short Fin Can | 10584 | -6.3% | -4.1% | -3.9% | 0.87 | train / holdout |
| Raven | 8815 | +7.6% | +14.8% | +14.8% | 1.12 | held-out / dev-lock |
| Thunder & Lightning | 3577 | +8.4% | +11.6% | +11.6% | 0.55 | train / dev-lock |
| Torrent | 12807 | -2.8% | -4.5% | -4.5% | 1.23 | held-out / holdout |

**Why the corpus is still above the pre-fix 4.52%:** the pre-fix figure relied on compensating errors (body lift zeroed above M 1.3 masking the one-face fin lift). Round 2 restored the supersonic margin with published physics; static margin does not move SimVReal apogees (every flight within 0.1%), and the remaining gap is drag and subsonic parity. Proteus 6 (+16.6%) and Raven (+14.8%, peak M 1.12) are unchanged since round 1; Byrum, EZI-65 and Thunder & Lightning (+9 to +12%) are subsonic, where every drag difference from upstream is pinned by the parity allow-list. The supersonic gains come from the sounding-drag lane's boundary-layer immersed shoulders (FMJ BALLS -10.9 -> -7.0%, Black Rock -8.0 -> -5.2%, Don't Debate This -9.0 -> -6.5%, Qu8k -8.0 -> -5.4%, A-601 Kinsel -2.2 -> -0.1%).

**MESOS 293K:** real 293,488 ft; pre-fix about 290k ft; round 1 49,702 ft (tumble); now **291,265 ft (-0.76%)**, no tumble. The slow-tier `testMesosFlight` and `testMesos293K` pass.

**Sounding-rocket corpus (V2):**

| Vehicle | Real ft | Pre-fix | Round 1 | Now |
|---|---:|---:|---:|---:|
| HEROS 3 | 106,000 | -63.4% | -58.3% | -58.0% |
| Arcas Flight 2 (blunt) | 78,000 | -29.2% | -61.1% | -15.7% |
| Arcas Flight 3 (blunt) | 90,200 | -38.8% | -66.4% | -27.1% |
| Arcas Flight 4 (secant) | 178,000 | -69.1% | -85.4% | -46.4% |
| Arcas Flight 5 (secant) | 171,400 | -67.9% | -84.8% | -44.4% |
| Nike-Apache 14.108 GI | 528,000 | +31.5% | +25.7% | +14.9% |
| Black Brant V VB | 897,638 | -7.0% | -2.1% | -0.4% |
| Nike-Apache 1965 (9 flights) | 470,000-595,000 | +24..+36% (2 zero apogee) | +19..+33% | +9.8..+21.4% |
| Nike-Cajun UM | 426,000 | +16.6% | +10.6% | +13.5% |
| Nike-Cajun Hurricane | 412,000 | sim error | -7.4% | -4.9% |
| Nike-Deacon no.1 / no.2 | 356,000 / 350,000 | -1.1% / -0.9% | -33.3% / -34.7% | -6.2% / -4.9% |

Seven-vehicle MAE: 43.8% pre-fix, 54.8% round 1, **29.6%** now; all 20 flights 35.3% round 1, **18.9%** now (19.0% before the review); historical solids (13) 13.1%. No flight tumbles before apogee; `SoundingRocketCorpusV2Test` now asserts that, and the known-failure ceiling is 60% (was 90%). Arcas still loses 16-46% and HEROS 3 58%; both are outside the supersonic margin problem (Arcas no longer tumbles) and are open. The Nike-Deacon closure involves compensating errors: TN 3739 figs. 10/11 show its measured coast Cd at M 1.6-2.7 about 1.4x the model's, so the synthesized Deacon motor or the inferred fin geometry is also off.

**Wall time:** Qu8k about 0.16 s per simulation warm (before 4.08 s), Raven about 0.03 s (before 0.16 s), mainly from the cone-solver and shock-geometry caches and the drag-lane geometry cache.

---

## Known limitations

- **SimVReal gate.** Mean apogee error 5.67% against the 5.0% gate (RASAero II: 5.55%). Proteus 6 (+16.6%) and Raven (+14.8%) are the largest residuals; the subsonic over-predictions (Byrum, EZI-65, Thunder & Lightning) are subsonic, where every drag difference from upstream is pinned by the parity allow-list.
- **Transonic fin lift hump.** The fin CNa bridge from M 0.9 to the two-face supersonic value at M 1.5, with the interference factor of 9c, peaks at M 1.3-1.5 and over-predicts the Arcas (+63% CNa and CP +7 %L aft at M 1.5). It is not general: the Basic Finner CNa is 14-24% low at M 1.05-1.25 and within 5% at M 1.33-1.38. Strip theory has no tip losses at low `beta A`. Jorgensen's viscous crossflow term is also too high at M 1.5-1.8 (Arcas fins-off +53..+62%).
- **Pitch damping at M 1.05-1.12.** The Basic Finner Cmq + Cm_alpha-dot is +84..+124% of the range data while its CNa is 14-17% low: the lift distribution (arm squared) and the fixed Cm_alpha-dot / Cmq ratio, not the fin CNa, carry the excess. Not diagnosed.
- **Base pressure at high Mach.** The base drag is capped at the vacuum value, which is active from about M 2.6 (fin cans on an expanding sleeve), M 3.5 (four-fin bases) and M 4.41 (plain bases); the base pressure is then zero, while measured base-drag ratios stay at or below 0.73 of vacuum at M 3 and 0.92 at M 5 (Hoerner 1965, fig. 16-6, upper fairing). Bounding the base by that fairing (blended in over M 2-3) was tried in the round-2 review: SimVReal 5.67% -> 5.63%, but the Nike-Apache flights rise by 3.3 pp (+13..+25%) and the Apache coast Cd at M 3 falls from -6.9% to -16.1% of the Handbook Case 1 value (`apachePreIgnitionCoastCdMatchesHandbook` tolerance 15%). The Apache is short of coast drag above M 3 under either bound (-15% at M 3.5 to -31% at M 6), so the vacuum bound hides part of a deficit that lies elsewhere (viscous interaction, the corpus-calibrated finned-base factors). Not adopted, pending that drag work.
- **Nose-cylinder lift is not validated against TM X-653.** The sharp cone plus 2 d forebody is 2.87 per rad (0.050 per deg) at M 4-6; an approximate reading of TM X-653 fig. 3(a) gives 0.04-0.045 per deg for N_S C. The TM X-653 fin check subtracts the forebody and does not see this.
- **Hypersonic viscous interaction** (laminar, `M^3 / sqrt(Re)` parameter) is not modelled. Slender cones at M 14-17 are 16-33% low on total drag (DTIC AD0487365), and the Apache coast Cd is 22-36% low at M 6-8 (Handbook X-721-66-568), consistent with the Nike-Apache 1965 overshoot (+10 to +22%).
- **Arcas and HEROS 3** apogees remain 16-58% low; not diagnosed.
- **Roll forcing and roll damping are inconsistent with each other.** Both are continuous in Mach. However, the subsonic roll damping uses the 2-D lift slope `2 pi / beta`, while the cant forcing uses the finite-aspect-ratio fin CNa. As a result, the equilibrium tip helix angle of a canted fin set, `p (r + s) / V` per radian of cant, is 0.4-0.7 subsonic and 1.95 supersonic for a fin of aspect ratio 1.3 (`RollMachContinuityTest` geometry). It should be roughly independent of Mach.
- **Unstable example pods.** With damping taken about the CG, the separated pods of the bundled "Pods--powered with recovery deployment" example (CG aft of CP) diverge during the pod motors' tail-off. The simulation completes; the pod branch tumbles with the warning "Stage began to tumble under thrust".
- **Trailing-edge bevel `FX3`** is not imported; F10 assumes a symmetric bevel.
- **Shock-geometry recovery length** is capped at 2 diameters, which binds for most cases above about M 3.
- **Analytical nose curves end at M 10** and are held constant above.
- **Plume and aeroelastic models** are inactive.
- **Data files:** the repo's digitized Arcas CSV (`arcas_wind_tunnel_combined_2026_05_02.csv`) has supersonic CNa about half the plotted slopes; `StaticMarginReferenceData` holds a re-digitization. The CSV is left unedited.

---

## Release fixes (2026-10-13)

One line per item. Branch `release-fixes`; lane commits 7806c73 (tests), f2ee156 / 951087f (stability), 14cd6fb (drag), a587769 (fins), 2c8c01e (body), 34f6bce / 88c871b / 629b5ea (sim); integration bc284ca, f238dd5; review c599509, 1c364b8.

**Drag**
- D1: CN sin(alpha) is no longer added to CD or axial drag; CD = friction + pressure + base (+ override).
- D2: Van Driest II returns the average Cf with Sutherland F_theta; C1 blend over M 0.9-1.1; compressible laminar term for perfect finish; Goddard rough-wall floor.
- D3: Viswanath boattail factor rewritten (no Mach dependence, no 6 deg jump, applies only next to the base, including the boattail's own base after review).
- D4: Rounded-fin base scale hands back to 0.55 by a smoothstep over M 1.2-1.4 instead of a step at M 1.3.
- D5: High-alpha crossflow sums every fin and instance; continuous crossflow Cm rescale.
- D6: Power-on reduction applied after the laminar blend, only to the plume base; default A_e/A_b 0.3 (retained 0.4).
- D7: Core-stack length and radius (on-axis, no pod multiplicity) for Fix C and the BL factor.
- D8: Transonic base polynomial rebuilt from the effective Devan-Ashwood intercept (continuous at M 1.5).
- D9: Step stagnation drag confirmed as the Rayleigh pitot fit times 0.85 (not a bug; test added).
- D10: Dead `TransonicAreaRule`, `RationalBlend` and duplicate tables removed.
- D11: Wrong-signed thick-BL amplifier replaced by the Chapman-Korst / ESDU 77021 factor (<= 1), turbulent part only.
- D12: Per-calculator geometry cache keyed on configuration identity, modIDs and stage mask.

**Fins**
- F1: Transonic similarity without the M < 2 gate; C1 weights; Helmbold-Diederich peak; freestream K_trans.
- F2: Transonic-similarity override faded in only from M 0.9; CNa equals Barrowman at M <= 0.9.
- F3: Square-fin trailing-edge base drag per fin (N^2 term removed).
- F4: Rounded fins charged half the square-edge base drag (upstream value); optional explicit trailing-edge thickness.
- F5: Fin-body junction drag per fin (N^2 removed).
- F6: Local-flow switch replaced by a smoothstep weight in abs(dM) (q ratio later removed in review).
- F7: NACA Report 1307 slender-body K_W(B)/K_B(W) implemented in PittsNielsenKaattari (applied from round 2, P1).
- F8: Busemann K1/K2/K3 in closed form at any supersonic Mach, also for roll damping.
- F9: Fitted K1 floor replaced by the subsonic-leading-edge delta-wing lift ratio.
- F10: Fin wave drag with sweep factor g(m) and bevel-dependent section factor; LE/TE terms capped.
- F11: Transonic roll damping continuous at M 0.9 and 1.5.
- F12: SBLI onset and separation smoothed (M 1.2-1.4; Cp ratio 1-1.25).
- F13: Fin position on pods uses the position relative to the assembly.
- F14: theta_max tabulated once; FlightConditions clones removed.

**Body**
- B1: Galejs crossflow lift restored for body tubes, blended into Jorgensen eta Cd_c over M 0.8-1.2 and kept at all supersonic Mach.
- B2: Upstream subsonic nose law a M^b + 0.8 sin^2(phi) restored; tangent-ogive fix kept.
- B3: Expanding transitions use the nose curve on the annulus (Taylor-Maccoll, detached-shock law).
- B4: Forward-step stagnation/recovery drag removed from SymmetricComponentCalc (charged once elsewhere).
- B5: Dahlem-Buck override replaced by the second-order shock-expansion march on the real profile.
- B6: Tube fins use upstream's model at all Mach; Kantrowitz function corrected.
- B7: Rail buttons use upstream's subsonic model; supersonic model blended in from M 0.8.
- B8: 30% CP shift removed; potential and crossflow terms keep their own CPs.
- B9: Newtonian Cp_max from a frozen normal shock with effective gamma only for the stagnation compression.
- B10: Bounded static cache of pressure-drag curves.

**Stability**
- S1: Shoulder pressure recovery (NACA TR 1328), total-pressure loss kept, sonic shoulder behind detached shocks.
- S2: Linear damping implemented; yaw damping limit and sign fixed. In round 2 it is applied about the CG, with a stiffness bound in the steppers.
- S3: Forebody, body-fixed, spin-suppressed vortex side force with yaw moment.
- S4: getCP / getForceAnalysis / getWorstCP use the shock geometry of their own conditions.
- S5: Detached compressions use a normal shock instead of being dropped; logging at debug level.
- S6: Per-calculator shock-geometry cache on a 0.002 Mach grid with interpolation.
- S7: Effective gamma C1 in temperature (exactly 1.4 to 300 K).
- S8: AblationConfig without system properties; Warning.ABLATION_ACTIVE when any knob is set.
- S9: Oblique-shock bracket extended past the wedge limit; near-detachment root search.
- S10: FlightConditions equals/hashCode/modID cover the new fields.
- S11: AeroelasticModel deterministic and inert; atmospheric sounding log-pressure interpolation and hydrostatic extrapolation.
- S12: Magnus documented as an uncited heuristic; evaluation order kept bit-exact.

**Simulation and files**
- G1: Rocket panel refreshes on motor, event, undo and configuration changes.
- G2: Nozzle exit diameters and forced-turbulent flag saved to .ork only when set.
- G3: Override CD computed on a rocket copy without firing change events.
- G4: Worst-case CP over roll angle computed in the background.
- G5: RASP loader skips malformed motors whole (and accepts files without separators after review).
- G6: Duplicate `thrustcurves.db` removed.
- G7: Gyroscopic term with a precession step bound. Round 2 removed the 500-1000 Pa fade.
- G8: Never-populated flight data types removed; Cmq + Cm_alpha-dot and Cy_pa stored.
- G9: Power-on thrust state wired (core motors only, level 1 while the jet is present, RK4 and RK6).
- G10: Rocket panel executor and timers shut down on close.
- G11: [PERF] and debug prints removed.
- G12: RASAero motor lookup consults the OpenRocket database on every lookup.
- G13: Annotation scan failures logged.
- G14: Unused SixDOFState removed; RocketFigure3d back to upstream invoke.
- G15: New .ork elements written only when set.
- G16: RASAero low-profile rail guides imported with an explicit zero CD.

**Tests**
- T1: Benchmarks can fail (TwoToTango, CDX1 nozzle sensitivity, SimVReal import, CDX1 stability, Ion Drive boattail).
- T2: Tests write under core/build; paper/data only with -Psweeps.
- T3: Hard-coded machine paths removed; shared TestRepo resolver.
- T4: Diagnostic prints routed through TestLog (-Pverbose).
- T5: Binary test results under build/tmp, pruned after a day.
- T6: Parity and hypersonic reference tests left unmodified.

**Integration and review**
- Barrowman 1 + tau kept at every Mach until K_B(W) is implemented (F7 slender-body K_W(B) alone reverted); superseded by round 2, P1.
- `TYPE_PITCH_DAMPING_DERIVATIVE` stores the applied Cmq + Cm_alpha-dot. It is NaN where the heuristic stood in, under recovery and on the ground. `TYPE_YAW_DAMPING_MOMENT_COEFF` was never populated before; it now holds the applied yaw damping.
- Fin body-surface q ratio no longer applied; hexagonal LE drag kept across shock detachment; smooth t/c fade for transonic similarity; Hermite slope includes alpha terms.
- Clipped transition profiles in the curve key; ogive curve continuous in parameter; rail-button wave drag on the notched area; dead Dahlem-Buck and drag-divergence code deleted.
- TR 1328 recovery length uses Omega_1/Omega_2.
- Trailing-edge thickness persisted in .ork; Cmq label `Cmq+Cmα̇`.
- Sounding-rocket corpus test enforces per-vehicle and mean ceilings with named known failures; `SupersonicBaselineTest` rows that moved > 1% re-captured; `subsonic_fork_deltas.csv` regenerated for D1, F5 and the boattail change.

**Round 2 (2026-10-14)**

Lane commits e4d8f04ad (static margin), 3f4ea57fd (dynamics), 5a7349d33 (sounding-rocket drag), merged on `release-fixes`, then integration and leftover fixes.
- P1: NACA Report 1307 fin-body interference above M 0.8: slender-body K_W(B) plus slender-body or planar-model supersonic carry-over K_B(W), cut at the body end, acting at its own centroid (Section 9c).
- P2: Supersonic nose-cylinder lift and CP from DATCOM 4.2.1.1-21 / 4.2.2.1-23 (Section 9a).
- P3: Supersonic fin CNa and roll damping use both faces, `2 K1 alpha + 2 K3 alpha^3` (Ackeret 4/beta), instead of the windward face alone (Section 9b).
- P4: Arcas TN D-4014 wind-tunnel model and re-digitized reference data; TM X-653 references corrected (`StaticMarginValidationTest`).
- Q1: Pitch centre set to the CG in the stepper (it was never set, so all rotary derivatives used the nose tip, as upstream); linear damping applied about the CG, heuristic only as fallback; stiffness step bound.
- Q2: Gyroscopic term at every dynamic pressure; RK6 shares the RK4 rotational dynamics.
- Q3: Damping flight-data types hold the applied values; `TYPE_YAW_DAMPING_MOMENT_COEFF` populated.
- R1: Base drag bounded by the vacuum value 2/(gamma M^2); Apache fin shroud added to the Nike-Apache orks (Handbook X-721-66-568 fig. 6).
- R2: Slender-cone Cp falls back to linear slender-cone theory where the Taylor-Maccoll root search fails (Nike-Deacon -33%/-35% at round 1 -> -6%/-5%).
- R4: Shoulder, flare and step faces charged at the boundary-layer profile's local q (Hoerner p. 5-6).
- Integration: unsourced transonic Cmq augmentation (3.5x at M 1) removed; slow-tier baselines that pinned pre-fix physics re-captured (SupersonicBaselineTest P1-P3, HypersonicConeDragBenchmarkTest flattening asserted on the forebody).
- Tumble check: the crosswind exemption covers only the post-rail-exit kinematic transient (AoA falling every step since rod clearance), not the whole flight; a finless rocket in a gusty crosswind is still reported as a tumble (`LaunchTransientTumbleTest`).
- Determinism: the wind-model seed is no longer part of `PinkNoiseWindModel.equals` (copyConditionsFrom reported a change on every call); multi-level wind seeds derive from the level altitude; `InstanceMap` iterates in component-tree order (component hashes are random UUIDs, so per-component sums differed in the last bits between loads); corpus tests all seeded. Documents find and remove simulations by identity.
- Rebrand: the 14 translations name OpenRocket Plus where English does; bug reports go to the fork's GitHub issue tracker.

**Round 2 review (2026-10-14)**

- Sharp cones keep the Taylor-Maccoll surface pressure at every Mach; Modified Newtonian (15-35% low on sharp cones of 5-16 deg at M 6-9) is blended in for the shock-expansion shapes only. DTIC AD0487365 MAPE 19.8% -> 14.7% (Sections 4a, 4f).
- The vacuum base bound also caps the base Cd charged to boattails, aft-facing steps and tube interstices (Section 5a). Replacing the bound with Hoerner's measured envelope was tried and not adopted (Known limitations).
- Supersonic carry-over is cut along the root chord for fins that overhang the body end; fins on pods and side boosters measure their afterbody on their own body, not the core's (Section 9c).
- Nose-cylinder lift: the afterbody stops at the active body's aft end (a separated booster no longer counts); near-conical ogive and parabolic noses take the cone-cylinder chart (Section 9a).
- Interference factor in Mach documented and pinned by a test; not smoothed, because the Basic Finner range data are already under-predicted at M 1.05-1.25 (Section 9c).
- `TYPE_PITCH_DAMPING_DERIVATIVE` records the derivative as applied, including the stiffness cap.
- Tobak & Wehrend comparison: Cmq_d = 2 (L/d)^2 Cmq_L (the factor 2 was missing); strip theory is -30% at M 1.5 and +18% at M 5, not +44..+155%.
- A separated stage or pod set that tumbles under thrust tumbles with a warning instead of aborting the simulation; every bundled example completes again.
- Basic Finner CNa checked against all eight Table IX groups (11.2%; the former 7.5% was over single shots mislabelled as Table IX); transonic shots tracked; Cmq MAPE gate 75% -> 40%, envelope 5x -> 3x; sounding-rocket known-failure ceiling 90% -> 60% and a no-tumble assertion; the DTIC total-drag trend kept as a disabled known-shortfall test.
- Determinism: `InstanceMap` is a composed, synchronized LinkedHashMap, so every mutator and view keeps component-tree order; the slender-body share normalisation is summed in that order.
- Update check: a 404 from `/releases/latest` (no full release yet, as in a beta series) falls back to the release list instead of failing.
- Rebrand: the Arabic bundle (transliterated name) and the es/tr/ru variant spellings now say OpenRocket Plus; the JRE dialog, the Quit action and the RASAero motor-lookup warnings use the product name.
- `_build_v2_orks.py` writes the Apache fin shroud and fairing (fixed ids) and so reproduces `nike_apache.ork`; the fin-height reference body is documented.

---

## Future Work

### Transonic fin lift
Replace the M 0.9-1.5 cubic bridge with a method that has tip losses at low `beta A` (e.g. DATCOM 4.1.3.2 transonic charts), validated against Arcas M 1.5 and the Basic Finner range data at M 1.05-1.4 (CNa and Cmq).

### Pitch damping derivative
The strip-theory Cmq is 30% below Tobak & Wehrend at M 1.5 and 18% above at M 5 for a cone, about 2x the Basic Finner range data at M 1.05-1.12 although the model's CNa is low there, and the Cm_alpha-dot / Cmq ratio is fixed. Replace both with a method validated against range data (e.g. the DATCOM 7.4.1 body-plus-fin buildup, with the apparent-mass term), holding out a second free-flight dataset.

### Hypersonic viscous interaction
Add laminar viscous-interaction induced pressure (Hayes & Probstein; `chi = M^3 sqrt(C / Re)`) for slender bodies above about M 6, validated against DTIC AD0487365 and the Apache Case 1 coast Cd.

### Remaining integration
- **Trailing-edge bevel:** import RASAero `FX3` into the trailing-edge wedge length (and the trailing-edge thickness field).
- **Plume model:** set the plume state from the simulation.
- **Aeroelastic coupling:** `AeroelasticModel.java` is inert; needs the chordwise arm and validation against real flutter/divergence data.

### Phase 6h: Hoerner cylindrical-afterbody hypersonic pressure drag (diagnosed 2026-05-06)

**Status:** Diagnosed during V2 corpus expansion. Not yet implemented. The numbers in this subsection were measured before the release fixes; after round 2 (vacuum base bound, Apache fin shroud) the nine flights are +10% to +22% and the mean Case-1 deficit for M >= 5 is +0.094 (`NikeApacheCoastCdDiagnosticTest`).

**Symptom.** Nine independent Nike-Apache flights from NASA X-721-67-103 (1965 Wallops/WSMR set) overshoot apogee by +24% to +38% in ORP (+19% to +33% after the release fixes). Error scaled monotonically with peak Mach before the fixes: Nike-Deacon (M=5.0) closed at -1%, Nike-Cajun UM (M=6.2) at +17%, Nike-Apache 1965 (M=6.4-7.0) at +24-38%. Motor mass, total impulse, Isp, and burnout velocity have all been verified against NASA X-721-66-568 spec. The bias accumulates during the ballistic coast from Apache burnout (M=7, ~24 km altitude) to apogee (~200 km, M=0).

**Diagnosis.** Reference: NASA X-721-66-568 Appendix A p.66 ("APACHE DRAG COEFFICIENTS", Case 1 COASTING), pre-fix ORP values:

| Mach | Cd handbook | Cd ORP | Deficit |
|---:|---:|---:|---:|
| 5.0 | 0.454 | 0.378 | **+0.076** |
| 6.0 | 0.412 | 0.349 | +0.063 |
| 7.0 | 0.388 | 0.338 | +0.050 |
| 8.0 | 0.384 | 0.331 | +0.053 |

Mean Cd deficit for M >= 5: **+0.0595**. The deficit lived entirely in the pressure-Cd component, which plateaued at 0.234 from M=2 through M=8 in ORP; the handbook curve sits around 0.30 in that regime.

Root cause: `slenderBodyPressureCD` in `BarrowmanDragCalculator.java` multiplies the slender-body supersonic pressure-drag correction by a smoothstep that decays to **zero at M=5** (`SLENDER_BODY_MACH_DECAY_END = 5.0`). For high-L/D bodies (Apache L/D = 17.4), Hoerner Ch. 17 documents BL-displacement / viscous-inviscid pressure drag persisting at all supersonic Mach.

**Proposed fix.**
1. Extend `SLENDER_BODY_MACH_DECAY_END` from 5.0 to ~12.0 (structural correction, max ~0.006 Cd contribution -- small on its own).
2. Add a new `hypersonicBodyPressureCD` term gated on `bodyLD > 15 AND mach > 3`, magnitude calibrated against the X-721-66-568 Case 1 table. Any such term would be another calibrated constant.

**Validation gates.** Nike-Deacon (now -6.1% / -4.8%) must not regress. Apache nine-flight 1965 mean error must close to within +/-10%. Transonic Raven/Rabia corpus and SimVReal high-L/D outliers (anchored by Fix C) must not regress.

**Existing diagnostic infrastructure.** `core/src/test/java/info/openrocket/core/aerodynamics/NikeApacheCoastCdDiagnosticTest.java` loads `nike_apache.ork`, analyses the Apache stage, sweeps coast Mach, and prints the comparison table above (`-Pdiagnostics -Pverbose`).

### Phase 7: Advanced Geometries & Multi-Body Dynamics
- 7a. Multi-body shock interference (parallel staging)
- 7b. Ring fin / tube fin supersonic model (Kantrowitz limit; `KantrowitzLimit` is reference-only)
- 7c. Protuberance wave drag (3D isolated bodies)
- 7d. Interstage stepped base drag (forward-facing steps)

### Phase 8: High-Fidelity Viscous & Dynamic Stability
- 8a. Dynamic stability transonic/supersonic pitch damping (Tobak-Wehrend advanced DATCOM)
- 8b. Shock-boundary layer interaction refinement (L_sep can exceed the chord on thick fins)
- 8c. Dynamic boundary layer transition mapping (partially implemented via `laminarFraction()`)
- 8d. High AoA asymmetric vortex shedding (partially implemented via the forebody side force)

### Phase 9: Modern Extensions & Coupled Physics
- 9a. Aeroelastic coupling (framework exists, inert)
- 9b. Full 6-DOF simulation (inertial asymmetries)
- 9c. Real atmospheric data ingestion (.rasp, CSV soundings)
- 9d. Surrogate modeling (data-driven acceleration)
- 9e. Plume-induced flow separation (`PlumeModel.java` exists, not wired)

---

## Key Source Files

| File | Purpose |
|------|---------|
| `BarrowmanCalculator.java` | Orchestrator: shock-geometry cache, stability + drag dispatch, vortex side force |
| `BarrowmanDragCalculator.java` | Drag assembly: Van Driest II friction, form factor, base drag (Devan-Ashwood/Hart, Chapman laminar, BL factor, Viswanath, finned base, power-on), step drag, Fix C, geometry cache |
| `BarrowmanStabilityCalculator.java` | Stability: linear Cmq + Cm_alpha-dot damping (heuristic fallback), Magnus, forebody normal force |
| `ShockGeometry.java` | Supersonic pre-pass: nose shock, surface marching, TR 1328 recovery, Mach-grid cache |
| `ChapmanKorstBaseDrag.java` | Chapman laminar base drag; Chapman-Korst BL reduction and momentum thickness |
| `FlightConditions.java` | Mach, beta (Hermite spline), AoA, thrust level, nozzle area ratio |
| `AtmosphericConditions.java` | Sutherland viscosity, speed of sound, effective gamma |
| `AblationConfig.java` | Model-sensitivity knobs (production defaults; any change raises Warning.ABLATION_ACTIVE) |
| `AeroelasticModel.java` | Fin aeroelastic effectiveness (inert) |
| `PlumeModel.java` | Plume expansion and fin effectiveness (not wired) |
| `ObliqueShockSolver.java` | Theta-beta-Mach, Taylor-Maccoll cone flow, pressure coefficients |
| `NormalShockRelations.java` | Exact normal shock jump conditions |
| `PrandtlMeyerExpansion.java` | Isentropic expansion fan relations |
| `FinSetCalc.java` | Fin CNa (two-face Busemann closed form, subsonic-LE ratio, transonic similarity, local Mach), NACA 1307 interference, wave/LE/base/junction drag, SBLI, roll damping |
| `SymmetricComponentCalc.java` | Nose/flare wave drag (TR-R-100, Taylor-Maccoll, shock-expansion, Newtonian), Galejs/Jorgensen crossflow, pressure-curve cache |
| `PittsNielsenKaattari.java` | NACA Report 1307 slender-body K_W(B), K_B(W) and the planar-model supersonic carry-over (applied by `FinSetCalc`) |
| `NoseCylinderSupersonicLift.java` | DATCOM supersonic nose-cylinder CNa and CP charts |
| `TransonicSimilarity.java` | Transonic similarity rule for fin CNa |
| `FreeInteractionSBLI.java` | Free-interaction theory for shock-BL interaction at fin roots |
| `TubeFinSetCalc.java`, `RailButtonCalc.java`, `KantrowitzLimit.java` | Tube fins, rail buttons, inlet start limit (reference) |
