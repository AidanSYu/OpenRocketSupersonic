---
title: 'OpenRocket Plus: Open-Source Supersonic Aerodynamic Extensions for Rocket Trajectory Simulation'
tags:
  - aerodynamics
  - rockets
  - supersonic
  - flight simulation
  - Java
  - open source
authors:
  - name: Aidan Yu
    orcid: 0009-0005-9589-5314
    corresponding: true
    affiliation: 1
affiliations:
  - name: Department of Mechanical Engineering & Materials Science, Duke University
    index: 1
date: 9 November 2026
bibliography: paper.bib
license: GPL-3.0
repository-code: 'https://github.com/AidanSYu/OpenRocket-Plus'
---

# Summary

OpenRocket Plus extends OpenRocket [@niskanen2009] with a physics-based
supersonic aerodynamic model suite, enabling six-degree-of-freedom trajectory
simulation of high-power and research rockets into the supersonic regime. The
original OpenRocket aerodynamic core is built on the Barrowman slender-body
method [@barrowman1967], which assumes subsonic, shock-free flow and becomes
progressively inaccurate above approximately Mach 0.8. OpenRocket Plus adds a
shock-geometry pre-pass and a set of compressible-flow component models — shock
relations, wave drag, base drag, and compressible skin friction — to the same
well-structured Java codebase, while preserving full backward compatibility with
existing `.ork` design files and the familiar trajectory simulator. The fork is
developed with the goal of eventual integration into upstream OpenRocket.

Integrated flight prediction is close to the commercial tool RASAero II
[@rogers2015], with no model constant fitted to the flight data. On a benchmark of
24 high-power rocket flights with recorded apogees (up to Mach 3.6), the mean
absolute apogee error is 5.92%, against 5.55% for RASAero II on the same flights;
on RASAero II's own published apogee-accuracy table, the 31 flights that can be
modelled from published rocket files give 6.61% against 6.06% for RASAero II's
published predictions. This software paper describes the artifact itself — its
architecture, installation, testing, and extensibility. The models and every
validation figure are documented, with references, in the repository's
`SUPERSONIC_MODELING.md`.

# Statement of Need

High-power rocketry vehicles, university sounding rockets, and amateur research
projects routinely reach Mach 2 and beyond. Open-source trajectory simulators —
OpenRocket and RocketPy [@rocketpy2021] — rely on the Barrowman equations, which
assume subsonic, shock-free, incompressible-boundary-layer flow and therefore
lose fidelity through the transonic regime and above. Several specific
limitations constrain the original OpenRocket above approximately Mach 0.8:

1. A clamped compressibility factor (`MIN_BETA = 0.25`) that freezes $\beta$
   through the transonic regime instead of following $\beta = \sqrt{|M^2 - 1|}$,
   flattening every coefficient that scales with $1/\beta$.
2. No wave-drag computation: fin and body pressure drag are missing supersonically,
   under-predicting total drag.
3. Tabulated nose-pressure data limited to roughly Mach 3, with unphysical linear
   extrapolation above that.
4. Linear fits for speed of sound and viscosity that err well outside the
   near-sea-level temperature range.
5. No shock geometry: every component receives freestream conditions even though
   the nose shock reduces local Mach at downstream stations.
6. No supersonic center-of-pressure correction, with consequences for predicted
   stability margins.

The commercial tool RASAero II [@rogers2015] offers the needed accuracy for this
class of work but is closed-source, Windows-only, and cannot be extended or
independently audited. Recent open-source aerospace tooling [@quintart2025] and
amateur-supersonic studies underscore the demand for inspectable, reproducible
simulation, yet no open-source tool currently couples six-degree-of-freedom
trajectory simulation with validated supersonic aerodynamics. OpenRocket Plus
fills that gap.

# State of the Field

Table 1 summarizes the aerodynamic capabilities of the principal tools.

**Table 1. Aerodynamic capability of comparable simulation tools.**

| Tool | Trajectory | Supersonic aero | Open source |
|------|-----------|-----------------|-------------|
| OpenRocket (original) | Yes (6-DOF) | No (Barrowman, M < 0.8) | Yes |
| RASAero II | Yes (3-DOF) | Yes | No |
| RocketPy | Yes (6-DOF) | No (Barrowman) | Yes |
| Digital DATCOM | No | Yes (empirical) | No |
| OpenFOAM / SU2 | No | Yes (CFD) | Yes |
| **OpenRocket Plus** | **Yes (6-DOF)** | **Yes** | **Yes** |

Missile DATCOM and the Aeroprediction lineage [@sooy2005] provide many of the
same empirical methods but require specialist expertise and produce coefficient
tables rather than integrated trajectories. Full CFD codes such as OpenFOAM or
SU2 resolve supersonic flows in detail but are impractical for iterative vehicle
design or routine flight simulation. OpenRocket Plus uniquely combines
six-degree-of-freedom trajectory simulation, supersonic aerodynamics, and a
fully open, extensible codebase.

# Software Design

OpenRocket Plus is written in Java and built within OpenRocket's multi-module
Gradle project (a core simulation library plus a Swing UI). The aerodynamic
pipeline follows the original Barrowman pattern — an orchestrating
`BarrowmanCalculator` delegates to per-component calculators — extended by a
supersonic pre-pass:

```
BarrowmanCalculator
+-- ShockGeometry.compute()      [supersonic pre-pass, inert at M < 1]
+-- BarrowmanStabilityCalculator [CN, CP, Cmq, Magnus, vortex sideforce]
+-- BarrowmanDragCalculator      [friction + pressure + base + power-on]
```

`ShockGeometry` runs once per timestep. It walks the rocket nose-to-tail,
applying the $\theta$–$\beta$–$M$ relation and Taylor–Maccoll cone flow
[@taylormaccoll1933] at the nose, then marching downstream through transitions
with oblique-shock and Prandtl–Meyer relations [@naca1135] to produce local Mach,
pressure, and temperature at each axial station. The pre-pass is verified
bit-for-bit against Taylor–Maccoll cone solutions and analytic shoulder geometry.
Below Mach 1 it returns freestream conditions with no extra computation. Each
downstream calculator then reads its local post-shock conditions rather than
freestream, correcting fin normal-force slopes, dynamic pressure, interference
factors, and drag coefficients. The pre-pass is best understood as an
architectural seam that supplies correct local flow to the supersonic component
models; its contribution to integrated apogee is small (the dominant apogee
driver is base drag), but its local-flow fidelity is what makes the downstream
supersonic models physically consistent.

The principal component models are: a complete oblique/normal-shock and
Prandtl–Meyer package [@naca1135]; Taylor–Maccoll exact wave drag for conical
noses [@taylormaccoll1933] with shock-expansion theory for ogives;
DATCOM Section 4.1.5.1 fin wave drag [@datcom1978]; a base-drag suite spanning
laminar, turbulent, and boattail regimes whose supersonic correlation
($C_{d,\mathrm{base}} = 0.064 + 0.186/M^2$) is presented as an empirical
correlation validated against NACA TN 3393 [@chapman1955] and consistent with
ESDU 77021 [@esdu77021]; Van Driest II compressible skin friction [@hopkins1971];
and Modified Newtonian theory for the hypersonic regime [@anderson2006].

All Mach-regime transitions are $C^1$-continuous. The compressibility factor
$\beta = \sqrt{|M^2 - 1|}$ uses a cubic Hermite spline through M 0.95–1.05; base
drag blends across M 0.85–1.3; turbulent base drag activates over M 1.2–1.4; fin
wave drag ramps in over M 0.9–1.2; Modified Newtonian blends into the
shock-expansion result over M 4.0–6.0. $C^1$-continuity is an architectural
requirement: discontinuities cause the Runge–Kutta trajectory integrator to
oscillate when the vehicle repeatedly crosses a Mach threshold.

**Table 2. Mach-regime blending regions ensuring $C^1$-continuous simulation.**

| Physical quantity | Blending range | Method |
|:------------------|:--------------|:-------|
| Compressibility factor $\beta$ | M 0.95–1.05 | Cubic Hermite spline |
| Skin friction | M 0.9–1.1 | Polynomial blend |
| Base drag | M 0.85–1.3 | $C^1$ cubic blend |
| Fin wave drag | M 0.9–1.2 | Hermite activation |
| Modified Newtonian | M 4.0–6.0 | Smoothstep |

An alternative `LookupTableDragCalculator` and `LookupTableStabilityCalculator`
accept user-supplied CSV tables as overrides, enabling direct comparison against
CFD or wind-tunnel data for a specific vehicle.

# Installation and Use

OpenRocket Plus builds with the bundled Gradle wrapper and requires a Java 17+
JDK. The graphical application launches with `./gradlew run`; a runnable
distribution is produced with `./gradlew :swing:build`. Existing OpenRocket
`.ork` design files open unchanged, and the supersonic models engage
automatically once a simulation crosses into the transonic regime — no
configuration is required for the default physics path. Per-vehicle CSV override
tables can be supplied through the lookup-table calculators for users who wish to
drive the trajectory with external CFD or wind-tunnel coefficients. Full build
and usage instructions are maintained in the repository README.

# Testing

Each aerodynamic model is an independently testable Java class with an explicit
Mach validity range, and the supersonic suite is covered by a dedicated set of
JUnit tests (the broader project ships a large existing OpenRocket test suite).
The default test tier runs with `./gradlew :core:test`; the heavier validation
benchmarks (`-Pslow`) and parameter sweeps (`-Psweeps`) are opt-in through Gradle
properties. Each model carries checks against a primary reference, and open
gaps are listed as known limitations rather than treated as closed. The flight
benchmark's rocket and motor files are third-party RASAero II files and are not
redistributed; the flight table (measured apogees, record types and RASAero II
predictions) is in the repository, and the corpus tests run when a local copy of
the files is supplied through the `ORP_VALIDATION_DATA` setting and are skipped
otherwise.

Table 3 lists representative component benchmarks; the full list, with the test
class that checks each row, is in `SUPERSONIC_MODELING.md`.

**Table 3. Representative component-level benchmarks.** Generated values from the
repository's validation table (`docs/validation/README.md`), which lists every
comparison with its gate and how independent its data are of the model.

| Subsystem | Reference | n | Mean \|error\| (bias) | Data |
|-----------|-----------|---|-----|------|
| Nose foredrag (5 shapes) | NACA RM A52H28 [@a52h28] | 25 | 0.024 in $C_D$ (+0.024) | independent |
| RM-10 fore drag, M 0.95–3.0 | NACA TN 3320 (flight) | 16 | 6.0% (+1.4%) | independent |
| Arcas axial force, M 1.5–4.63 | NASA TN D-4014 | 6 | 9.9% (−1.4%) | independent |
| 60° delta-wing drag, free flight | NACA TN 3650 [@ulmann1956] | 20 | 19.8% (−7.5%) | independent |
| Base drag, turbulent | NACA TN 3393 [@chapman1955] | 4 | 16.4% (+3.5%) | independent |
| Basic Finner zero-yaw drag, M 1.08–4.30 | ADA636861 [@dupuis1997] | 8 | 5.7% (−1.9%) | constant fitted |
| Basic Finner $C_{N\alpha}$ at the range yaw | ADA636861 [@dupuis1997] | 8 | 3.6% (−2.4%) | independent |
| Arcas $C_{N\alpha}$, M 1.8–4.63 | NASA TN D-4014 | 5 | 5.0% (+4.9%) | independent |
| Basic Finner pitch damping | ADA636861 [@dupuis1997] | 47 | 20.1% (−12.7%) | independent |
| Hypersonic cone drag, M 6.5–17.2 | DTIC AD0487365 [@grabow1965] | 11 | 14.7% (−5.3%) | independent |

The gas-dynamics relations match NACA 1135 tabular values to better than 0.1%.
Nose foredrag is reported as an absolute error in drag coefficient because the
low-drag power-law and Haack shapes have small absolute values. The Basic Finner
drag row is shown for completeness but is not independent evidence: its
finned-base constant was sized on it. The free-flight range data
[@dupuis1997] are a stringent test because they include manufacturing variation
and base-flow unsteadiness absent from wind-tunnel pressure data.

# Scope of Validation

Integrated flight prediction is checked against recorded apogees. On 24
high-power rocket flights selected by the RASAero II author (barometric, GPS,
optical-track and accelerometer records, up to Mach 3.6), the mean absolute
apogee error is **5.92%**, against **5.55%** for RASAero II on the same flights;
83.3% of flights are within 10% and 54.2% within 5%. Each flight is flown in the
launch-site atmosphere its rocket file defines, and barometric records are
compared as the reading of a standard-atmosphere altimeter. No model constant is
fitted to these flights: base-drag and friction constants that earlier versions
sized on them were refitted inside leave-one-out cross-validation, gave no better
out-of-sample error (5.77%, or 6.14% leaving out whole builder groups) and are
switched off. On RASAero II's own published apogee-accuracy table, the 31 of its
36 flights that can be modelled from published rocket files give **6.61%**
against **6.06%** for RASAero II's published predictions. The two-stage MESOS
flight to 293,000 ft (Mach 4.2) is predicted within 3.2%.

The residual error is not hidden by compensating terms. Propagating the measured
biases of the drag components through each flight's apogee sensitivity predicts
an apogee bias near +0.5%; the subsonic and transonic flights are unbiased
(−0.3%), but the supersonic flights fly high (+7.8%, or +5.2% without one flight
on an experimental motor), a deficit of supersonic drag or delivered impulse that
the component data do not isolate and that the documentation states openly.

*Component* benchmarks extend higher in Mach than the flight set: the cone-drag
check reaches **Mach 17.2** (Table 3). Historical sounding-rocket flights
reconstructed from NASA and NACA reports are a further, harder test, because
their thrust curves and geometry must themselves be reconstructed: the 12 scored
solid-motor flights (Nike-Apache, Nike-Deacon, Nike-Cajun) average 7.1% apogee
error, while a 7-flight set with less complete documentation averages 16.8%.
These sounding-rocket results are reported as supporting evidence, not as a
validation headline.

# Limitations

Documented limitations include: the transonic band (M 0.8–1.3), the most
challenging regime for all comparable tools and the disclosed weakness here;
elevated percentage errors for the low-drag power-law and Haack noses, where small
absolute values amplify percentage error (the mean absolute error of 0.024 is the
meaningful metric); transonic pitch damping, which is high near M 1.05–1.3
against the Basic Finner range data, affecting predicted coning but not apogee;
and hypersonic coast drag, which falls 15–32% short of reconstructed Nike-Apache
coast data at M 6–8. Real-gas dissociation chemistry above roughly Mach 7 is not
modeled. A few drag constants were sized against flight-corpus residuals; each is
listed, with its effect on the benchmark, in `SUPERSONIC_MODELING.md`.

# Research impact statement

OpenRocket Plus is the simulation engine behind the openly released Rocket
Flight Database [@rfd_zenodo]. By extending the widely
adopted OpenRocket simulator into the supersonic regime, it makes reproducible,
inspectable supersonic trajectory analysis — previously available to this user
community only through the closed-source RASAero II — accessible to high-power
rocketry, university, and research users, and provides an open, auditable baseline
for future open-source aerodynamic development.

# Acknowledgements

The author thanks Earl H. Dowell (William Holland Professor of Mechanical
Engineering & Materials Science, Duke University) for guidance and discussions,
and the OpenRocket development community for the original open-source codebase
on which this work builds.

# AI usage disclosure

Generative AI assistants (Anthropic Claude) were used for language editing,
formatting, and code review only; all aerodynamic models, equations, validation
comparisons, numerical results, and citation verifications were authored and
independently verified by the human author against primary references. No AI
authorship is claimed.

# References
