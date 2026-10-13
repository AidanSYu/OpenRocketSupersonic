# File compatibility with upstream OpenRocket

This fork reads and writes the standard OpenRocket `.ork` format. It adds a few optional
elements for features that upstream OpenRocket does not have. They are written **only when the
feature is used**, so a design that does not use them saves with exactly the elements upstream
OpenRocket writes, and opens in upstream OpenRocket without any warning.

| Element | Where | Written when | Upstream OpenRocket behaviour |
|---|---|---|---|
| `<crosssection>hexagonal</crosssection>` | fin sets | the fin set has a hexagonal (double-wedge) cross section | Unknown value: warns and uses a square cross section |
| `<leadingedgebevellength>` | fin sets | a leading-edge bevel length is set (RASAero import) | Unknown element: warns and ignores it |
| `<nozzleexitdiameter stage="N">` | simulation conditions | a nozzle exit diameter is set for stage N (RASAero import) | Ignored silently |
| `<forceturbulentbl>` | simulation conditions | the simulation forces a fully turbulent boundary layer (RASAero `Turbulence=True`) | Ignored silently |

Opening a file that uses these features in upstream OpenRocket therefore loses them: the fins
become square, the bevel is dropped, and the simulations use upstream's own nozzle and boundary
layer handling. Saving it again from upstream OpenRocket removes the elements for good.

## Other export formats

- **RockSim (`.rkt`)**: RockSim has no hexagonal fin cross section. Fins with one are exported
  as square, and the export reports a warning for each such fin set.
