# Cardboard linkage test: KinematiK's camber prediction against a linkage built by hand

Registered 2026-12-09, before anything was cut. The predictions and limits are in
`fsae_suspension/benchmarks/physical_linkage/predictions.json`, written by
`fsae_suspension/scripts/physical_linkage_benchmark.py` and pushed before any measurement. A miss is published as a
miss.

**What it tests, and what it doesn't.** That KinematiK's kinematics solver predicts the camber change of a
physical double wishbone from its pivot positions. The linkage is planar and rigid-ish, with no loads, compliance,
steering or 3-D pickup axes. A pass says the solver turns geometry into camber correctly. It says nothing about a
real car.

## Build

Front view of a right-hand corner, in mm from the base sheet's bottom-left corner (y to the right, z up).

| Point | y | z |
|---|---|---|
| Upper inner pivot (on the base) | 250 | 360 |
| Lower inner pivot (on the base) | 100 | 60 |
| Control upper inner pivot (on the base) | 70 | 280 |
| Upper ball joint (static) | 430 | 300 |
| Lower ball joint (static) | 460 | 80 |

- **Base.** Cardboard, 500 × 420 mm, cut from a factory corner of the box so the corners are square. Its right
  edge is the reference for every reading.
- **Strips** (about 30 mm wide, holes 15 mm from the ends): upper arm 189.7 mm between holes, lower arm 360.6 mm,
  control upper arm 360.6 mm (a copy of the lower arm), upright 222.0 mm.
- **Joints.** One paper fastener per pivot, holes punched with a pen tip. Stack: base, lower arm, upright, upper
  arm.
- **Height marks.** Short horizontal lines across y = 440-475 at z = 30, 40, ... 130 mm: the lower ball joint's
  height from −50 to +50 mm travel.

The control build swaps the upper arm for the control arm on the control pivot. With the two arms parallel and
equal, the upright cannot rotate, so the prediction is 0° everywhere. A control that reads well off zero means
the build or the reading is wrong, not the solver.

## Measurement

The base lies flat on a table. For each height mark, place the centre of the lower ball joint's fastener on the
line and read two distances: the centre of each ball-joint fastener to the base's right edge, square to the edge,
to 0.5 mm. Measure the upright's hole spacing once. Two sweeps per build, bottom to top and top to bottom.

`measured.csv`: `build, travel_mm, sweep, upright_mm, ubj_to_edge_mm, lbj_to_edge_mm` (template in the same
folder). Camber change is the change in the upright's lean from the static (0 mm) reading, averaged over the two
sweeps. Top moving inboard is negative camber.

`python fsae_suspension/scripts/physical_linkage_benchmark.py score --measured <csv>`

## Prediction and acceptance (fixed now)

| Travel (mm) | −50 | −40 | −30 | −20 | −10 | 0 | +10 | +20 | +30 | +40 | +50 |
|---|---|---|---|---|---|---|---|---|---|---|---|
| Design camber change (°) | −7.68 | −5.59 | −3.87 | −2.40 | −1.13 | 0 | +1.00 | +1.90 | +2.72 | +3.45 | +4.11 |
| Limit (± °) | 0.8 | 0.7 | 0.6 | 0.6 | 0.5 | 0.5 | 0.5 | 0.6 | 0.6 | 0.6 | 0.6 |
| Control (°) | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| Limit (± °) | 0.6 | 0.6 | 0.5 | 0.5 | 0.5 | 0.5 | 0.5 | 0.5 | 0.5 | 0.6 | 0.6 |

Each limit is 0.5° for the reading (ruler, setting the height, play in the fasteners) plus the 95th percentile of
the change from building every hole within ±1 mm (300 random builds). Every point of both builds has to be inside
its limit.
