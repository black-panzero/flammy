# Feetech STS3215 serial bus servo

One servo model for every robot that uses this part: `sts3215.py` (FreeCAD solids, dimensions and the two
electrical variants). Rover 6 uses six (2 hips, 4 steering corners), the Crab eighteen (6 legs x 3 joints).

The servo has **no mounting ears**. It is held by 2 mm self-tapping screws driven into eight blind holes in its
case: four on the output face and four on the opposite (idler) face. On the idler face, on the output axis, there
is a 6 mm boss. A second, free-turning "rear horn" fits on that boss, so a fork can carry the servo on both sides.

## Sources

| id | what | link |
|---|---|---|
| F1 | Feetech product specification "STS3215, 7.4V 19KG.CM", edition A/0, 2020-04-10: electrical table, mechanical table, outline drawing | https://www.feetechrc.com/Data/feetechrc/upload/file/20200611/6372749961523760249976542.pdf |
| F1t | The same sheet, machine translated, hosted by a distributor (easier to read) | https://core-electronics.com.au/attachments/uploads/sts3215-smart-servo-datasheet-translated.pdf |
| F2 | Feetech product page "12V 30KG.CM magnetic encoding servo STS3215", model ST-3215-C018 | https://www.feetechrc.com/525603.html |
| W1 | Waveshare wiki "ST3215 Servo" (the same servo, sold by a distributor): specification list | https://www.waveshare.com/wiki/ST3215_Servo |
| W2 | Waveshare 2D drawing of the case (PDF + DXF), with the mounting hole positions | https://files.waveshare.com/upload/0/08/ST3215-2D.zip |
| W3 | Waveshare 3D model of the case (STEP), measured in FreeCAD | https://files.waveshare.com/upload/5/59/ST3215-3D.zip |

F1 and F2 are the manufacturer (primary). W1 to W3 are a distributor's documents for the same case: they agree
with Feetech's drawing on every dimension Feetech gives, and they add the hole positions that Feetech's drawing
shows but does not dimension. The files were read on 2026-11-13; none of them is stored in this repository.

## Dimensions used (mm)

Frame of `sts3215.py`: origin on the output axis in the plane of the case face around the output shaft, +z out of
the shaft, the case runs towards -x.

| dimension | value | source | status |
|---|---|---|---|
| case length x width | 45.23 x 24.73 | F1 drawing (table says 45.2 x 24.7; W2 says 45.22 x 24.72) | confirmed |
| overall case height (motor cover to board cover) | 35 | F1 drawing | confirmed |
| case height at the shaft end, face to face | 29 | F1 drawing, W2 | confirmed |
| height over the screw rails | 32 | F1 drawing, W2 | confirmed |
| output axis to the near end of the case | 10.11 | W2; F1 gives 12.5 from the middle of the case, which is the same point (22.615 - 12.5) | confirmed |
| output axis to the far end | 35.12 | from the two rows above | confirmed |
| output spline | 25 teeth, 5.9 mm OD, 3.4 mm above the face | F1 | confirmed |
| output horn screw | M3 x 6 | F1 | confirmed |
| rear boss on the idler face, on the output axis | 6 mm diameter, 4.1 mm high | F1 drawing | confirmed |
| screw in the rear boss | PA3.0 x 5 self-tapping | F1 drawing | confirmed |
| total height over spline and rear boss | 36.5 | F1 drawing (29 + 3.4 + 4.1) | confirmed |
| mounting screws | 8 holes for PA2.0 (2 mm) self-tapping screws | F1 drawing ("8-PA2.0") | confirmed |
| mounting holes, output face | 4 holes: 8.30 and 29.00 behind the axis, 20.5 apart across the width | W2 (18.41 and 6.11 from the ends, 20.7 apart), W3 | distributor only |
| mounting holes, idler face | 4 holes: 8.30 and 32.75 behind the axis, 20.5 apart | W2 (18.41 from the shaft end, 24.45 apart), W3 | distributor only |
| mounting hole diameter in the case | 1.6 | W3 | distributor only |
| mounting hole depth | 4.0 modelled | W3 shows at least 2.8 | **unconfirmed** |
| screw rails proud of each face | 1.5 | (32 - 29) / 2, F1 | confirmed |
| motor cover proud of the output face | 2.6 | W3 | distributor only |
| board cover proud of the idler face | 3.4 | W3 (29 + 2.6 + 3.4 = 35, matches F1) | distributor only |
| horn disc diameter | 19.2 | W2 | distributor only |
| horn bolt circle | 4 holes on 14 mm | W2 | distributor only |
| horn bolt holes | 2.5 mm, read as M3 tapped | W3 | **unconfirmed** (thread not stated anywhere) |
| output horn outer face above the output face | 4.7 | W3 | distributor only |
| rear horn outer face beyond the idler face | 3.55 | W3 | distributor only |
| horn face to horn face | 37.25 | W2 | distributor only |
| connectors | two 5264 3-pin (GND, V, DATA), in a pocket on the idler face 11.65 to 17.25 behind the axis | F1 (type, pinout, position in the drawing), W3 (pocket size) | confirmed |
| room the two plugs and the cable bend need below the idler face | 10 mm | estimate | **unconfirmed** |
| mass | 55 +- 1 g | F1, F2 | confirmed (not stated whether with horns) |
| case material, gears | PA+GF case, metal gears, 1:345 | F1, F2 | confirmed |

Where sources disagree the manufacturer's figure is used: the case is 45.23 x 24.73 (Feetech drawing), not
45.22 x 24.72 (Waveshare), and the spline stands 3.4 mm (Feetech), not the 3.2 mm of the Waveshare model.

What the old models in this repository had wrong: two ears with screw holes that do not exist, the shaft 11 mm
from the end (it is 10.11), a flat 35 mm tall box (the case is 29 mm at the shaft end with rails and covers on
top), and no rear boss or rear horn.

## The two variants

Same case, same gear ratio (1:345), different motor winding. They are different products with different torque.

| | STS3215 7.4 V 19.5 kg cm | STS3215 12 V 30 kg cm (ST-3215-C018) |
|---|---|---|
| key in `VARIANTS` | `7.4V` | `12V` |
| source | F1 | F2 |
| rated voltage | 7.4 V | 12 V |
| input voltage range | 4 to 7.4 V | 4 to 14 V (W1 says 6 to 12.6 V) |
| stall torque | 19.5 kg cm = 1.91 N m at 7.4 V (16.5 kg cm at 6 V) | 30 kg cm = 2.94 N m at 12 V |
| no-load speed | 0.192 s / 60 deg = 52 rpm = 5.45 rad/s at 7.4 V | 0.222 s / 60 deg = 45 rpm = 4.72 rad/s at 12 V |
| stall current | 2.5 A at 7.4 V (2 A at 6 V) | 2.7 A at 12 V |
| no-load current | 150 mA | 180 mA (W1 says 200 mA) |
| rated torque | 5 kg cm | 10 kg cm |
| used by | Rover 6 (2S pack) | Crab (3S pack) |

Notes on the variants:

- Distributors sell the 7.4 V servo as "STS3215-C001". Feetech's own sheet (F1) only calls it "STS3215, 7.4V
  19KG.CM", so the C001 suffix is **unconfirmed** from a primary source.
- F2 lists the horn of the C018 as plastic; F1 does not state the horn material of the 7.4 V servo. The robots
  assume the metal horns (output + rear) that are sold with or for this servo. **Unconfirmed.**
- F1 gives 4 to 7.4 V as the input range of the 7.4 V servo and says its over-voltage protection trips above
  7.4 V by default (the limit is a register and can be changed). A 2S pack is 8.4 V when full. Rover 6 feeds its
  servos from the 2S pack, so on that robot the voltage limit has to be raised to about 8.5 V and the servo then
  runs above its listed range until the pack has dropped to 7.4 V. Whether that is acceptable is **not confirmed**
  by the manufacturer; see `robots/rover6/docs/WIRING.md`.
- The torque figures are stall torque at the rated voltage. At a lower pack voltage the torque is lower, roughly
  in proportion.

## How to mount it

- Output face up against a printed plate: four ST2.0 screws into the holes 8.3 and 29.0 mm behind the axis. The
  plate needs a 21 mm opening for the horn and a slot for the motor cover (13.5 mm wide, 2.6 mm high).
- Idler face against a printed plate: four ST2.0 screws into the holes 8.3 and 32.75 mm behind the axis. The plate
  needs a hole for the rear boss, a window for the board cover and for the two bus plugs with their cables.
- In a fork: one fork plate bolts to the output horn, the other to the rear horn (4 x M3 on a 14 mm circle
  each). The two horn faces are 37.25 mm apart.
- Screw length: printed wall thickness + about 3.5 mm into the case. The hole depth is unconfirmed, so try one
  screw by hand first and use a shorter one if it bottoms out.
- Nothing may be clamped onto the case sides hard enough to distort it; the side walls in the robots' mounts only
  locate the case (0.3 mm fit) and take the reaction torque.

## Using the model

```python
import sts3215 as STS                         # robots/parts/sts3215 on sys.path, under freecadcmd
pl = STS.place(point, out_dir, long_dir)      # horn face at `point`, shaft along out_dir, case towards long_dir
for name, shape, colour, mass_g, material in STS.parts(pl, horn=True, rear_horn=False):
    ...
STS.mount_holes("top")      # local (x, y, z) of the four hole mouths on the output face ("bottom": idler face)
STS.horn_holes()            # local positions of the horn's four bolt holes
STS.VARIANTS["7.4V"]["stall_nm"]              # the electrical data also imports without FreeCAD
```
