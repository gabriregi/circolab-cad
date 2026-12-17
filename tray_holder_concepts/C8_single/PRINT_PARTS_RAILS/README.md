# Single-tray holder on the machine rails: print and assembly guide

Pictures: `ON_RAILS.png` and `ON_RAILS_END_VIEW.png` (in the machine), `EXPLODED_VIEW.png`
(where each part goes), `PART_SHEET.png` (shape and size). Files to print: `STL\`.

## How it works
- The two side runners sit on the rail rollers, so the holder rolls from chamber to chamber.
- The tray seat is 5.5 mm below the roller tops, so the tray tabs pass under the wall slot. Its tips hang below, where the sprays and tanks reach them.
- The tray sits centred: 2 pegs at one end, 1 peg on each long side (0.3 mm play per side).
  Two angled hooks push its far end, one towards each side, so they centre it.
- A rubber band, stretched from the hooked tooth at the end of the plate down to the lever peg, keeps the hooks closed. **Press the lever down** to open them,
  then lift the tray out. Do this at the loading shelf, not inside a chamber.

## The parts
| # | Part | Qty | What it does | How to print |
|---|------|-----|--------------|--------------|
| 1 | Base plate | 1 | Holds the tray. 4 pegs locate it, the window lets the tips through. The end tooth holds the rubber band. | Flat, pegs up, 4 walls, **supports on** (recess underneath). |
| 2 | Side runner | 2 | Rolls on the rails. | Flat. 100% infill. |
| 3 | Shaft block | 2 | Holds the shaft under the plate. | Hole vertical. 100% infill. |
| 4 | Jaw A | 1 | Angled hook, pushes lengthwise and towards the middle. | On its side. 100% infill. |
| 5 | Jaw B | 1 | Mirror image of jaw A. Do not swap them. | On its side. 100% infill. |
| 6 | Release lever | 1 | Press down to open. | Flat, peg up. 100% infill. |
| 7 | Shaft | 1 | Axle. **Better: 8 mm metal rod**, 91 mm, with 3 holes 3 mm x 4 mm deep. | Flat side down. |
| 8 | Pin 7 mm | 7 | 3 in the shaft, 4 fix the runners. **Better: cut from a 3 mm nail.** | Upright. |
| 9 | Shaft collar | 2 | Stop the shaft sliding out. | Flat. Press fit. |
| 10 | Tray frame | 1 | Dummy tray. Skip if you have the real one. | Open side up. |
| 12 | Rubber band | 1 | Closes the hooks. **Not printed.** | Small band or O-ring. |
| 11 | Tip | 96 | Dummy tips. Skip if you have real ones. | Wide end on the bed. |

Also needed: super glue and 1 small rubber band. PLA or PETG, 0.2 mm layers, 30% infill unless
stated. The plate needs a bed of at least 110 x 178 mm. The tooth prints without supports.

## Assembly (plate upside down)
1. Glue one shaft block into its pocket.
2. From underneath, push each jaw through its slot, hook first. Check A and B in the exploded view.
3. Hold the lever between the jaws, and put the second block in its pocket (no glue yet).
4. Slide the shaft through block, jaw, lever, jaw, block. Check it turns, then glue the second block.
5. Press a collar on each end.
6. Push in the 3 shaft pins (through the slots in the jaws, and the lever's hole). A drop of glue
   on the pin tips only, **none on the jaws**: they must stay loose on the shaft.
7. Hook one end of the band over the tooth (behind its small lip) and loop the other end over
   the lever peg, between the lever and the round cap.
8. Turn it over. Push 4 pins through the runners into the plate and glue them.
   **The total width across the runners must be 125 mm.**

## Numbers it was designed to (from your machine model, `circolab_cad.py`)
| Item | Value |
|---|---|
| Width across runners / space between rail lips | 125 / 127 mm |
| Body width under the runners / between the rails | 110 / about 112 mm |
| Highest point above the rollers, tray tabs / wall slot | 19.5 / 20.5 mm (fits, 1 mm margin) |
| Holder length along the line | about 187 mm |

## Check these before printing
1. **Measure the real rails** if they exist: width between the lips, and height of the wall slot.
   The height margin is 1 mm in the model.
2. **Tray size now comes from caliper photos (Downloads\swagg, 2026-12-15), each value rounded UP to 5 mm.**
   Caliper reading -> value used: flange about 122 x 89 -> 125 x 90; lower wall 120 x 85 (not measured directly,
   flange minus about 5); body height about 15 -> 15 (top of the flange); grip tab about 25 wide, top about 25;
   side notch 30; flange thickness kept at 2.5 (rounding it to 5 would double it); cell pitch 9 mm (standard).
   Edit them at the top of `..\single_spec.py`, then run `python rails_parts.py`.
3. Print one shaft block and one collar first and try them on your shaft.

## What has and has not been checked
Checked in CAD, closed and open: no part overlaps, no contact with the rails, rollers, drying-lift
frame or tank space, and the tray can be dropped in when open. **Not tested physically**: rolling,
rubber band strength, printed fits and glue strength.
