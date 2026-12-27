# Hotplate facing: what needs it, and what a knob detection would take (Part F, read-only)

Written for: David, to decide whether facing is worth building. Nothing was changed.

## Short answer
- **Nothing in a seed 1 run needs the hotplate's facing today.** Every scene puts the hotplate unrotated, and the place target is the plate's centre, so the beaker's destination does not depend on which way the hotplate faces.
- **What does read an orientation** is the rotated box that stands for the hotplate in the readers. With facing unknown (branch) they get no orientation and use an unrotated box. That is exact only when the hotplate is unrotated, or rotated by a multiple of 90 degrees (the shape is a square).
- **The model has no knob.** `models/objects/hotplate.xml` is two square boxes (a 180 x 180 x 60 mm base, a 150 x 150 x 8 mm orange plate) with a hidden site. Its outline repeats every 90 degrees; nothing in the picture says which way it "faces". A knob detection would first need a visible, asymmetric feature added to the model.

## Who reads a hotplate orientation (file:line)
| reader | what it does with the orientation | with facing unknown |
|---|---|---|
| safety filter world (`src/safety_filter/world.py:147-154`, `catalog_object`, `src/world_model.py:382-389` `_catalog_geometry`) | rotates the 0.18 x 0.18 x 0.068 box of the hotplate | unrotated box |
| the full check's scratch state (`src/full_check.py:391-414` `_place_hotplate`) | puts the hotplate body where the entry says, with the entry's `quat` (identity when none) | identity |
| the perception stand-in's "is this point on the plate" test (`src/perception/source.py:76-81`, half side of the catalogue box, no rotation) | decides whether a beaker sighting stands on the plate or on the bench | already axis-aligned (an unrotated square), also when the entry has a `quat` |
| the oracle check (`src/oracle.py:243`) | uses the true hotplate frame: scoring only, unaffected | unaffected |
| stance search (oracle, truth) and the offline world-model stance parts of design plan section 17 | positions only (no `quat` read) | unaffected |
| exploration | not built; any exploration that plans around the hotplate's footprint (a clearance or an occupancy map) would read the same rotated box | needs the same box |

## How wrong is an unrotated box when the hotplate is turned?
A square of half side 0.09 m turned by an angle t has a half extent of 0.09 (|cos t| + |sin t|) along the axes: 0.09 at 0 and 90 degrees, 0.100 at 5 degrees (+10 mm), 0.110 at 15 degrees (+20 mm), 0.127 at 45 degrees (+37 mm, at the corners). The filter keeps 10 mm plus 20 mm from the box for the arm links, so a hotplate turned by 15 degrees or more would let a link approach within the stop line. The held beaker is not affected (zero margin, and the plate centre is the target). A place needs the centre of the beaker within 40 mm of the plate's centre to rest fully on it: not a facing issue.

## What a knob detection in the camera stand-in would take
1. **A model change:** add an asymmetric visible feature (a knob geom or a mark) to `models/objects/hotplate.xml`. This changes the compiled model, so `scene_builder_same_test` needs a new reference again (as in M1062), every saved model fingerprint changes, and the hotplate's mass and inertia need a decision.
2. **A label for it:** the camera stand-in maps each geom to an instance label (`src/perception/camera_frames.py:131-138`); the knob needs its own label, its own entry in `PERCEPTION_CFG` known kinds and per-kind noise values (a number David must choose: offset and wobble pixels; the hotplate's own are 3 and 2 px).
3. **A locator for it:** the knob's box is located the same way as other kinds (on the plane at its catalogue height); its height and size go in the catalogue.
4. **A facing estimate and its fusion:** the direction from the hotplate's centre to the knob's position gives an angle, with an sd that follows from the two position sds and their distance (the knob sits about 7 cm from the centre, so a 10 mm position sd is already about 8 degrees); a new fusion state for an angle (the current fusion is positions only).
5. **World entry and readers:** write `quat` and a facing sd in the entry; the the readers above already accept a `quat`.
6. **Tests and baselines:** new tests (the angle's coverage as for positions), the perception baselines move (a new label in every frame), the hotplate-from-camera branch's tests change.
Rough size: a model edit, about three source files (stand-in, source, fusion), a config block and four or five tests; it also adds one more thing that can be hidden by the arm. I did not measure it; this is a reading of the code.

## What if the facing stays unknown
Reasonable default today: unrotated, as the branch does. A decision is needed only if a hotplate may stand turned by more than about 5 degrees in a run.

## Decisions for David
1. Is a turned hotplate in scope? If yes, which way: knob (model change), or a catalogue rule that the hotplate is always square to the bench edge.
2. If a knob: the visual feature's place and size, and the noise numbers for it.
