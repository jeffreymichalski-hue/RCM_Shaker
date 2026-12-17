Robot Stand Equipment Shelf - CAD files for the fabricated parts
Revision C, December 9, 2026. Same numbers as drawing package RSES-DP-001 Rev C. Units: millimeters.

step/            STEP AP214 solids for Onshape / CAM, with the round holes and countersinks
step_no_holes/   The same solids without the drilled holes. Use these if a STEP in step/ fails to import, and add the holes in CAD
stl/             Binary STL meshes for 3D printing, with the holes

Part                         Size                    Holes modeled
top_plate                    300 x 300 x 12.75       4 x dia 4.2 x 14 deep in the notch floors (tap M5 x 0.8); 1 x dia 4.2 x 10 deep blind from the top (tap M5 x 0.8, thumb screw); 16 x dia 3.5 through (tie holes)
bottom_plate                 280 x 280 x 12.75       4 x dia 4.2 x 14 deep in the notch floors (tap M5 x 0.8); 4 x dia 11 through, countersunk 90 degrees to dia 20 on the top face (M8 mounting, pattern 244 x 119, back row 15 from the back edge)
side_post (make 4)           12.75 x 25 x 245        2 x dia 6.5 through, countersunk 90 degrees to dia 12 on the outside face; 3 x 45 degree chamfer on the two plate-side long edges
thor_hold_down_bridge        154.4 x 25 x 66.88      1 x dia 6.5 through the foot

Changes in revision C
- Every inside corner of a pocket, recess, notch, slot and groove has a 2.4 radius, as a 3/16 inch end mill leaves it.
- Tie slots replaced by drilled 3.5 holes; underside grooves are 5 wide with round ends.
- Anker recesses moved to 30 apart and 3 further back, to leave a 6.5 land for the tie holes.
- Bottom plate is 20 deeper at the back and carries the four M8 mounting holes.
- Post holes and countersinks oversize; posts chamfered so they seat past the notch radii.

assembly/        Whole-shelf assembly for Onshape
  shelf_assembly.step        Product structure: 10 part definitions, 16 placed instances (the four posts are one part used four times)
  shelf_assembly_flat.step   The same 16 bodies in one part studio, already in position. Use this if the first file does not import as an assembly
  Contents: top plate, bottom plate, 4 side posts, hold-down bridge, and plain envelope blocks for the two BK 9104 supplies, three Anker hubs,
  the MOKiN hub, the Thor, the stand's vertical plate and the stand's mounting plate. No screws, cables or tie wraps.
  Assembly origin: at the level of the bottom plate's underside, at the bottom plate's left edge and the TOP plate's front edge. The bottom plate starts at y = 20. x across, y front to back, z up.
  To use NVIDIA's Thor model (Jetson_Thor_DevKit_V01.stp) in place of the envelope block: rotate it 90 degrees about z so its +x (connector end)
  points to the shelf's +y (back), then move its origin to x 239.30, y 133.54, z 264.06. Its long rubber feet then sit on the pocket floor.

Coordinates: x across from the part's left edge, y from the front edge, z up from the underside.
The bridge is modeled as bent, with z = 0 at the top face of the top plate.

Not modeled
- Threads: tapped holes are plain tap-drill holes.
- Bend radii on the bridge: bends are sharp, so this is not a flat pattern.
- Edge breaks and print clearances: all sizes are nominal. For a printed fit, open the Thor pocket and hub recesses by 0.3.

Not confirmed
- The 15 from the back row of mounting holes to the back edge is scaled from a photo, not measured.

Checks run on these files
- Every STL is closed (no open or doubled edges) and its volume matches the computed part volume within 0.003 percent.
- Every STEP shell passes an edge-pairing check.
- The STEP files, including the two assembly files, have NOT been opened in Onshape or any CAD program. No CAD kernel was available to test the import.

VectorNav VN-100 mount (added December 9, 2026)
- step/vectornav_mount.step is the Onshape export as received, unchanged. In that file the part is tilted 15 degrees about Y and its units are meters.
- stl/vectornav_mount.stl was built from the dimensions read out of that STEP file: 69.82 x 53.14 x 10, R10 corners, R1 outside edges,
  two 4.0 holes, two 7.3 holes, one counterbore 10.3 x 6.5. It is in millimeters, flat, with the back face on z = 0 and the VN-100 face up.
  The mesh is closed; its volume is 34,779 cubic millimeters. For an exact mesh of the original surfaces, export the STL from Onshape.
- The two 4.0 holes take M2.5 x 0.45 heat-set inserts (McMaster-Carr 94459A768), set flush with the VN-100 face; the VN-100 fastens with
  two M2.5 screws. Print the holes at 4.0. The STEP and STL files are unchanged.
- There is no "no holes" version of this part and it is not in the assembly files.

Changed December 11, 2026 (package v0.12): the side post is 245 long (was 208). side_post, both assembly files and the plates were regenerated from the same
numbers as the drawings. Build 1 was made with three posts 24 wide and one 20 wide; the CAD shows the standard 25 wide post.

Changed December 11, 2026 (package v0.13): top plate 300 x 300 with a back notch 155 x 20 (x 82.5 to 237.5 of the plate, at its back edge); bottom plate 280 x 280 with its
notches, tapped holes and M8 holes 20 nearer its front edge. Back edges flush in the assembly; the top plate overhangs 20 at the front and on the left.
All plate, post and assembly files were regenerated. The power supply envelopes sit with their front faces flush with the bottom plate's front edge.

Changed December 11, 2026 (package v0.14): the top plate's back notch is 199.5 x 20 (x 38 to 237.5 of the plate, at its back edge), so it
also lies behind all three Anker hubs. (v0.15) In the assembly files each BK 9104 block stands 10 above the surface below it, for its feet (stack 200, 19.5 below the top plate).
The feet themselves are not modeled in the STEP files.

(v0.16, December 13, 2026) Side post: the two screw holes are modeled as plain 5.5 through holes. The 11.11 x 5 deep counterbore on the
outside face (for the M5 x 16 button-head screws) is on the drawings and is NOT in side_post.step or side_post.stl. Add it before using
the CAD to make the part.
