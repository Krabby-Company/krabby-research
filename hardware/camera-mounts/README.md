# Depth-camera mounts

Printed mounts for the three SEN0581 depth cameras (a rebadged Sipeed MaixSense-A010): one on each side and one on the rear end; and one for the ZED 2i on the outside of the front wall ([its own section](#zed-2i-mount) below). They screw to the plywood with the same #8 countersunk wood screws as the [Uno v0.3 board housings](../Uno-v0.3/housing/README.md).

![side mount](previews/side_right.png)

## Files

| File | What it is |
|---|---|
| `camera_mounts.scad` | The parametric model. The camera measurements, the angles and the screw ears are set at the top of the file. |
| `side_left.stl`, `side_right.stl`, `rear.stl` | Print-ready parts, already placed for printing, with a solid seat. |
| `rear_window.stl` | The rear mount with a window under the camera's screen. The side mounts have no such version: their screens face the belly. |
| `zed_wide.stl` | The ZED 2i mount with long ears, print-ready. The easier one to fit. |
| `zed.stl` | The ZED 2i mount with short ears, print-ready. Needs a very short angled driver. |
| `previews/` | Renders. The grey box is the camera; the dark box is the space kept clear for the USB-C plug. |

"Left" and "right" are as seen from behind the robot, looking toward the ZED end.

## What it does

**Angles.** Each mount holds its camera at a fixed angle, matching the rig the s81 depth student was trained on (`M_ZED_S2_E1`, [record](../../parkour/parkour_tasks/parkour_tasks/crab_hex_omni_task/experiments/2026-10-27_s81_student/RECORD.md)):
- **Sides:** 60° below horizontal, turned 20° toward the ZED end.
- **Rear:** 60° below horizontal, straight back.

These are at the edge of the ranges the 2026-10-26 placement study recommended (sides 50–60° down, 10–20° toe; rear 60–70° down). They match the trained student exactly, which matters more. To change an angle, edit `pitch_side`, `toe_side` or `pitch_rear` and reprint.

**Where they go.** Positions are for the studied lens spots, on the 48 × 28 × 12.75 in robot. "Front" is the FL/FR end, where the ZED is.

| Mount | Surface | Midpoint between its two screws |
|---|---|---|
| Side | The flat underside of the belly, screwed upward | 60 mm (2 3/8 in) in from the side wall, and 146 mm (5 3/4 in) behind the middle leg's pivot, which is halfway to the rear leg's. The two screws run front to back. |
| Rear | The back wall | On the centre line, 38 mm (1 1/2 in) above the bottom of the belly. **Not lower:** the mount hangs 24 mm below its screws, and below the belly it would hit the stand table. |

- Two ears, one each end, take #8 countersunk wood screws. The ears are 5 mm thick with a 4.6 mm hole and a 9.4 mm 90° countersink, as on the housings. The screws are 68 mm apart on the sides.
- **On the sides, use screws no longer than 3/4 in.** They go into the face of the 18.5 mm plywood, and a 1 in screw would come out inside the robot. The same goes for the rear if the back wall is a plywood sheet.
- **Left and right are mirror images.** Fitted correctly, the USB end points to the back of the robot.

**Holding the camera.**
- The camera lies screen side down on the tilted seat, with its lens facing out.
- Two rails along its long sides, with 0.3 mm clearance each side, locate it.
- Two M2 screws go through the camera's own ear holes into M2 heat-set inserts in the seat. The holes are 17.3 mm apart and 37.8 mm from the frame's USB end. The camera's holes are 3.0 mm, so an M2 screw has about 1 mm of play; the rails locate the camera, and the screws only clamp it.
- 30 mm past the USB end is kept clear for a straight USB-C plug and its cable.
- **Screen window (`rear_window.stl` only):** a 16 × 26.5 mm window under the LCD opens straight up through the wedge, so you can read the screen from above the mount. You look at it about 30° off its face. The frame's bezel round the window still rests on the seat.

![screen window](previews/rear_window.png)

**Rear protection.** The rear mount's rails rise 5 mm past the lens face, so if the robot lands on its rear end the lips touch first. The upper lip leans out 20° above the camera, so it prints without support. Both lips stay well outside the camera's 70° × 60° field of view: for a lens on the centre line, they block nothing within 60° of its axis.

**Size:** the side mount and camera hang 32 mm below the belly, with the lens 25 mm below it. The rear mount and camera reach 45 mm out from the back wall.

## ZED 2i mount

| Long ears (`zed_wide.stl`) | Short ears (`zed.stl`) |
|---|---|
| ![ZED mount with long ears](previews/zed_wide.png) | ![ZED mount with short ears](previews/zed.png) |

The seat, angle and lens position are the same on both. They differ only in where the wood screws go, and so in the order they are fitted.

- **Angle:** 55° below horizontal, straight ahead, matching the trained front pose (`omni_student_spec.py`). To change it, edit `pitch_zed`, then recheck the hex-key access and overhangs.
- **Where:** on the outside of the front wall, on the centre line, with the screw line about 30 mm below the wall's top edge. **Not lower with a straight USB plug:** the plug crosses the wall's face about 34 mm above the screw line and has to clear the top edge.
- **Ears:** two, for the same #8 countersunk wood screws, 3/4 in at most in the 18.5 mm wall. The ear holes are 196 mm apart on the long version, past the ends of the ZED, and 74 mm apart on the short one, behind it.
- **Seat:** the ZED sits right way up on the flat pad in the middle of its underside. The case itself tapers, but the pad is square to the lens face.
- **Screws:** they come up through the seat into the ZED's own threads: two M3, 18 mm each side of the centre, and the 1/4"-20 in the centre. The two M3 stop the ZED twisting and are enough by themselves; the 1/4"-20 is an extra.
- **Access:** the screw heads are on the mount's underside and face down and back, toward the wall. Once the mount is on the wall there is about 11 mm of room to start an M3 × 12 and 16 mm when it is tight, measured from the end of the driver's tip to the back of its head.
- **Cable:** the USB-C socket is in the middle of the ZED's back. A straight plug points up and back over the top of the wall.
- **Lens position:** the centre of the lens face is 41 mm out from the wall and 10 mm below the screw line. With the ZED, the assembly reaches 54 mm out and 19 mm below the screw line.
- **Protection:** none. The ZED is the furthest thing forward at this spot.

| Qty | Part |
|---|---|
| 2 | M3 × 12 socket head screws. They go 5.3 mm into the ZED (Stereolabs' maximum is 10 mm). |
| 1, optional | 1/4"-20 × 1/2" socket or button head screw. It goes 6.0 mm in; **the maximum is 7 mm, so nothing longer.** |
| 2 | #8 countersunk wood screws. |

**Fitting the long version:** screw the ZED to the mount on the bench, starting all the screws by hand before tightening any. Then screw the pair to the wall through the two ears.

**Fitting the short version:** put the two M3 screws into the mount from behind, since they can't go in later. Screw the mount to the wall, hold the ZED on the seat, and tighten the M3 screws from below with the angled driver. Leave out the 1/4"-20.

Dimensions are from the [Stereolabs drawing](https://docs.clearpathrobotics.com/assets/files/clearpath_robotics_025844-TDS2-96addff01db2164f0d28616ed9ac2c58.pdf). Calipers (2026-12-28) agree: 175 mm long, 30 mm high, 37 mm deep (43 mm with the USB boss), and 13 mm from the lens face to the near edge of the 1/4" hole (12.4 mm by the drawing).

## Printing

- **Material:** PETG, for the same reasons as the housings: the robot works outdoors and PLA creeps.
- **Orientation:** as exported, with the back (the face that sits on the plywood) on the bed. Nothing needs supports.
  - Apart from the window bridge below, the steepest overhangs are 2 mm rail faces.
  - The rear mount's lower-lip underside is filled in down to the bed.
  - On `rear_window.stl`, the top of the screen window is a flat bridge about 27 mm long, a little longer than the housings' 20 mm window bridges. If it sags, only the inside of the window looks rough; the seat isn't affected.
  - On the ZED mount, only the small ledges the screw heads bear on are steep, up to 3 mm wide.
  - The rest of the wedge slopes at 45° or less.
- **Settings:** the housings' Snapmaker J1 profile works: "0.20 Standard" and "Snapmaker PETG @J1", 0.2 mm layers, 5 wall loops so the ears print almost solid.

## Hardware per SEN0581 (×3)

| Qty | Part |
|---|---|
| 2 | M2 heat-set inserts for a 3.2 mm hole, up to 4.5 mm long. |
| 2 | M2 × 6 screws, camera to the inserts. Not M2 × 8: the holes are 4.5 mm deep, so it would probably bottom out. No washers: a standard 5 mm one would hit the camera's body. |
| 2 | #8 countersunk wood screws, 3/4 in at most. |

## Assembly (SEN0581)

1. Heat-set the two inserts in the seat.
2. Screw the mount to the plywood. Do this before fitting the camera: on the side mounts the plug end of the camera sits over one ear.
3. Lay the camera in the seat, screen side down and lens out, with its ear holes over the two inserts. That sets which way the USB end points.
4. Screw it down with the two M2 screws, then plug in the cable.

## Regenerating

```bash
openscad -D 'part="side_left"'  -o side_left.stl  camera_mounts.scad
openscad -D 'part="side_right"' -o side_right.stl camera_mounts.scad
openscad -D 'part="rear"'       -o rear.stl       camera_mounts.scad
openscad -D 'part="zed"'        -o zed.stl        camera_mounts.scad
openscad -D 'part="zed_wide"'   -o zed_wide.stl   camera_mounts.scad
```

For the windowed rear version, add `-D window=true` and save as `rear_window.stl`.

Each export echoes a `REPORT` line with where the lens or seat ends up and how far the camera reaches. Add `-D show_camera=true` with a `.png` output to render a preview with the camera in place.

## SEN0581 measurements used (2026-12-17, calipers)

| Reading | Value |
|---|---|
| Camera body length, without the ears | 35.8 mm |
| Width | 23.2 mm |
| Thickness, screen face to lens face | 10.7 mm |
| Overall length including the ears | 40.7 mm |
| Ear holes | Ø3.0 mm, 17.3 mm apart, centres 37.8 mm from the USB end |
| Plywood thickness | 18.5 mm |

## Open points (check on the first print)

- **The rear screen window is sized from the photo,** not measured, to about ±0.5 mm: the LCD glass 2.1–29.2 mm from the USB end and 16.4 mm wide. If the window cuts off the screen or the bezel overhangs it, change `screen_u` and `screen_w`.
- **The plug envelope (30 × 13 × 8 mm) is a guess.** A right-angle USB-C plug would avoid the issue altogether.
- **Fit on the robot is not checked.** The underside and the back wall are flat plywood at these spots (checked by eye, 2026-12-28).
- **The camera pose in the sim is the lens point,** and the lens's exact spot on the camera is not modelled. The mounts put the camera within a few millimetres of the study's spots. Measure the real lens positions and angles on the robot before training on them.
- **The ZED mount is not checked on the robot either.** Check that the front wall is flat and clear where it goes. The sim puts the ZED lens at (0.37, 0, 0.10) m in the body frame, so measure where it really ends up.
- **The ZED sits higher and further forward than chosen.** With the screw line 30 mm below the top of a wall flush with the body's front and top, the lens is about 397 mm ahead of the body's centre and 122 mm above it, against the chosen 370 and 100 mm. A right-angle USB plug might allow it to go lower.
