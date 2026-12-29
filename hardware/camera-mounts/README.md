# Depth-camera mounts

Printed mounts for the three SEN0581 depth cameras (a rebadged Sipeed MaixSense-A010): one on each side and one on the rear end; and one for the ZED 2i on the top deck's front edge ([its own section](#zed-2i-mount) below). They screw to the plywood with the same #8 countersunk wood screws as the [Uno v0.3 board housings](../Uno-v0.3/housing/README.md).

![side mount](previews/side_right.png)

## Files

| File | What it is |
|---|---|
| `camera_mounts.scad` | The parametric model. The camera measurements, the angles and the screw ears are set at the top of the file. |
| `side_left.stl`, `side_right.stl`, `rear.stl` | Print-ready parts, already placed for printing, with a solid seat. |
| `rear_window.stl` | The rear mount with a window under the camera's screen. The side mounts have no such version: their screens face the belly. |
| `zed.stl` | The ZED 2i mount, print-ready. |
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
| Rear | The back wall | On the centre line, 38 mm (1 1/2 in) above the bottom of the belly. **Not lower:** the mount hangs 23 mm below its screws, and below the belly it would hit the stand table. |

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

![ZED mount](previews/zed.png)

- **Angle:** 55° below horizontal, straight ahead, matching the trained front pose (`omni_student_spec.py`). To change it, edit `pitch_zed`, then recheck the hex-key access and overhangs.
- **Where:** centred on the front edge of the top deck (18.5 mm plywood), with the same two ears and #8 countersunk wood screws. The ear holes are 74 mm apart.
- **Seat:** the ZED sits right way up on the flat pad in the middle of its underside. The case itself tapers, but the pad is square to the lens face.
- **Screws:** they come up through the seat into the ZED's own threads: two M3, 18 mm each side of the centre, and the 1/4"-20 in the centre. The two M3 stop the ZED twisting and are enough by themselves; the 1/4"-20 is an extra.
- **Access:** the screw heads are on the mount's underside and face down and back under the deck, so they need a hex key from below the deck's front edge.
- **Cable:** the USB-C socket is in the middle of the ZED's back. A straight plug points up and back over the deck, about 25 mm above its top where it crosses the edge.
- **Lens position:** the centre of the lens face is 41 mm out from the plywood edge and 10 mm below the middle of the plywood. With the ZED, the assembly reaches 54 mm out and 9 mm below the plywood.
- **Protection:** none. The ZED is the furthest thing forward at this spot.

| Qty | Part |
|---|---|
| 2 | M3 × 12 socket head screws. They go 5.3 mm into the ZED (Stereolabs' maximum is 10 mm). |
| 1, optional | 1/4"-20 × 1/2" socket or button head screw. It goes 6.0 mm in; **the maximum is 7 mm, so nothing longer.** |
| 2 | #8 countersunk wood screws. |

Fit it in this order: screw the mount to the plywood first (the ZED covers the ears), then hold the ZED on the seat and start all the screws by hand before tightening any.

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
| 2 | M2 × 6–8 screws, camera to the inserts. A small washer under each head helps, since the camera's holes are 3.0 mm. |
| 2 | #8 countersunk wood screws, 3/4 in at most. |

## Assembly (SEN0581)

1. Heat-set the two inserts in the seat.
2. Screw the mount to the plywood. Do this before fitting the camera: on the side mounts the plug end of the camera sits over one ear.
3. Lay the camera in the seat, screen side down and lens out, with the USB end toward the open end.
4. Screw it down with the two M2 screws, then plug in the cable.

## Regenerating

```bash
openscad -D 'part="side_left"'  -o side_left.stl  camera_mounts.scad
openscad -D 'part="side_right"' -o side_right.stl camera_mounts.scad
openscad -D 'part="rear"'       -o rear.stl       camera_mounts.scad
openscad -D 'part="zed"'        -o zed.stl        camera_mounts.scad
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
- **The ZED mount is not checked on the robot either.** Check that a hex key fits under the deck's front edge, and that nothing on the deck is in the way of the plug. The sim puts the ZED lens at (0.37, 0, 0.10) m in the body frame; whether this spot matches that depends on where the deck's edge is, so measure it.
- **The ZED sits higher than chosen on the very top edge.** With the deck edge flush with the body's front and top, the lens is about 397 mm ahead of the body's centre and 143 mm above it, against the chosen 370 and 100 mm.
