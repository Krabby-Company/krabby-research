// Krabby depth-camera mounts: two side mounts and one rear mount for the SEN0581 (Sipeed MaixSense-A010),
// and one front mount for the ZED 2i. The ZED mount has its own section below; this header's seat
// description is the SEN0581's.
//
// Each mount is a solid wedge screwed to 18.5 mm plywood with two #8 countersunk wood screws through ears, the
// same ears as the Uno v0.3 board housing (../Uno-v0.3/housing). A SEN0581 sits on the wedge's tilted seat,
// screen side down, held by two M2 screws through its own ear holes into M2 heat-set inserts. The tilt is fixed:
// it matches the rig the s81 student was trained on (M_ZED_S2_E1: sides 60 deg down with 20 deg toe toward the
// ZED end, rear 60 deg down; see README).
//
// Where they screw on: the sides to the flat underside of the belly, the rear to the back wall, the ZED to the
// outside of the front wall.
//
// Frame of the rear and ZED mounts: the plywood face they sit on is the plane z = 0 and the mount sits on
// z >= 0, so +z points out of the robot. +y is up, and looking at the mount from outside, +x is to your right.
// They touch the plywood within +-ply_t/2 of the screw line. The side mounts' frame is given at side_mount().
//
// Export:
//   openscad -D 'part="side_left"'  -o side_left.stl  camera_mounts.scad
//   openscad -D 'part="side_right"' -o side_right.stl camera_mounts.scad
//   openscad -D 'part="rear"'       -o rear.stl       camera_mounts.scad
//   openscad -D 'part="zed"'        -o zed.stl        camera_mounts.scad
//   openscad -D 'part="zed_wide"'   -o zed_wide.stl   camera_mounts.scad
// Add -D window=true (and a _window file name) for the version with a window under the screen.
// "left" and "right" are as seen from behind the robot looking toward the ZED end.
// The part is exported in the mount frame, which is also its print orientation: plywood face on the bed.
// show_camera = true adds a grey camera and USB-plug envelope (preview only).

part = "side_left";   // "side_left" | "side_right" | "rear" | "zed" | "zed_wide"
show_camera = false;
window = false;       // rear only. true: open a window under the LCD, straight up through the wedge

$fn = 48;
eps = 0.01;

// ---------------- camera (measured 2026-12-17) ----------------
cam_body_l = 35.8;    // a: body length, USB end to the ear root
cam_w = 23.2;         // b
cam_t = 10.7;         // c: screen face to lens face
cam_l = 40.7;         // i: overall length including the ears
cam_hole_pitch = 17.3;  // (f + g) / 2, ear-hole centre to centre
cam_hole_u = 37.8;    // (j + k) / 2, USB end of the frame to the ear-hole centres
cam_hole_d = 3.0;     // h (an M2 screw passes with ~1 mm play; the side rails locate the camera)
ear_under = 0;        // the ear underside's height above the screen face (flush, confirmed 2026-12-17)
plug_len = 30;        // straight USB-C plug + cable bend kept clear past the USB end
plug_w = 13;          // plug overmold envelope
plug_h = 8;
// Screen window, estimated from the 2026-12-17 photo (scaled by the 23.2 mm width, +-0.5 mm): the LCD glass
// runs 2.1-29.2 mm from the USB end and is 16.4 mm wide, centred. The frame's bezel round it rests on the seat.
screen_u = [2.5, 29.0];
screen_w = 16.0;
view_len = 80;        // the window is swept this far straight up (+y) through the wedge

// ---------------- angles (fixed, from the trained rig) ----------------
pitch_side = 60;      // degrees below horizontal
toe_side = 20;        // degrees toward the ZED end
pitch_rear = 60;

// ---------------- plywood + screws (as the Uno v0.3 housing) ----------------
ply_t = 18.5;         // d = e, measured
ear_t = 5;
ear_w = 16;
ear_hole = 4.6;       // #8 wood screw clearance
ear_csk = 9.4;        // 90-degree countersink diameter
ear_gap = 7;          // wedge edge to ear-hole centre (countersink radius + 2.3 mm wall)
foot_h = ply_t - 1;   // wedge footprint height on the strip (0.5 mm in from each plywood edge)

// ---------------- seat ----------------
seat_t = 6;           // seat plate under the camera
seat_margin = 1;      // seat plate past the camera ends
rail_clear = 0.3;     // camera side to rail, each side
rail_t = 2;
rail_h = 2;           // locating rails along both long sides
insert_d = 3.2;       // M2 heat-set insert hole
insert_depth = 4.5;
lip_above = 5;        // rear only: rails rise this far past the lens face
lip_t = 3;
lip_lean = 20;        // rear upper lip: inner-face lean past rail_h, degrees

// ---------------- ZED 2i (Stereolabs technical drawing; m, n, p, u checked with calipers 2026-12-28) ----------------
// The ZED sits right way up on a tilted seat, on the flat pad in the middle of its underside (the case itself
// tapers; the pad is square to the lens face). Three screws come up through the seat into the ZED's own threads.
// ZED frame: x along the ZED, v from the thread line toward the ZED's back, w up out of the seat.
pitch_zed = 55;       // degrees below horizontal (the trained front pose)
zed_l = 175.25;       // m
zed_h = 30.25;        // n
zed_back = 21.8;      // thread line to the back face
zed_front = 15.5;     // thread line to the lens face (37.3 - 21.8)
zed_boss = 5.8;       // the USB socket's boss past the back face (p = 37 / 43)
zed_m3_x = 18;        // the two M3 threads, each side of the 1/4"-20
zed_seat_x = 60;      // seat width; the pad is wider than this
zed_seat_v = [-9.2, 19.8];   // seat on the pad, which runs v = -10.0 to 21.8
zed_plate = 6.7;      // plate under the heads: a 1/4"-20 x 1/2" goes 6.0 mm in (max 7), an M3 x 12 5.3 (max 10)
zed_quarter_d = 6.8;  // 1/4" clearance
zed_quarter_head = 12.5;
zed_m3_d = 3.4;
zed_m3_head = 6.8;
zed_o = [0, -6, 20];  // the 1/4" hole's centre on the seat face: low enough that a hex key passes under an 18.5 mm sheet's edge

// Long-eared version, for the outside of a solid wall: the wood screws sit past the ZED's ends, so the ZED is
// screwed to the mount first and the pair then goes on the wall. The rib stiffens the long strip under the ZED.
zed_wide_hx = 98;     // ear hole from the centre: 10 mm past the ZED's end, room for a screwdriver
zed_rib_t = 4;
zed_rib_h = 12;

// ---------------- geometry helpers ----------------
function Rx(a) = [[1, 0, 0], [0, cos(a), -sin(a)], [0, sin(a), cos(a)]];
function Ry(a) = [[cos(a), 0, sin(a)], [0, 1, 0], [-sin(a), 0, cos(a)]];
function box_pts(x, y, z) = [for (i = x, j = y, k = z) [i, j, k]];

// Seat-local frame: u along the camera (USB end at u = -cam_l/2, ears at +cam_l/2), v across it, w out of
// the seat face. The seat face is w = 0 and the camera's screen face lies on it.
seat_w = cam_w + 2 * (rail_clear + rail_t);
seat_l = cam_l + 2 * seat_margin;
u_usb = -cam_l / 2;

function seat_pts() = box_pts([-seat_l / 2, seat_l / 2], [-seat_w / 2, seat_w / 2], [-seat_t, 0]);
function cam_pts(lip) = concat(
  box_pts([u_usb, cam_l / 2], [-seat_w / 2, seat_w / 2], [0, lip ? cam_t + lip_above : max(cam_t, rail_h)]),
  box_pts([u_usb - plug_len, u_usb], [-plug_w / 2, plug_w / 2], [cam_t / 2 - plug_h / 2, cam_t / 2 + plug_h / 2]));

// Mount-frame rotation of the seat for a pitch (down) and toe (toward +x).
function seat_rot(pitch, toe) = Ry(toe) * Rx(pitch);

// Seat origin: centred on the strip in y, and pushed out in z until nothing (seat, camera, plug, lip)
// is closer than ear_t to the plywood. The wedge hull then fills the space down to the plywood.
function rot_all(R, pts) = [for (p = pts) R * p];
function seat_origin(pitch, toe, lip) =
  let(R = seat_rot(pitch, toe),
      s = rot_all(R, seat_pts()),
      a = concat(s, rot_all(R, cam_pts(lip))),
      ymid = (max([for (p = s) p[1]]) + min([for (p = s) p[1]])) / 2,
      zmin = min([for (p = a) p[2]]))
  [0, -ymid, ear_t - zmin];

// ---------------- parts ----------------
module seat_local(lip) {
  difference() {
    union() {
      translate([-seat_l / 2, -seat_w / 2, -seat_t]) cube([seat_l, seat_w, seat_t]);
      if (!lip)
        for (s = [-1, 1])
          translate([-seat_l / 2, s > 0 ? seat_w / 2 - rail_t : -seat_w / 2, -eps]) cube([seat_l, rail_t, rail_h + eps]);
      else {
        // Lower lip: a plain wall. Upper lip: plain up to rail_h, then its inner face leans out by
        // lip_lean, so it prints without support (a straight wall there would overhang at 30 deg) and
        // stays further out of the field of view.
        vi = cam_w / 2 + rail_clear;
        H = cam_t + lip_above;
        lean = (H - rail_h) * tan(lip_lean);
        translate([-seat_l / 2, -vi - lip_t, -eps]) cube([seat_l, lip_t, H + eps]);
        translate([-seat_l / 2, 0, 0]) rotate([90, 0, 90]) linear_extrude(height = seat_l)
          polygon([[vi, -eps], [vi, rail_h], [vi + lean, H], [vi + lean + lip_t, H], [vi + lip_t, -eps]]);
      }
    }
    for (s = [-1, 1])
      translate([u_usb + cam_hole_u, s * cam_hole_pitch / 2, -insert_depth]) cylinder(d = insert_d, h = insert_depth + 1);
  }
}

module camera_local() {   // preview only
  color("gray", 0.6) {
    translate([u_usb, -cam_w / 2, 0]) cube([cam_body_l, cam_w, cam_t]);
    translate([u_usb, -cam_hole_pitch / 2 - 3, ear_under]) cube([cam_l, cam_hole_pitch + 6, 2]);
  }
  color("black", 0.4)
    translate([u_usb - plug_len, -plug_w / 2, cam_t / 2 - plug_h / 2]) cube([plug_len, plug_w, plug_h]);
}

module placed(pitch, toe, lip) {
  o = seat_origin(pitch, toe, lip);
  translate(o) rotate([0, toe, 0]) rotate([pitch, 0, 0]) children();
}

// Side mounts: screwed up into the flat underside of the belly. Frame: the belly is the plane z = 0 and z points
// DOWN from it, x points to the robot's front (side_right; side_left is its mirror), y points out to the side.
// The origin is the lens-face centre's spot on the belly, midway between the two screws. The camera is held at
// the same angle in the world as before; only the face the mount screws to differs.
side_lens_drop = 25;  // lens face below the belly (the studied spot S2: z -0.184 against a belly at -0.159)
side_seat_rot = Rx(-90) * seat_rot(pitch_side, toe_side);
side_o = [0, 0, side_lens_drop] - side_seat_rot * [0, 0, cam_t];
module side_placed() { translate(side_o) rotate([-90, 0, 0]) rotate([0, toe_side, 0]) rotate([pitch_side, 0, 0]) children(); }

module side_mount() {
  module plate() translate([-seat_l / 2, -seat_w / 2, -seat_t]) cube([seat_l, seat_w, seat_t]);
  sx = [for (p = seat_pts()) (side_seat_rot * p + side_o)[0]];
  hx = max(max(sx), -min(sx)) + ear_gap;
  difference() {
    union() {
      hull() {                       // the wedge: straight down from the plate's own outline, so nothing overhangs
        side_placed() plate();
        linear_extrude(height = 1) projection() side_placed() plate();
      }
      hull() for (x = [-hx, hx]) translate([x, 0, 0]) cylinder(d = ear_w, h = ear_t);
      side_placed() seat_local(false);
    }
    for (x = [-hx, hx]) ear_hole_cut(x);
    side_placed() {
      translate([u_usb - plug_len, -cam_w / 2 - rail_clear, 0]) cube([plug_len + cam_l + 5, cam_w + 2 * rail_clear, 40]);
      for (sv = [-1, 1])
        translate([u_usb + cam_hole_u, sv * cam_hole_pitch / 2, -insert_depth]) cylinder(d = insert_d, h = insert_depth + 1);
    }
    translate([-500, -500, -100]) cube([1000, 1000, 100]);
  }
  if (show_camera) side_placed() camera_local();
  echo(str("REPORT part=", part, " lens=", side_seat_rot * [0, 0, cam_t] + side_o, " lens axis=", side_seat_rot * [0, 0, 1],
    " usb direction=", side_seat_rot * [-1, 0, 0], " screw spacing=", 2 * hx,
    " camera+plug nearest/furthest from belly=", [min([for (p = cam_pts(false)) (side_seat_rot * p + side_o)[2]]),
                                                 max([for (p = cam_pts(false)) (side_seat_rot * p + side_o)[2]])]));
}

module ear_hole_cut(x) {
  translate([x, 0, -1]) cylinder(d = ear_hole, h = ear_t + 2);
  translate([x, 0, ear_t - (ear_csk - ear_hole) / 2]) cylinder(d1 = ear_hole, d2 = ear_csk, h = (ear_csk - ear_hole) / 2 + eps);
  translate([x, 0, ear_t]) cylinder(d = ear_csk, h = 60);   // keep the driver path and screw head clear
}

module mount(pitch, toe, lip) {
  R = seat_rot(pitch, toe);
  o = seat_origin(pitch, toe, lip);
  s = [for (p = rot_all(R, seat_pts())) p + o];
  x0 = min([for (p = s) p[0]]);
  x1 = max([for (p = s) p[0]]);
  hx = [x0 - ear_gap, x1 + ear_gap];
  difference() {
    union() {
      hull() {                                   // the wedge: plywood footprint to the seat plate
        translate([x0, -foot_h / 2, 0]) cube([x1 - x0, foot_h, ear_t]);
        placed(pitch, toe, lip) {
          translate([-seat_l / 2, -seat_w / 2, -seat_t]) cube([seat_l, seat_w, seat_t]);
          if (lip)   // the lower lip, so its underside is wedge, not overhang
            translate([-seat_l / 2, -cam_w / 2 - rail_clear - lip_t, 0]) cube([seat_l, lip_t, cam_t + lip_above]);
        }
      }
      hull() for (x = hx) translate([x, 0, 0]) cylinder(d = ear_w, h = ear_t);   // the ear strip
      placed(pitch, toe, lip) seat_local(lip);
    }
    for (x = hx) ear_hole_cut(x);
    placed(pitch, toe, lip)                      // the camera's own space and the insert holes
      translate([u_usb - plug_len, -cam_w / 2 - rail_clear, 0]) cube([plug_len + cam_l + 5, cam_w + 2 * rail_clear, 40]);
    if (window) hull() for (dy = [0, view_len])   // screen window, open straight up through the wedge
      translate([0, dy, 0]) placed(pitch, toe, lip)
        translate([u_usb + screen_u[0], -screen_w / 2, -seat_t - 1]) cube([screen_u[1] - screen_u[0], screen_w, seat_t + 1 + eps]);
    placed(pitch, toe, lip)
      for (sv = [-1, 1])
        translate([u_usb + cam_hole_u, sv * cam_hole_pitch / 2, -insert_depth]) cylinder(d = insert_d, h = insert_depth + 1);
    translate([-500, -500, -100]) cube([1000, 1000, 100]);   // nothing behind the plywood face
  }
  if (show_camera) placed(pitch, toe, lip) camera_local();
}

module zed_placed() { translate(zed_o) rotate([pitch_zed - 90, 0, 0]) children(); }

module zed_local() {   // preview only
  color("gray", 0.6) translate([0, zed_back, 0]) rotate([90, 0, 0]) linear_extrude(height = zed_back + zed_front)
    hull() for (s = [-1, 1]) translate([s * (zed_l - zed_h) / 2, zed_h / 2]) circle(d = zed_h);
  color("black") for (s = [-1, 1]) translate([s * 60, -zed_front + eps, zed_h / 2]) rotate([90, 0, 0]) cylinder(d = 19, h = 0.6);
  color("black", 0.4) translate([-14.8, zed_back, 5]) cube([29.7, zed_boss, 11]);
  color("black", 0.4) translate([-plug_w / 2, zed_back + zed_boss, 10.5 - plug_h / 2]) cube([plug_w, plug_len, plug_h]);
}

module zed_mount(wide = false) {
  hx = wide ? zed_wide_hx : zed_seat_x / 2 + ear_gap;
  module screw(x, d, head) translate([x, 0, 0]) {
    translate([0, 0, -zed_plate - 1]) cylinder(d = d, h = zed_plate + 2);
    translate([0, 0, -zed_plate - 60]) cylinder(d = head, h = 60);   // head and hex key, open below the plywood
  }
  difference() {
    union() {
      hull() {
        translate([-zed_seat_x / 2, -foot_h / 2, 0]) cube([zed_seat_x, foot_h, ear_t]);
        zed_placed() translate([-zed_seat_x / 2, zed_seat_v[0], -zed_plate]) cube([zed_seat_x, zed_seat_v[1] - zed_seat_v[0], zed_plate]);
      }
      hull() for (x = [-hx, hx]) translate([x, 0, 0]) cylinder(d = ear_w, h = ear_t);
      if (wide) translate([-(hx - 10), -ear_w / 2, 0]) cube([2 * (hx - 10), zed_rib_t, zed_rib_h]);
    }
    for (x = [-hx, hx]) ear_hole_cut(x);
    zed_placed() {
      translate([-150, -100, 0]) cube([300, 200, 80]);   // nothing above the seat face
      screw(0, zed_quarter_d, zed_quarter_head);
      for (s = [-1, 1]) screw(s * zed_m3_x, zed_m3_d, zed_m3_head);
    }
    translate([-500, -500, -100]) cube([1000, 1000, 100]);
  }
  if (show_camera) zed_placed() zed_local();
}

module the_part() {
  // side_left is side_right mirrored, so on both the USB end is the one the toe swings outward.
  if (part == "side_left") mirror([1, 0, 0]) side_mount();
  else if (part == "side_right") side_mount();
  else if (part == "rear") mount(pitch_rear, 0, true);
  else if (part == "zed") zed_mount();
  else if (part == "zed_wide") zed_mount(wide = true);
  else assert(false, str("unknown part ", part));
}

// Print on the plywood face: it is the one big flat face, and the wedge then rises with no overhang
// steeper than the seat's own tilt.
the_part();

// ---------------- report ----------------
function report(pitch, toe, lip) =
  let(R = seat_rot(pitch, toe), o = seat_origin(pitch, toe, lip),
      a = [for (p = rot_all(R, concat(seat_pts(), cam_pts(lip)))) p + o])
  [o, min([for (p = a) p[1]]), max([for (p = a) p[1]]), max([for (p = a) p[2]])];
function zed_pts() = [for (p = concat(
    box_pts([-zed_seat_x / 2, zed_seat_x / 2], zed_seat_v, [-zed_plate, 0]),
    box_pts([-zed_l / 2, zed_l / 2], [-zed_front, zed_back], [0, zed_h]))) Rx(pitch_zed - 90) * p + zed_o];
zed_lens = Rx(pitch_zed - 90) * [0, -zed_front, zed_h / 2] + zed_o;
if (part == "zed" || part == "zed_wide") echo(str("REPORT zed lens-face centre (up from strip centre, out)=", zed_lens[1], ", ", zed_lens[2],
  " lowest_y=", min([for (p = zed_pts()) p[1]]), " highest_y=", max([for (p = zed_pts()) p[1]]),
  " reach_z=", max([for (p = zed_pts()) p[2]]), " camera_min_z=", min([for (p = zed_pts()) p[2]])));
r = report(pitch_rear, 0, true);
if (part == "rear") echo(str("REPORT part=", part, " seat_origin=", r[0], " lowest_y=", r[1], " highest_y=", r[2], " reach_z=", r[3],
         " below_strip=", -ply_t / 2 - r[1]));
