/* [Part] */
part = "both"; // [base, lid, cover, test, cage_test, both]

/* [Hidden] */

// Perfboard
plate_X    = 70;
plate_Y    = 90;
plate_t    = 1.6;
hole_inset = 2.2;
hole_d     = 2.0;

// Screen glass, measured from the board edges
glass_x1 = 5.0;
glass_x2 = 65.6;
glass_y1 = 43.2;
glass_y2 = 80.2;
glass_gap   = 1.0;
glass_top_h = 6.3;
glass_in    = 1.0;

// ESP32
esp_top_h = 7.4;
usb_y     = 18.3;
usb_z     = 5.7;
usb_front = 1.2;
plug_w    = 11.5;
plug_h    = 6.0;
plug_gap  = 0.3;

// Screen header pins
pins_x1 = 28;  pins_x2 = 44;
pins_y1 = 79;  pins_y2 = 85;
pins_top_h = 6.8;

// HLK-LD2450 radar, 44 x 15 mm
radar_L      = 44;
radar_H      = 15;
radar_t      = 1.6;
radar_skin   = 1.0;
radar_window = false;

// Lower tier
hold_H  = 18;
chg_y   = 26;
chg_L   = 22;
chg_W   = 18;
chg_pad = 2.9;
typec_h = 3.26;

// Button and switch (left wall, lower tier)
btn_y  = 50;  btn_zf = 16;
btn_body = 8.5;
btn_depth = 9.3;
btn_sq   = 5.6;
btn_stem = 4.7;
sw_y   = 68;  sw_zf = 16;
sw_body_L = 9.0;  sw_body_W = 4.2;
sw_depth  = 4.0;
sw_slot_L = 5.2;  sw_slot_H = 3.0;
sw_lever  = 4.0;
skin = 0.6;
pocket_fit = 0.3;
fit     = 0.15;
sw_fit  = 0.15;
arm_t   = 1.2;
sw_arm_t = 0.8;
sw_split = 1.2;
btn_lip = 0.6;
sw_lip  = 0.6;
lip_len = 1.8;
cov_t     = 1.2;
cov_fit   = 0.2;
cov_gap   = 0.1;
cov_side  = 1.8;
sw_back   = 0.7;
sw_back_gap = 0.15;
sw_back_w = 7.0;

// Enclosure
wall    = 2.4;
clear   = 1.5;
r       = 6;
ch      = 1.0;
pad_bot = 7;
pad_top = 14;
lower_h = hold_H + 6;
post_d  = 6;
screw_d = 2.6;
screw_clear = 3.3;
boss_d  = 6.6;
boss_depth = 12;
lid_t   = 4.0;
$fn = 48;

// Surface patterns
lid_pattern  = "geo";
wall_pattern = "hex";
pat_depth = 0.5;
pat_line  = 0.8;
pat_keep  = 2.0;
hex_r     = 5;

// Derived values
iX   = plate_X + 2*clear;
iY   = plate_Y + 2*clear + pad_bot + pad_top;
OX   = iX + 2*wall;
OY   = iY + 2*wall;
px   = wall + clear;
py   = wall + pad_bot + clear;
ptop = wall + lower_h + plate_t;
OH   = ptop + glass_top_h - glass_in;
iH   = OH - wall;
rz   = wall + iH/2;

wx1 = px + glass_x1 - glass_gap;  wx2 = px + glass_x2 + glass_gap;
wy1 = py + glass_y1 - glass_gap;  wy2 = py + glass_y2 + glass_gap;

esp_depth  = ptop + esp_top_h + 0.5 - OH;
pins_depth = ptop + pins_top_h + 0.4 - OH;
esp_zone_y = glass_y1 - glass_gap + 0.01;

usb_cw = plug_w + 2*plug_gap;
usb_ch = plug_h + 2*plug_gap;
usb_depth = wall + clear + usb_front + 0.5;

function cage_aw(bw, f, at) = bw/2 + f + at;
function cage_top(zc, bh, f) = zc + bh/2 + f + 1;
function cage_bot(zc, bh, f) = zc - bh/2 - f - 1;
function cage_xe(bd) = skin + bd + 0.1 + lip_len;
cov_bot = max(cage_top(wall + btn_zf, btn_body, fit), cage_top(wall + sw_zf, sw_body_W, sw_fit)) + 0.1;
cov_top = cov_bot + cov_t;

boss_pos = [for (x = [wall + boss_d/2, OX - wall - boss_d/2],
                 y = [wall + boss_d/2, OY - wall - boss_d/2]) [x, y]];
hole_pos = [for (x = [px + hole_inset, px + plate_X - hole_inset],
                 y = [py + hole_inset, py + plate_Y - hole_inset]) [x, y]];

echo(str("Enclosure: ", OX, " x ", OY, " x ", OH + lid_t, " mm; window ",
         wx2 - wx1, " x ", wy2 - wy1, " mm"));
if (lid_t - esp_depth < 0.8)   echo("WARNING: lid above the ESP32 is thinner than 0.8 mm, increase lid_t");
if (glass_in > 1.8)            echo("WARNING: lid will rest on the screen board, decrease glass_in");
if (rz + radar_H/2 > OH - 0.5) echo("WARNING: radar does not fit in height");
echo(str("Button stem sticks out ", btn_stem - skin, " mm; switch lever ", sw_lever - skin, " mm"));
echo(str("Gap between the retainer and the board bottom: ", wall + lower_h - cov_top, " mm"));
if (wall + lower_h - cov_top >= sw_body_W/2 - sw_back)
    echo("WARNING: retainer can rise above the switch stop, increase cov_t");
if (sw_back_w/2 > sw_body_L/2 + sw_fit - sw_lip - 0.1)
    echo("WARNING: switch stop touches the hooks, decrease sw_back_w");
if (wall + lower_h - cov_top < 0.6)
    echo("WARNING: retainer touches the board, decrease cov_t");
if (wall + btn_zf + btn_body/2 > wall + lower_h - 0.5 ||
    wall + sw_zf + sw_body_W/2 > wall + lower_h - 0.5)
    echo("WARNING: button or switch is above the board bottom");

// Geometry
module rbox(x, y, h, rr, chb = 0, cht = 0) {
    hull() for (ix = [rr, x - rr], iy = [rr, y - rr]) translate([ix, iy, 0]) {
        if (chb > 0) cylinder(h = chb, r1 = rr - chb, r2 = rr);
        translate([0, 0, chb]) cylinder(h = h - chb - cht, r = rr);
        if (cht > 0) translate([0, 0, h - cht]) cylinder(h = cht, r1 = rr, r2 = rr - cht);
    }
}

module stadium_x(x0, len, yc, zc, w, h) {
    rr = h/2;
    hull() for (s = [-1, 1])
        translate([x0, yc + s*(w/2 - rr), zc]) rotate([0, 90, 0]) cylinder(h = len, r = rr);
}

module usb_cut() {
    zc = ptop + usb_z;
    stadium_x(-1, usb_depth + 1, py + usb_y, zc, usb_cw, usb_ch);
    translate([-1, py + usb_y - usb_cw/2, zc]) cube([usb_depth + 1, usb_cw, 50]);
}

module wall_pocket(yc, zc, pw, ph) {
    translate([skin, yc - pw/2, zc - ph/2]) cube([wall - skin + 0.01, pw, ph]);
}

module xspan(s, a, b, y0, dy, z0, dz) {
    translate([s > 0 ? OX/2 + a : OX/2 - b, y0, z0]) cube([b - a, dy, dz]);
}

module radar_holder() {
    yb   = OY - wall;
    slot = radar_t + 0.4;
    e    = radar_L/2 + 0.4;
    zb   = rz - radar_H/2;
    zt   = rz + radar_H/2;
    for (s = [-1, 1]) difference() {
        xspan(s, e - 1.5, e + 2.5, yb - 8, 8, wall - 0.01, zt - wall);
        xspan(s, e - 1.6, e, yb - slot, slot + 0.01, zb, radar_H + 1);
    }
}

module window_cut(z0, t) {
    hull() {
        translate([wx1, wy1, z0 - 0.1]) cube([wx2 - wx1, wy2 - wy1, t - 0.5 + 0.1]);
        translate([wx1 - 0.5, wy1 - 0.5, z0 + t - 0.01]) cube([wx2 - wx1 + 1, wy2 - wy1 + 1, 0.1]);
    }
}

// Patterns (2D)
module hex_art(w, h) {
    dx = 1.5*hex_r;  dy = sqrt(3)*hex_r;
    intersection() {
        square([w, h]);
        difference() {
            square([w, h]);
            for (i = [-1 : ceil(w/dx) + 1], j = [-1 : ceil(h/dy) + 1])
                translate([i*dx, j*dy + (i % 2)*dy/2])
                    circle(r = hex_r - pat_line/sqrt(3), $fn = 6);
        }
    }
}

module lines_art(w, h) {
    intersection() {
        square([w, h]);
        for (k = [-h : 4 : w]) translate([k, 0]) rotate(45) translate([0, -pat_line/2])
            square([2*(w + h), pat_line]);
    }
}

module outline() {
    difference() {
        offset(r = pat_line/2) children();
        offset(r = -pat_line/2) children();
    }
}

module geo_art(w, h) {
    intersection() {
        square([w, h]);
        union() {
            translate([w*0.28, h*0.50]) outline() circle(r = h*0.36, $fn = 120);
            translate([w*0.28, h*0.50]) outline() circle(r = h*0.20, $fn = 120);
            translate([w*0.58, h*0.50]) rotate(12) outline() circle(r = h*0.42, $fn = 3);
            translate([w*0.82, h*0.60]) rotate(28) outline() square(h*0.42, center = true);
            translate([w*0.46, h*0.80]) circle(r = 2.2, $fn = 48);
            translate([w*0.70, h*0.18]) circle(r = 1.4, $fn = 32);
            translate([w*0.10, h*0.12]) rotate(-20) outline() square([h*0.30, h*0.12], center = true);
            for (k = [0 : 2]) translate([w*0.88 + k*2.2, h*0.10]) rotate(60)
                translate([0, -pat_line/2]) square([h*0.22, pat_line]);
        }
    }
}

module tri_art(w, h) {
    st = 2*hex_r;
    L  = w + h;
    intersection() {
        square([w, h]);
        translate([w/2, h/2]) for (a = [0, 60, 120]) rotate(a)
            for (k = [-ceil(L/st) : ceil(L/st)])
                translate([-L, k*st - pat_line/2]) square([2*L, pat_line]);
    }
}

module keepout(u0, v0, a1, a2, z1, z2) {
    translate([a1 - u0 - pat_keep, z1 - v0 - pat_keep])
        square([a2 - a1 + 2*pat_keep, z2 - z1 + 2*pat_keep]);
}

module art(kind, w, h) {
    if (kind == "hex")   hex_art(w, h);
    if (kind == "lines") lines_art(w, h);
    if (kind == "geo")   geo_art(w, h);
    if (kind == "tri")   tri_art(w, h);
}

module snap_cage(yc, zc, bw, bh, bd, lip, split = 0, at = arm_t, f = fit) {
    x0 = wall;
    xb = skin + bd;
    xe = xb + 0.1 + lip_len;
    za = zc - bh/2 - f - 1;
    zh = bh + 2*f + 2;
    for (s = [-1, 1]) {
        yi = yc + s*(bw/2 + f);
        translate([x0 - 0.01, s > 0 ? yi : yi - at, za]) cube([xe - x0 + 0.01, at, zh]);
        difference() {
            translate([0, 0, za]) linear_extrude(zh)
                polygon([[xb + 0.1, yi], [xb + 0.1, yi - s*lip], [xe, yi]]);
            if (split > 0) translate([xb - 1, yi - 2, zc - split/2]) cube([lip_len + 3, 4, split]);
        }
    }
    zt = zc - bh/2 - max(f, pocket_fit);
    translate([0, yc + bw/2 + f, 0]) rotate([90, 0, 0]) linear_extrude(bw + 2*f)
        polygon([[x0 - 0.01, zt], [xb, zt], [x0 - 0.01, zt - (xb - x0)]]);
}

module base() {
    difference() {
        union() {
            difference() {
                rbox(OX, OY, OH, r, ch, 0);
                translate([wall, wall, wall]) rbox(iX, iY, iH + 1, r - wall);
            }
            for (b = boss_pos) translate([b[0], b[1], 0]) cylinder(h = OH, d = boss_d);
            for (h = hole_pos) translate([h[0], h[1], 0]) {
                cylinder(h = wall + lower_h, d = post_d);
                cylinder(h = wall + lower_h + plate_t + 1.5, d = hole_d - 0.4);
            }
            translate([wall - 0.01, wall + chg_y - chg_L/2, wall - 0.01])
                cube([chg_W, chg_L, chg_pad]);
            radar_holder();
            snap_cage(wall + btn_y, wall + btn_zf, btn_body, btn_body, btn_depth, btn_lip);
            snap_cage(wall + sw_y, wall + sw_zf, sw_body_L, sw_body_W, sw_depth, sw_lip, split = sw_split, at = sw_arm_t, f = sw_fit);
        }
        for (b = boss_pos) translate([b[0], b[1], OH - boss_depth])
            cylinder(h = boss_depth + 1, d = screw_d);
        usb_cut();
        stadium_x(-1, wall + 1.01, wall + chg_y, wall + chg_pad + typec_h/2, usb_cw, usb_ch);
        translate([-1, wall + btn_y - btn_sq/2, wall + btn_zf - btn_sq/2])
            cube([wall + 2, btn_sq, btn_sq]);
        wall_pocket(wall + btn_y, wall + btn_zf, btn_body + 2*pocket_fit, btn_body + 2*pocket_fit);
        translate([-1, wall + sw_y - sw_slot_L/2, wall + sw_zf - sw_slot_H/2])
            cube([wall + 2, sw_slot_L, sw_slot_H]);
        wall_pocket(wall + sw_y, wall + sw_zf, sw_body_L + 2*sw_fit, sw_body_W + 2*sw_fit);
        translate([OX/2 - (radar_L - 4)/2, OY - wall - 0.01, rz - (radar_H - 3)/2])
            cube([radar_L - 4,
                  radar_window ? wall + 1 : wall - radar_skin + 0.01,
                  radar_H - 3]);
        if (wall_pattern != "none") {
            u0 = r + 3;  v0 = ch + 3;
            hL = OH - ch - 6;
            translate([OX - pat_depth, u0, v0]) rotate([90, 0, 90])
                linear_extrude(pat_depth + 1) art(wall_pattern, OY - 2*u0, hL);
            translate([u0, pat_depth, v0]) rotate([90, 0, 0])
                linear_extrude(pat_depth + 1) art(wall_pattern, OX - 2*u0, hL);
            translate([-1, u0, v0]) rotate([90, 0, 90])
                linear_extrude(pat_depth + 1) difference() {
                    art(wall_pattern, OY - 2*u0, hL);
                    keepout(u0, v0, py + usb_y - usb_cw/2, py + usb_y + usb_cw/2,
                            ptop + usb_z - usb_ch/2, OH + 10);
                    keepout(u0, v0, wall + chg_y - usb_cw/2, wall + chg_y + usb_cw/2,
                            wall + chg_pad + typec_h/2 - usb_ch/2, wall + chg_pad + typec_h/2 + usb_ch/2);
                    keepout(u0, v0, wall + btn_y - (btn_body + 0.6)/2, wall + btn_y + (btn_body + 0.6)/2,
                            wall + btn_zf - (btn_body + 0.6)/2, wall + btn_zf + (btn_body + 0.6)/2);
                    keepout(u0, v0, wall + sw_y - (sw_body_L + 0.6)/2, wall + sw_y + (sw_body_L + 0.6)/2,
                            wall + sw_zf - (sw_body_W + 0.6)/2, wall + sw_zf + (sw_body_W + 0.6)/2);
                }
            translate([u0, OY + 1, v0]) rotate([90, 0, 0])
                linear_extrude(pat_depth + 1) difference() {
                    art(wall_pattern, OX - 2*u0, hL);
                    keepout(u0, v0, OX/2 - (radar_L - 4)/2, OX/2 + (radar_L - 4)/2,
                            rz - (radar_H - 3)/2, rz + (radar_H - 3)/2);
                }
        }
    }
}

module lid() {
    difference() {
        translate([0, 0, OH]) rbox(OX, OY, lid_t, r, 0, ch);
        window_cut(OH, lid_t);
        translate([wall, wall + boss_d + 0.4, OH - 0.01])
            cube([iX, py + esp_zone_y - (wall + boss_d + 0.4), esp_depth + 0.01]);
        translate([px + pins_x1, py + pins_y1, OH - 0.01])
            cube([pins_x2 - pins_x1, pins_y2 - pins_y1, pins_depth + 0.01]);
        usb_cut();
        for (b = boss_pos) translate([b[0], b[1], OH]) {
            translate([0, 0, -0.1]) cylinder(h = lid_t + 0.2, d = screw_clear);
            translate([0, 0, lid_t - 1.6]) cylinder(h = 1.7, d1 = screw_clear, d2 = screw_clear + 3.2);
        }
        translate([OX/2, wy2 + 6, OH + lid_t - 0.6]) linear_extrude(1)
            text("RADAR", size = 5, halign = "center", valign = "center",
                 font = "Liberation Sans:style=Bold");
        translate([OX/2, OY - wall - 7, OH + lid_t - 0.6]) linear_extrude(1)
            polygon([[-5, -3], [5, -3], [0, 4]]);
        if (lid_pattern != "none")
            translate([wall + 3, wall + boss_d + 2, OH + lid_t - pat_depth])
                linear_extrude(1) art(lid_pattern, OX - 2*wall - 6, wy1 - 3 - (wall + boss_d + 2));
    }
}

module cover_section(yc, zc, bw, bh, bd, f, at, back = false) {
    aw = cage_aw(bw, f, at);
    xe = cage_xe(bd);
    xb = skin + bd;
    zb = cage_bot(zc, bh, f);
    zt = cage_top(zc, bh, f);
    x0 = wall + 0.1;
    for (s = [-1, 1])
        translate([x0, s > 0 ? yc + aw + cov_fit : yc - aw - cov_fit - cov_side, zb])
            cube([xe - x0, cov_side, cov_top - zb]);
    translate([x0, yc - aw - cov_fit - cov_side, zt + 0.1])
        cube([xe - x0, 2*(aw + cov_fit + cov_side), cov_top - zt - 0.1]);
    rw = bw/2 + f - 0.3;
    translate([x0 + 0.2, yc - rw, zc + bh/2 + cov_gap])
        cube([xb - 0.3 - (x0 + 0.2), 2*rw, cov_top - (zc + bh/2 + cov_gap)]);
    if (back)
        translate([xb + sw_back_gap, yc - sw_back_w/2, zc + sw_back])
            cube([xe - (xb + sw_back_gap), sw_back_w, cov_top - (zc + sw_back)]);
}

module cage_cover() {
    yb = wall + btn_y;  ys = wall + sw_y;
    cover_section(yb, wall + btn_zf, btn_body, btn_body, btn_depth, fit, arm_t);
    cover_section(ys, wall + sw_zf, sw_body_L, sw_body_W, sw_depth, sw_fit, sw_arm_t, back = true);
    y1 = yb + cage_aw(btn_body, fit, arm_t) + cov_fit + cov_side - 0.01;
    y2 = ys - cage_aw(sw_body_L, sw_fit, sw_arm_t) - cov_fit - cov_side + 0.01;
    translate([wall + 0.1, y1, cov_bot]) cube([cage_xe(sw_depth) - wall - 0.1, y2 - y1, cov_t]);
}

module fit_test() {
    t  = 1.2;
    zb = ptop + esp_top_h + 0.4;
    zl = ptop - plate_t;
    difference() {
        union() {
            translate([px - 1.6, py - 1.6, zb]) cube([plate_X + 3.2, plate_Y + 3.2, t]);
            for (x0 = [10, 50]) translate([px + x0, py - 1.6, zl]) cube([10, 1.4, zb - zl + t]);
            translate([px - 1.6, py + 3, zl]) cube([1.4, 8, zb - zl + t]);
            translate([px + plate_X + 0.2, py + 3, zl]) cube([1.4, 8, zb - zl + t]);
        }
        window_cut(zb, t);
        usb_cut();
    }
}

// Output
if (part == "base") {
    base();
} else if (part == "lid") {
    translate([0, OY, OH + lid_t]) rotate([180, 0, 0]) lid();
} else if (part == "cage_test") {
    y0 = wall + btn_y - btn_body/2 - 6;
    y1 = wall + sw_y + sw_body_L/2 + 6;
    z0 = wall + min(btn_zf - btn_body/2, sw_zf - sw_body_W/2) - btn_depth - 3;
    z1 = wall + max(btn_zf + btn_body/2, sw_zf + sw_body_W/2) + 3;
    translate([z1, -y0, 0]) rotate([0, -90, 0])
        intersection() {
            base();
            translate([-1, y0, max(z0, wall + 0.5)]) cube([btn_depth + 6, y1 - y0, z1 - max(z0, wall + 0.5)]);
        }
} else if (part == "cover") {
    rotate([180, 0, 0]) translate([-wall, -(wall + sw_y), -cov_top]) cage_cover();
} else if (part == "test") {
    translate([0, OY, ptop + esp_top_h + 0.4 + 1.2]) rotate([180, 0, 0]) fit_test();
} else {
    color("SlateGray") base();
    color("SteelBlue") lid();
    color("Orange") cage_cover();
    %translate([px, py, ptop - plate_t]) cube([plate_X, plate_Y, plate_t]);
    %translate([px + glass_x1, py + glass_y1, ptop + glass_top_h - 2])
        cube([glass_x2 - glass_x1, glass_y2 - glass_y1, 2]);
    %translate([px + 1.7, py + 5.4, ptop]) cube([49.8, 25, esp_top_h - 0.2]);
}
