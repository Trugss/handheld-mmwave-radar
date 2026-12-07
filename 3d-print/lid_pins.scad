/* [Hidden] */
// Hole sizes (same as in case.scad)
screw_d     = 2.6;
screw_clear = 3.3;
csk_d       = 6.5;
csk_h       = 1.6;
lid_t       = 4.0;
boss_depth  = 12;

// Pin
pin_t     = 2.0;
pin_press = 0.5;
pin_gap   = 1.0;
pin_len   = 8;
grip_h    = 0.8;
pin_count = 6;

// Derived values
w_legs = sqrt(pow(screw_d + pin_press, 2) - pin_t * pin_t);
w_fit  = sqrt(pow(screw_d, 2) - pin_t * pin_t);
w_lid  = sqrt(pow(screw_clear - 0.15, 2) - pin_t * pin_t);
w_head = sqrt(pow(csk_d - 0.2, 2) - pin_t * pin_t);
leg_w  = (w_legs - pin_gap) / 2;

echo(str("Legs: spread ", w_legs, " mm, compressed to ", w_fit,
         " mm; each ", leg_w, " mm wide; slot ", pin_gap, " mm"));
if (w_legs - w_fit > pin_gap - 0.2) echo("WARNING: slot too narrow, the legs will touch, increase pin_gap");
if (w_legs > w_lid)                 echo("WARNING: legs wider than the lid hole, decrease pin_press");
if (pin_len > boss_depth - 0.5)     echo("WARNING: pin longer than the boss hole, decrease pin_len");

module pin_profile() {
    tip = leg_w * 0.6;
    polygon([
        [-w_head/2, grip_h], [w_head/2, grip_h],
        [ w_head/2, 0], [ w_lid/2, -csk_h], [ w_lid/2, -lid_t],
        [-w_lid/2, -lid_t], [-w_lid/2, -csk_h], [-w_head/2, 0]
    ]);
    for (s = [-1, 1])
        polygon([
            [s * pin_gap/2, -lid_t + 0.01], [s * w_legs/2, -lid_t + 0.01],
            [s * w_legs/2, -lid_t - pin_len + tip],
            [s * (w_legs/2 - tip), -lid_t - pin_len],
            [s * pin_gap/2, -lid_t - pin_len]
        ]);
}

module pin() { linear_extrude(pin_t) pin_profile(); }

for (i = [0 : pin_count - 1]) translate([i * (w_head + 3), 0, 0]) pin();
