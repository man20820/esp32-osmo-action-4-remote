// ESP32 DevKit + TP4056 (USB-C) + 18650 case, parametric. OpenSCAD 2021+
// Render: part="base" or part="lid", press F6, export STL. Print both flat, no supports.
// ASSUMED sizes (measure yours and edit): ESP32 DevKit V1 52x28, TP4056 26x17, 18650 18.6x65.

part = "both";          // "base" | "lid" | "both" (side by side)

// ---- components ----
esp_l = 52;  esp_w = 28;   // ESP32 board
tp_l  = 26;  tp_w  = 17;   // TP4056 board
bst_l = 37;  bst_w = 17;   // MT3608 step-up board (5V out; set Vout BEFORE connecting ESP32)
bat_d = 18.8; bat_l = 65;  // 18650 (+ cell holder contacts below)
// ---- case ----
wall = 2;  floor_t = 2;  lid_t = 2.5;
ix = 94;  iy = 60;  iz = 24;   // interior size
clr = 0.3;
// ---- openings ----
btn_d = 7.2;   // pushbutton hole (6mm tact w/ cap: ~7; 12mm panel button: 12.2)
led_d = 5.2;   // 5mm LED (use 3.2 for 3mm)
btn_pos = [[10,56],[24,56],[38,56]];   // 3 pushbuttons (x,y on lid)            // x,y inside the case, on the lid
led_pos = [[17,52],[31,52],[45,52]];   // 3 LEDs
sw_hole = [9.2, 3.8];          // slide switch SS12D00 body hole w,h on -Y (front) wall
sw_pos  = [88, 12];           // x on wall, z above case bottom
esp_usb = [11, 7];             // micro-USB hole w,h on -X wall
tp_usb  = [10.5, 4.5];         // USB-C hole w,h on +X wall
screw_d = 2.0; screw_head = 4.2; post_r = 3.4;   // M2 x 8 self-tapping

$fn = 48;
ox = ix + 2*wall; oy = iy + 2*wall; oz = iz + floor_t;

// part origins: interior starts at (0,0) on top of floor
bat_c = [4, 0.5];                 // battery strip x start, y start
esp_o = [1, 22];                  // ESP32 board corner (USB end at -X)
tp_o  = [ix - tp_l - 1, 22];      // TP4056 corner (USB-C end at +X)
bst_o = [ix - bst_l - 1, 41.5];  // step-up board, above TP4056, +X end near wall
pad_h = 3;                        // board standoff height
esp_zc = floor_t + pad_h + 1.6 + 1.5;   // usb centre height approx
tp_zc  = floor_t + pad_h + 1.6 + 1.6;

module posts() {
  for (x=[-0.5, ix+0.5], y=[-0.5, iy+0.5])
    translate([x, y, 0]) children();
}

// L-shaped corner guides around a board. endR: guide the +X end, endL: guide the -X end
// (the other end sits near the case wall). Height = just above the PCB top.
module corner_guides(o, l, w, endR, endL) {
  g = 1.2; len = 7; h = pad_h + 1.6 + 1.2;
  translate([0, 0, floor_t]) {
    for (x=[o.x, o.x + l - len]) {
      translate([x, o.y - clr - g, 0]) cube([len, g, h]);
      translate([x, o.y + w + clr, 0]) cube([len, g, h]);
    }
    for (y=[o.y, o.y + w - len]) {
      if (endR) translate([o.x + l + clr, y, 0]) cube([g, len, h]);
      if (endL) translate([o.x - clr - g, y, 0]) cube([g, len, h]);
    }
  }
}

module base() {
  difference() {
    union() {
      difference() {
        translate([-wall, -wall, 0]) cube([ox, oy, oz]);
        translate([0, 0, floor_t]) cube([ix, iy, iz+1]);
      }
      // screw posts in corners
      posts() cylinder(r=post_r, h=oz);
      // 18650 cradle: two end stops + side rails
      translate([bat_c.x, bat_c.y, floor_t]) difference() {
        cube([bat_l + 10, bat_d + 1.2, 11]);
        translate([-1, (bat_d+1.2)/2, 11 - 1.5]) rotate([0,90,0]) cylinder(d=bat_d+0.4, h=bat_l+12);
        // open the middle so cell is easy to lift out
        translate([6, -1, 0]) cube([bat_l - 2, bat_d + 4, 12]);
        // wire slots at both ends
        for (x=[1, bat_l+7]) translate([x, 4, -1]) cube([2, bat_d-6, 10]);
      }
      // ESP32 standoff pads (4 corners)
      for (dx=[0, esp_l-6], dy=[0, esp_w-4])
        translate([esp_o.x+dx, esp_o.y+dy, floor_t]) cube([6, 4, pad_h]);
      // corner guides that lock the boards in place
      corner_guides(esp_o, esp_l, esp_w, true, false);
      corner_guides(tp_o, tp_l, tp_w, false, true);
      corner_guides(bst_o, bst_l, bst_w, false, true);
      for (dx=[0, bst_l-6], dy=[0, bst_w-4])
        translate([bst_o.x+dx, bst_o.y+dy, floor_t]) cube([6, 4, pad_h]);
      // TP4056 standoff pads
      for (dx=[0, tp_l-6], dy=[0, tp_w-4])
        translate([tp_o.x+dx, tp_o.y+dy, floor_t]) cube([6, 4, pad_h]);
    }
    posts() translate([0,0,oz-12]) cylinder(d=screw_d, h=13);
    // on/off slide switch on -Y wall
    translate([sw_pos.x - sw_hole.x/2, -wall-1, sw_pos.y - sw_hole.y/2]) cube([sw_hole.x, wall+2, sw_hole.y]);
    // ESP32 micro-USB on -X wall
    translate([-wall-1, esp_o.y + esp_w/2 - esp_usb.x/2, esp_zc - esp_usb.y/2])
      cube([wall+2, esp_usb.x, esp_usb.y]);
    // TP4056 USB-C on +X wall
    translate([ix-1, tp_o.y + tp_w/2 - tp_usb.x/2, tp_zc - tp_usb.y/2])
      cube([wall+2, tp_usb.x, tp_usb.y]);
  }
}

module lid() {
  difference() {
    translate([-wall, -wall, 0]) cube([ox, oy, lid_t]);
    posts() translate([0,0,-1]) {
      cylinder(d=screw_d+0.6, h=lid_t+2);
      translate([0,0,lid_t-1.6]) cylinder(d1=screw_d+0.6, d2=screw_head, h=1.7);
    }
    for (p = btn_pos) translate([p.x, p.y, -1]) cylinder(d=btn_d, h=lid_t+2);
    for (p = led_pos) translate([p.x, p.y, -1]) cylinder(d=led_d, h=lid_t+2);
  }
}

if (part == "base") base();
else if (part == "lid") lid();
else { base(); translate([0, oy + 10, 0]) lid(); }
