# FM-6 bill of materials

**Purchases: $121.81 before shipping and tax** (budget $100, not counting the 24 V power brick and the control-box enclosure). The Harfington items come to $48.29, over the $20 free-shipping line, so the bearings stay there (Amazon has the same 10-pack for $7.57 but needs a $35 order for free shipping, https://www.amazon.com/dp/B019CPVD7M). Shipping on the other sellers (StepperOnline, eBay, Amazon, Menards, Bridge Wholesale, Digi-Key) wasn't checked.

| To buy | Spec | Need | Own | Buy | Cost | Where |
|---|---|---|---|---|---|---|
| Stepper motor (J4, J5) | StepperOnline 17HS08-1004S pancake, 16 N·cm, 1.0 A, 140 g | 2 | 0 | 2 | $15.98 | StepperOnline (https://www.omc-stepperonline.com/nema-17-bipolar-1-8deg-13ncm-18-4oz-in-1a-3-5v-42x42x20mm-4-wires-17hs08-1004s) |
| Bearing 6700ZZ 10x15x4, 10-pack | 6700ZZ | 16 | 0 | 20 | $16.64 | Harfington (https://www.harfington.com/products/p-1837223) |
| Dowel pins 3 x 25 mm stainless, 50 pcs | 3 mm x 25 mm | 32 | 0 | 50 | $8.16 | shop.com (https://shop.com/products/8964227694841/50pcs-dowel-pins-m3-3mm-x-25mm-stainless-steel-shelf-support-peg-pin) |
| E-stop 22 mm latching, 1NO+1NC | 22 mm mushroom | 1 | 0 | 1 | $7.35 | Harfington (https://www.harfington.com/products/p-1105166) |
| GX16-8 aviation connector pair | GX16-8, solder cups | 1 | 0 | 1 | $6.80 | Harfington (https://www.harfington.com/products/p-1375237) |
| Extension springs 1.2 x 10 x 115 mm, 8-pack | Harfington p-2034922 | 6 | 0 | 8 | $10.68 | Harfington (https://www.harfington.com/products/p-2034922) |
| M3x8 socket head screws, 100 pcs | Uxcell 12.9 alloy steel | 45 | 20 | 100 | $6.82 | Harfington (https://www.harfington.com/products/p-1031341) |
| AS5600 encoder, 2-pack | AS5600 + magnet | 5 | 4 | 2 | $5.06 | eBay (https://www.ebay.com/itm/114471842333) |
| TCA9548A I2C multiplexer | TCA9548A breakout | 1 | 0 | 1 | $1.65 | eBay (https://www.ebay.com/itm/254313983276) |
| TTL-RS485 module, auto direction | MAX485-type auto-flow | 2 | 0 | 2 | $3.80 | esp32s.com (https://esp32s.com/product/ttl-turn-to-rs485-module-485-to-serial-uart-level-mutual-conversion-hardware-automatic-flow-control-3-3v-5v-power-supply-module/) |
| Cat6 patch cable 5 ft | 24 AWG stranded copper | 5 | 0 | 5 | $11.70 | Bridge Wholesale (https://bridgewholesale.com/products/5ft-cat-6-patch-cable) |
| Solder 63/37 rosin core 0.8 mm |  | 1 | 0 | 1 | $8.99 | Amazon (https://www.amazon.com/dp/B075WB98FJ) |
| Pine board 1x12 x 3 ft | cut to 450 mm | 1 | 0 | 1 | $6.39 | Menards (https://www.menards.com/main/building-materials/lumber-boards/boards/1-x-12-standard-pine-board/1031394/p-1444422482108-c-13115.htm) |
| DC panel jack 5.5 x 2.5 mm, 5-pack | E-outstanding DC-099, 30 V 10 A, 11 mm hole | 1 | 0 | 5 | $7.99 | Amazon (https://www.amazon.com/outstanding-5-Pack-Threaded-Connector-Adapter/dp/B07C4F7BP5) |
| Blade fuse ATOF 3 A, 32 V | Littelfuse 0287003.PXCN | 2 | 0 | 2 | $0.88 | Digi-Key (https://www.digikey.com/en/products/result?keywords=0287003.PXCN) |
| Blade fuse ATOF 1 A, 32 V | Littelfuse 0287001.PXCN | 4 | 0 | 4 | $1.76 | Digi-Key (https://www.digikey.com/en/products/result?keywords=0287001.PXCN) |
| Female header 1x8, 2.54 mm, through-hole | Sullins PPTC081LFBN-RC | 2 | 0 | 2 | $1.16 | Digi-Key (https://www.digikey.com/en/products/detail/sullins-connector-solutions/PPTC081LFBN-RC/810147) |

**Total $121.81 before shipping: $+13.90 vs the CP5 list ($107.91).** CP6 changes: +2 packs of 6700ZZ ($16.64) and 50 dowels 3x25 ($8.16) for the four inline gearboxes; J4/J5 motors 17HS13 -> 17HS08 (-$1.46); 6802 pack dropped (the gearboxes no longer use them; you own 8 and 3 are needed) (-$9.44). The output runs in a greased printed bore instead of a 6706 bearing; a 6706 drop-in (ic_housing_6706, 4 for $16.14, https://www.harfington.com/products/p-1912451) is an optional upgrade.
Freed by CP6 and already owned: GT2 belts 300/200/158/122, 7 GT2 pulleys, the 6x30 pins, M3x30 screws.
If you need to cut more: borrow solder instead of buying it (-$8.99).

Outside the $100: Mean Well GST120A24-P1M 24 V 5 A brick (https://www.ebay.com/itm/820112446886) and the printed control box.

A4988 heatsinks: yours have them; J3 runs at 1.5 A (J1/J2 1.2 A, J4/J5 1.0 A), so keep the base fan on the drivers.

## Owned parts used
| Item | Need | Own |
|---|---|---|
| Stepper 17HS16-2004S (J1-J3) | 3 | 3 |
| Bearing 6807 35x47x7 | 2 | 2 |
| Bearing 6802 15x24x5 | 3 | 8 |
| Bearing 608 8x22x7 | 2 | 5 |
| GT2 20T pulley 5 mm bore | 1 | 8 |
| MG996R servo | 2 | 8 |
| GT2 closed belt 280 mm | 1 | 8 |
| V-153-1C25 limit switch | 2 | 10 |
| AS5600 magnets 5x2 | 5 | 4 |
| M3x12 SHCS | 20 | 20 |
| M3x16 SHCS | 19 | 20 |
| M3x18 SHCS | 16 | 20 |
| M3x20 SHCS | 18 | 20 |
| M3x30 SHCS + M3 nut | 4 | 20 |
| M4x30 SHCS | 6 | 35 |
| M4x35 SHCS + nut | 4 | 15 |
| M4x14 SHCS | 4 | 20 |
| M4x20 SHCS + nut | 3 | 20 |
| M3x4 insert (4.2 OD) | 30 | 30 |
| M3x6 insert | 14 | 30 |
| M3x8 insert | 20 | 30 |
| M3x10 insert | 21 | 30 |
| M4x10 insert | 10 | 22 |

## Printed parts
| Part | Material / profile | Qty | Notes |
|---|---|---|---|
| FM_J2_cheek_drive | PLA, STRONG | 1 | step/parts/FM_J2_cheek_drive.step; as-is; support none |
| FM_J3_cheek_drive | PLA, STRONG | 1 | step/parts/FM_J3_cheek_drive.step; as-is; support none |
| FM_J4_cheek_drive | PLA, STRONG | 1 | step/parts/FM_J4_cheek_drive.step; as-is; support none |
| FM_J5_cheek_drive | PLA, STRONG | 1 | step/parts/FM_J5_cheek_drive.step; as-is; support none |
| FM_act_cover_17HS08 | PLA, STD | 1 | step/parts/FM_act_cover_17HS08.step; as-is; support none |
| FM_act_cover_17HS08_bay | PLA, STD | 1 | step/parts/FM_act_cover_17HS08_bay.step; as-is; support none |
| FM_act_cover_17HS16 | PLA, STD | 2 | step/parts/FM_act_cover_17HS16.step; as-is; support none |
| FM_base_drum | PETG, STRONG | 1 | step/parts/FM_base_drum.step; flip; support build plate only |
| FM_base_fan_bracket | PETG, STD | 1 | step/parts/FM_base_fan_bracket.step; x-90; support none |
| FM_base_floor | PETG, STRONG | 1 | step/parts/FM_base_floor.step; as-is; support none |
| FM_base_lm2596_tray | PETG, STD | 1 | step/parts/FM_base_lm2596_tray.step; as-is; support none |
| FM_calibration_coupon | PLA/PETG, STRONG | 2 | step/parts/FM_calibration_coupon.step; as-is; support none |
| FM_calibration_coupon_6807 | PLA/PETG, STRONG | 2 | step/parts/FM_calibration_coupon_6807.step; as-is; support none |
| FM_calibration_coupon_inline | PLA, STRONG | 1 | step/parts/FM_calibration_coupon_inline.step; as-is; support none |
| FM_control_box_base | PETG, STRONG | 1 | step/parts/FM_control_box_base.step; as-is; support none |
| FM_control_box_lid | PETG, STD | 1 | step/parts/FM_control_box_lid.step; as-is; support none |
| FM_drum_band | PLA, STD | 1 | step/parts/FM_drum_band.step; as-is; support none |
| FM_fm_cap_20 | PLA, STD | 1 | step/parts/FM_fm_cap_20.step; as-is; support none |
| FM_fm_cap_30 | PLA, STD | 2 | step/parts/FM_fm_cap_30.step; as-is; support none |
| FM_forearm | PLA, STRONG | 1 | step/parts/FM_forearm.step; x+90; support build plate only |
| FM_gripper_jaw | PETG, SOLID | 2 | step/parts/FM_gripper_jaw.step; as-is; support none |
| FM_gripper_pad | PETG, SOLID | 2 | step/parts/FM_gripper_pad.step; x+90; support none |
| FM_gripper_pinion | PETG, GEAR | 1 | step/parts/FM_gripper_pinion.step; flip; support none |
| FM_ic_cam | PETG, SOLID | 4 | step/parts/FM_ic_cam.step; as-is; support none |
| FM_ic_disc | PLA, SOLID | 16 | step/parts/FM_ic_disc.step; as-is; support none |
| FM_ic_disc_snug | PLA, SOLID | 0 | step/parts/FM_ic_disc_snug.step; as-is; support none |
| FM_ic_flange | PETG, STRONG | 4 | step/parts/FM_ic_flange.step; flip; support none |
| FM_ic_housing | PLA, STRONG | 4 | step/parts/FM_ic_housing.step; as-is; support none |
| FM_ic_housing_6706 | PLA, STRONG | 0 | step/parts/FM_ic_housing_6706.step; as-is; support none |
| FM_j1_pulley_120T | PLA, PULLEY | 1 | step/parts/FM_j1_pulley_120T.step; flip; support none |
| FM_j2_spring_crank | PLA, SOLID | 1 | step/parts/FM_j2_spring_crank.step; x-90; support none |
| FM_j3_encoder_bracket | PLA, STD | 1 | step/parts/FM_j3_encoder_bracket.step; x+90; support none |
| FM_j6_carrier | PLA, STRONG | 1 | step/parts/FM_j6_carrier.step; flip; support build plate only |
| FM_j6_gear_servo | PLA, GEAR | 1 | step/parts/FM_j6_gear_servo.step; as-is; support none |
| FM_lm2596_bay_lid | PLA, STD | 1 | step/parts/FM_lm2596_bay_lid.step; as-is; support none |
| FM_plank_foot | PETG, STRONG | 4 | step/parts/FM_plank_foot.step; as-is; support none |
| FM_shell_forearm | PLA, STD | 2 | step/parts/FM_shell_forearm.step; y-90; support none |
| FM_shell_upper_arm | PLA, STD | 2 | step/parts/FM_shell_upper_arm.step; y-90; support none |
| FM_spring_anchor | PLA, STRONG | 1 | step/parts/FM_spring_anchor.step; as-is; support none |
| FM_spring_idler | PETG, SOLID | 2 | step/parts/FM_spring_idler.step; as-is; support none |
| FM_spring_idler_bracket | PLA, SOLID | 1 | step/parts/FM_spring_idler_bracket.step; x+90; support none |
| FM_spring_idler_bracket_low | PLA, STD | 1 | step/parts/FM_spring_idler_bracket_low.step; x+90; support build plate only |
| FM_spring_yoke | PLA, SOLID | 1 | step/parts/FM_spring_yoke.step; y+90; support none |
| FM_test_caddy_2lb | PETG, STD | 1 | step/parts/FM_test_caddy_2lb.step; as-is; support build plate only |
| FM_turret_base | PLA, STRONG | 1 | step/parts/FM_turret_base.step; flip; support none |
| FM_turret_bearing_spacer | PLA, STRONG | 1 | step/parts/FM_turret_bearing_spacer.step; as-is; support none |
| FM_turret_boss_ring | PLA, STRONG | 1 | step/parts/FM_turret_boss_ring.step; flip; support none |
| FM_turret_cheek_idle_J2 | PLA, STRONG | 1 | step/parts/FM_turret_cheek_idle_J2.step; x+90; support build plate only |
| FM_turret_clamp_ring | PLA, STD | 1 | step/parts/FM_turret_clamp_ring.step; as-is; support none |
| FM_turret_post | PLA, STRONG | 1 | step/parts/FM_turret_post.step; as-is; support none |
| FM_upper_arm | PLA, STRONG | 1 | step/parts/FM_upper_arm.step; x+90; support build plate only |
| FM_wrist_frame | PLA, STRONG | 1 | step/parts/FM_wrist_frame.step; x-90; support build plate only |
| FM_wrist_yaw_body | PLA, STRONG | 1 | step/parts/FM_wrist_yaw_body.step; as-is; support build plate only |
