# CAD

| File | Content |
|---|---|
| `joystick.sc` | The full stick, a SolidCraft design |
| `joystick.step` | The printed parts, for other CAD programs |
| `joystick.3mf` | OrcaSlicer project: 5 plates, Elegoo Rapid PETG, Bambu P1S |
| `motor-test-bed.sc` | Test stand for one motor, 44T pulley |
| `bearing-fit-test.sc` | Rings and discs that find the bearing fit |
| `arm-fit-test.sc` | 3 short arm ends that find the bearing fit in the print direction of the arms |
| `fit-test.sc` | 9 small pieces cut from the main body, the rear plate and the pulley. Print them before the large parts. |
| `fan-jack-fit-test.sc` | 3 frames that find the fan fit, and the power jack area of the rear plate |
| `slot-cover.sc` | Snap-in cover for a 2020 rail with a 6 mm slot, 150 mm long, flush with the rail. The shape is the [stealth cover by chri.kai.in](https://github.com/VoronDesign/VoronUsers/tree/main/printer_mods/chri.kai.in/20x20mm_Profile_Covers) (GPL-3.0). |
| `cable-slot-cover.sc` | Slide-in cover for the same rail, 150 mm long and 2.9 mm deep. Two flat ribbon cables fit below it. The size is the 4-dot sample. The file also has 7 short samples. |

## Sizes

| Item | Value |
|---|---|
| Bearing hole in the plates | 52.00 mm |
| Arm journal | 40.2 mm wide, 39.7 mm high, printed on its side. The 3-dot end of the fit test. |
| Pulleys | 88T printed, 16T on the motor. The slots also accept 14T. |
| Belts | 2 HTD 490-5M, 15 mm wide |
| Mount | VESA 100 x 100 |
| Driver slots | 30 mm center to center, 2 levels of 2 drivers |
| Fans | 2 of 40 x 40 x 10 mm. The openings are 40.3 mm for the outer 4 mm and 40.6 mm behind it. This is the 1-dot frame of the fan test. |
| Power jack | 8 mm hole for a DC barrel jack with a 7.7 mm thread, next to the USB opening. The pocket on the inner side is 11 mm wide and 4 mm deep. |

## Screws

| Screw | Quantity | Use |
|---|---|---|
| M4x20 with nut | 22 | 6 pulleys, 8 bearing plates, 4 VESA mount, 2 belt tension, 2 Pico mount |
| M5x16 with nut | 11 | 8 arm bearing holders, 3 upper motor screws |
| M5x20 with nut | 1 | Upper motor screw |
| M5x30 with nut | 4 | Lower motor screws |
| M3x10 with heat-set insert | 8 | 4 top cover, 4 bay cover |
| M3x12 with heat-set insert | 3 | Rear plate |
| M2x8 self-tapping | 4 | Pico to its mount |

Put the 4 VESA nuts in before the motors.

Install the motors before the gimbal. The encoders stay on the motors, but the pinions must be off.

1. Put the first motor against its wall.
2. Hold the second motor with the encoder end up, at about 40 degrees.
3. Put its shaft through the 7 mm slot above the motor hole.
4. Turn the motor level at the top of the slot, then lower it straight down.
5. Attach the two motors with their screws, then put the pinions on from the outside.

To remove a motor, remove the gimbal and the pinion, then do these steps in the opposite order. Either motor can come out first.

Attach each pulley with 3 screws. Use every second hole of the pulley. Put the nuts in from the inner side of the arm.

Slide the 2 nuts into the sides of each bearing holder. Then attach the holder to the arm frame.

Push the 4 bearing plates with their bearings onto the arm ends, then lower the full gimbal into the rails of the main body. Put 2 screws in the top corners of each bearing plate.

Put 2 M4 nuts into the Pico mount, then attach the Pico on top of them. Attach the mount with 2 M4x20 screws from below the main body.

Pull the motor wires and the Pico wires up out of the bay. Push the 4 drivers into the comb with the heatsinks inward, then connect the wires. Lower the comb into the slots in the side walls until it is on the stops. Push the rear plate onto the drivers from behind, then attach it with 3 screws. Attach the bay cover last.

To remove the drivers or the Pico, remove the bay cover and the 3 rear screws. Pull the rear plate back, then lift out the comb with the drivers. The gimbal stays in.
