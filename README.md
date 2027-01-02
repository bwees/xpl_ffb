# xpl_ffb

Firmware for a force feedback joystick with two stepper motors. It runs on a Raspberry Pi Pico (RP2040).

The Pico is one USB device with two HID interfaces:

- A joystick with a roll axis, a pitch axis and 22 buttons.
- A control interface for a host program, such as an X-Plane plugin. See [docs/protocol.md](docs/protocol.md).

## Hardware

| Part | Data |
|---|---|
| MCU | Raspberry Pi Pico |
| Motors | 2 bipolar steppers, 56 mm, 1.8 degrees for each step (50 pole pairs) |
| Drivers | 4 BTS7960B modules, one for each coil, 12 V supply |
| Encoders | 2 AS5048A on SPI, on the motor shafts |
| Belt | HTD 5M, 16T to 88T |
| Buttons | 2 PCBs with a CD74HC4067 multiplexer |

The pins are in [src/pins.hpp](src/pins.hpp). The button map is in [button_map.hpp](lib/ffb/src/button_map.hpp).

Connect a 10 kΩ resistor from each driver enable line to GND. It keeps the drivers off while the Pico starts.

**If the supply is not 12 V, the motor current is wrong. A 24 V supply doubles it.** Change `kSupplyMillivolts` in [machine.hpp](lib/ffb/src/machine.hpp).

## Commands

| Command | Result |
|---|---|
| `mise run build` | Builds the firmware |
| `mise run test` | Runs all tests on the host |
| `mise run flash` | Copies the firmware to a Pico in BOOTSEL mode |
| `mise run ffbctl <command>` | Runs the host tool |
| `mise run web` | Runs the web page at http://localhost:5173 |
| `mise run plugin` | Builds the X-Plane plugin for macOS in `plugin/xpl_ffb` |
| `mise run fly` | Runs the plugin with a scripted flight, without X-Plane. **It moves the stick.** |

The web page controls the motors, and shows the hats, buttons and settings. It uses WebHID, so it needs a Chromium browser.

Linux needs a udev rule for the control interface:

```
KERNEL=="hidraw*", ATTRS{idVendor}=="1209", ATTRS{idProduct}=="0001", MODE="0660", TAG+="uaccess"
```

## X-Plane plugin

The plugin operates in X-Plane 11 and 12. It changes the flight data into forces, and it controls the pitch and the roll of the aircraft.

1. Get the plugin:
   - **Windows:** download `xpl_ffb-windows` from the newest run of the **X-Plane plugin** workflow on GitHub.
   - **macOS:** run `mise run plugin`. The result is in `plugin`.
2. Copy the `xpl_ffb` folder into `X-Plane/Resources/plugins`.
3. Start X-Plane. If the firewall asks, permit incoming connections on private networks.
4. Open the **Plugins** menu. It shows the address of the web page.
5. Open this address on an iPad that is on the same network. It needs iPadOS 17.4 or later.

Each change on the page operates immediately. The plugin saves it in `Output/preferences/xpl_ffb.json`.

The [profiles](profiles) folder has a tuning file for each aircraft. To use one, push **Import profile** on the page and select the file.

- The plugin controls an axis only if the axis has a motor and a calibration. X-Plane controls the other axes.
- The plugin and the page share the stick. Do not use the WebHID page or `ffbctl` while X-Plane operates.
- **The page has no password. Each person on the network can move the stick.** Use only a private network.

## First start

1. Measure the resistance of each motor coil. Read the rated current on the motor label.
2. Keep the motor supply off. Flash the firmware.
3. Run `ffbctl state`. Move the stick by hand, and make sure that both encoder values change.
4. Make sure that `late` stays at 0 and that `tick` is less than 100 µs.
5. Run `ffbctl buttons`, and press each button when its name shows.
6. Set a low voltage: `ffbctl set torque-limit-mv 1000` and `ffbctl set calibration-mv 1500`. The current is the voltage divided by the coil resistance.
7. Put the stick near the centre. Keep the motor supply switch in reach. Set the motor supply to on.
8. Run `ffbctl calibrate`, and do not touch the stick. A load on the stick makes the calibration wrong. The stick moves to its end stops. Ctrl-C stops the motors.
9. Increase `torque-limit-mv` in small steps. Then push **Auto tune** on the web page to set `dead-time-ns`, `back-emf-mv-per-rps` and the ripple correction. **Approve** saves them.
10. Run `ffbctl save`.

## Operation

- **Start:** the motors start when a host program connects. The firmware examines the encoders, the saved calibration and the position. Then it moves each motor about 1 degree. This move proves the supply, the wiring and the electrical angle. Then the torque increases for 2 seconds.
- **No motor supply:** the firmware does the motor check again each 2 seconds.
- **No host program:** the motors are off, also when the computer is off and its USB ports have power. They stop 3 seconds after the last message of the host.
- **No effects from the host:** the stick changes slowly to the default spring.
- **Fault:** the motors stop, and the joystick continues to operate. `ffbctl state` shows the reason. `ffbctl on` starts the motors again.

## Structure

- `lib/ffb`: control, calibration, safety and protocol. It has no hardware code, so the host can test it.
- `src`: RP2040 code. Core 1 runs the 10 kHz control loop. Core 0 runs USB, buttons and flash.
- `test`: host tests. They run the control code against a simulated motor.
- `host`: the Go host tool and the X-Plane plugin. `cmd/xplane/sdk` is a copy of the X-Plane SDK 3.0.1.
- `web`: the SvelteKit web page. The plugin contains a second build of it, which uses a WebSocket and not WebHID.
