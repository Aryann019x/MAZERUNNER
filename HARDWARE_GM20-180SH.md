# GM20-180SH encoder board - hardware notes

This is the hardware delta for replacing the current open-loop DC gear motors with
`GM20-180SH-EN` motors and adding a carrier PCB for the existing modules.

The procurement BOM is in `BOM_GM20-180SH.csv`. It uses KiCad library footprint
names and marks every line `REUSE`, `NEW`, or `OPT` so the current modules do not
get bought twice.

## Assumptions

- Motors: 2x `GM20-180SH-EN`, **12V** winding, 4 mm D shaft, 2x M2.5 mounting
  holes at 15 mm spacing. Pick the gear ratio for the speed you want.
- Battery: 3S Li-ion/LiPo (9.0-12.6V) for the 12V motors.
- If your motors are the 6V version, use a 2S pack instead. The PCB and BOM do
  not change, only the motor and battery rows.
- Encoder: AB quadrature Hall encoder, 3.3V supply. The -EN versions are usually
  11 PPR; some sellers ship 3 PPR. Verify by turning the output shaft one full
  turn and counting pulses.

## What is actually new

1. Two 6-pin motor/encoder connectors (`J2`, `J3`) instead of the old 2-wire
   motor terminals.
2. Encoder conditioning: 1k series resistors, 10nF filters, optional 10k
   pull-ups.
3. A proper power input: XT30, fuse, switch, reverse-polarity diode, 470uF bulk
   capacitor and a 5V buck module.
4. HC-SR04 ECHO divider and a 74AHCT125 for the HC-SR04 TRIG and NeoPixel data.
   The old schematic fed a 5V ECHO straight into the ESP32; that is out of spec.
5. A transistor driver and flyback diode for the buzzer.
6. Optional XSHUT pull-downs so both VL53L0X sensors stay off until the firmware
   assigns addresses.
7. A connector for the INMP441 microphone. The firmware already uses it, but the
   old BOM did not list it.
8. Motor brackets and 4 mm D-shaft wheel hubs. The GM20 shaft is not the same as
   a typical TT motor shaft.
9. Sockets/headers for the modules so the board is a carrier, not a full
   respin of every module.

## Quick buy list (NEW items only)

- 2x `GM20-180SH-EN` motor, 12V (or 6V), ratio of your choice.
- 2x JST PH2.0 6-pin board headers + 2 cables if not supplied.
- 2x 20mm motor brackets; 2x 4mm D-shaft hubs or wheels if the old ones do not fit.
- 1x 3S Li-ion/LiPo pack with XT30 (2S if you buy 6V motors).
- 1x XT30 female connector, 1x 5A switch, 1x 3A/5A PTC fuse, 1x SS54 diode.
- 1x 74AHCT125, 1x MMBT2222A, 1x 1N4148W.
- Sockets: 2x 1x22, 2x 1x8, 1x 1x4, 3x 1x6, 1x 1x3, 1x 1x2; headers: 1x 1x4
  for the buck, 1x 1x4 spare I2C.
- Capacitors: 1x 470uF/25V, 1x 100uF/16V, 1x 100uF/10V, 4x 10uF/16V,
  10x 100nF/50V, 4x 10nF/50V.
- Resistors: 8x 10k, 8x 1k, 1x 2k, 1x 330R, 2x 4.7k.
- 1x power LED, 1x 1k for it, 4x M3 standoffs/screws.
- Optional: SS34 ORing diode, 4x 10k encoder pull-ups, 2x 10k XSHUT
  pull-downs, 2x 4.7k I2C pull-ups, 6 test points.

## Pin map

Keep the existing pin map to avoid touching working code:

| Signal | GPIO | Notes |
|---|---:|---|
| AIN1 / AIN2 | 2 / 3 | Motor A = right. GPIO3 is a strapping pin, but only at boot. |
| PWMA | 38 | Motor A PWM. On DevKitC-1 v1.1 the onboard RGB LED is also GPIO38; it may flicker. |
| BIN1 / BIN2 | 14 / 13 | Motor B = left. |
| PWMB | 39 | Motor B PWM. |
| STBY | 1 | Add 10k pull-down. |
| BUZZER | 8 | Through Q1. |
| BTN1 / BTN2 | 0 / 9 | Internal pull-ups. Do not hold BTN1 (GPIO0) during reset; it selects download mode. |
| SDA / SCL | 21 / 20 | GPIO20 is USB D+ on the S3. UART USB still works. |
| NEOPIXEL | 48 | On older DevKitC-1 revisions GPIO48 is the onboard RGB LED. |
| TRIG / ECHO | 19 / 4 | GPIO19 is USB D-. ECHO must use the R9/R10 divider. |
| XSHUT 1 / 2 | 16 / 17 | Optional 10k pull-downs. |
| I2S SCK / WS / SD | 10 / 11 / 12 | INMP441. |
| **ENC_RA / ENC_RB** | **5 / 6** | Right motor encoder A/B. |
| **ENC_LA / ENC_LB** | **7 / 15** | Left motor encoder A/B. |

GPIO 5, 6, 7 and 15 are free on the 44-pin DevKitC-1 header and are not used by
the flash/PSRAM. They also do not collide with the mic, display, I2C, ultrasonic
or motor pins.

### Pin budget

The DevKitC-1 exposes 36 GPIOs on its two 22-pin headers. On an N16R8/N8R8
module, GPIO35-37 are used by the octal PSRAM, leaving 33. If GPIO43/44 stay
reserved for the USB-UART bridge, 31 are usable.

This design uses 24 GPIOs:

| Function | GPIOs | Count |
|---|---|---:|
| Motor driver | 2, 3, 38, 14, 13, 39, 1 | 7 |
| Encoders | 5, 6, 7, 15 | 4 |
| I2C bus | 21, 20 | 2 |
| Ultrasonic | 19, 4 | 2 |
| VL53L0X XSHUT | 16, 17 | 2 |
| I2S microphone | 10, 11, 12 | 3 |
| NeoPixel | 48 | 1 |
| Buzzer | 8 | 1 |
| Buttons | 0, 9 | 2 |

That leaves 7 header GPIOs free: 18, 40, 41, 42, 45, 46 and 47. GPIO40-42 are
JTAG and GPIO45/46 are strapping pins, so the two "clean" spares are GPIO18 and
GPIO47. GPIO43/44 are also free if you give up the USB-UART bridge.

Peripheral resources are also fine: the S3 has 4 PCNT units (2 used for the
encoders), 8 LEDC channels (3 used), 2 I2C controllers (1 used), 2 I2S
controllers (1 used for the mic) and 3 UARTs (1 used for USB serial).

### Physical header map

| J1 pin | Signal | Use | J3 pin | Signal | Use |
|---:|---|---|---:|---|---|
| 1 | 3V3 | power | 1 | GND | power |
| 2 | 3V3 | power | 2 | TX / GPIO43 | UART |
| 3 | RST | reset | 3 | RX / GPIO44 | UART |
| 4 | GPIO4 | ECHO | 4 | GPIO1 | STBY |
| 5 | GPIO5 | ENC_RA | 5 | GPIO2 | AIN1 |
| 6 | GPIO6 | ENC_RB | 6 | GPIO42 | FREE (JTAG) |
| 7 | GPIO7 | ENC_LA | 7 | GPIO41 | FREE (JTAG) |
| 8 | GPIO15 | ENC_LB | 8 | GPIO40 | FREE (JTAG) |
| 9 | GPIO16 | XSHUT1 | 9 | GPIO39 | PWMB |
| 10 | GPIO17 | XSHUT2 | 10 | GPIO38 | PWMA |
| 11 | GPIO18 | FREE | 11 | GPIO37 | PSRAM |
| 12 | GPIO8 | BUZZER | 12 | GPIO36 | PSRAM |
| 13 | GPIO3 | AIN2 | 13 | GPIO35 | PSRAM |
| 14 | GPIO46 | FREE (strap) | 14 | GPIO0 | BTN1 |
| 15 | GPIO9 | BTN2 | 15 | GPIO45 | FREE (strap) |
| 16 | GPIO10 | I2S SCK | 16 | GPIO48 | NEOPIXEL |
| 17 | GPIO11 | I2S WS | 17 | GPIO47 | FREE |
| 18 | GPIO12 | I2S SD | 18 | GPIO21 | SDA |
| 19 | GPIO13 | BIN2 | 19 | GPIO20 | SCL / USB D+ |
| 20 | GPIO14 | BIN1 | 20 | GPIO19 | TRIG / USB D- |
| 21 | 5V | power | 21 | GND | power |
| 22 | GND | power | 22 | GND | power |

The four encoder pins (GPIO5, 6, 7, 15) are consecutive on J1, so one 4-wire
ribbon can carry both encoders. The two 3.3V pins and the multiple ground pins
are enough for the sensor and encoder harnesses.

Two known compromises were kept on purpose:

- GPIO19/20 are the S3 native USB pins. The current firmware uses them for
  ultrasonic TRIG and I2C SCL, so the native USB port is unavailable and
  programming must use the DevKit's UART USB port. If you want native USB, move
  TRIG to GPIO18 and SCL to GPIO47 (or another free pin) and update the firmware.
- GPIO38/48 are tied to the DevKit's onboard RGB LED on one board revision or the
  other. The external NeoPixel still works, but one of the two LEDs may follow
  the wrong signal. It is cosmetic; no damage.

## Encoder wiring and conditioning

Default 6-pin order for the board connector. **Verify it against the cable that
comes with your motors** - wire colours and pin order vary between sellers.

The DevKit label is the number printed on the DevKitC-1 header, not the physical
header pin number.

### Right motor - Motor A - J2

| J2 pin | Signal | Connects to | DevKit label | Conditioning |
|---:|---|---|---|---|
| 1 | M1 | TB6612 A01 | - | - |
| 2 | VCC | 3.3V | 3V3 | - |
| 3 | A | GPIO5 | 5 | 1k series + 10nF to GND; optional 10k to 3V3 |
| 4 | B | GPIO6 | 6 | 1k series + 10nF to GND; optional 10k to 3V3 |
| 5 | GND | GND | GND | - |
| 6 | M2 | TB6612 A02 | - | - |

### Left motor - Motor B - J3

| J3 pin | Signal | Connects to | DevKit label | Conditioning |
|---:|---|---|---|---|
| 1 | M1 | TB6612 B01 | - | - |
| 2 | VCC | 3.3V | 3V3 | - |
| 3 | A | GPIO7 | 7 | 1k series + 10nF to GND; optional 10k to 3V3 |
| 4 | B | GPIO15 | 15 | 1k series + 10nF to GND; optional 10k to 3V3 |
| 5 | GND | GND | GND | - |
| 6 | M2 | TB6612 B02 | - | - |

`A01/A02` are the two outputs for motor A; `B01/B02` are the two outputs for
motor B. If your TB6612 module uses different silkscreen names, map them by
channel, not by name.

Default wire colours on the NFP/Oyostepper -EN cable are often:

| Wire | Signal |
|---|---|
| White | M1 |
| Blue | VCC |
| Green | A / C1 |
| Yellow | B / C2 |
| Black | GND |
| Red | M2 |

But some sellers use a completely different order, including red for M1. Check
the datasheet or buzz the wires out before soldering the connector.

Per channel:

- Encoder VCC to 3.3V, not 5V. If you power it from 5V, its outputs can be 5V
  and the ESP32 is not 5V tolerant. Add a level shifter if you must use 5V.
- 1k in series between the encoder output and the GPIO.
- 10nF from the GPIO side to GND. Keep this close to the ESP32 pin.
- 10k pull-up to 3.3V only if the encoder output is open-collector. Many -EN
  motors already have an internal pull-up; the BOM marks these resistors `OPT`.
- Route A/B away from the motor PWM wires. Do not run them parallel to the motor
  leads.

The motor direction can be corrected in firmware, so do not swap motor wires
just to make "forward" match. The encoder count direction can be inverted in
software too.

## Power tree

```
Battery (2S or 3S, XT30)
  -> F1 3A PTC
  -> SW3 master switch
  -> D1 SS54 reverse protection
  -> VM of TB6612 (motor rail)
  -> U3 MP1584EN buck
       -> 5.0V
       -> D2 SS34 (optional ORing)
       -> DevKit 5V pin
            -> DevKit 3.3V regulator
                 -> 3.3V rail: OLED, MPU6050, 2x VL53L0X, INMP441, encoders,
                    TB6612 VCC (logic supply)
```

The TB6612 module has two supplies: `VM` from the battery and `VCC` from 3.3V.
Do not connect `VCC` to the motor rail.

- Do not power the motors from the 5V rail.
- F1/SW3 sizing: 3A fuse and 2A switch are enough for the 12V motors. Use a 5A
  fuse and 5A switch if you run the 6V motors, which can stall at 1.9A each.
- D1 (SS54) drops about 0.4-0.5V. That is fine on 12V, but noticeable on a 6V
  pack. Use a P-MOS ideal-diode module if you want the full pack voltage.
- Charge the pack with a proper Li-ion/LiPo charger, not from the 5V rail.
- Put C1 (470uF/25V) at the motor rail entry and C2 (100uF) near the TB6612.
- Put 100nF across each motor at the connector.
- Use a star ground at the battery negative. Motor return and logic return should
  meet at that point, not under the ESP32.
- TB6612 VM maximum is 15V. A fully charged 3S pack is 12.6V, so it is fine.
  Do not use 4S.
- Set the MP1584 module to 5.00V **before** connecting the DevKit.

## Motor driver current check

The TB6612 is rated about 1.2A continuous and 3.2A peak per channel.

- NFP 12V GM20-180SH-EN: about 70mA rated, 0.35A stall. Fine.
- NFP 6V GM20-180SH-EN: about 350mA rated, 1.9A stall. Fine for normal use.
- Some high-speed 12V GM20 variants (for example the 18125 winding) list a 4.1A
  stall current. The TB6612 is **not** enough for that winding. Use 2x DRV8871
  (3.6A continuous each) or 2x TB9051FTG, and keep the 470uF bulk capacitor.

Check the stall current on the datasheet that came with your motors before
ordering the driver.

## Firmware work that goes with this board

The encoder hardware is useless until the firmware reads it. The current pose
page still uses an assumed wheel speed (`src/main.cpp`, around line 191).

1. Add a quadrature decoder on GPIO 5/6 and 7/15. The ESP32-S3 has 4 PCNT units;
   use PCNT0 for the right motor and PCNT1 for the left.
2. Define `ENCODER_PPR` and `GEAR_RATIO`. With 4x decoding:
   `counts_per_output_rev = PPR * gear_ratio * 4`.
3. Add a 50-100 Hz speed loop. Compute counts/second, convert to mm/s using the
   wheel diameter, and drive the existing PWM with a PI controller.
4. Replace the gyro-only trim with wheel odometry. Distance per wheel:
   `counts / counts_per_rev * pi * wheel_diameter`.
5. Fuse wheel odometry with the MPU6050 yaw rate. The gyro is still useful when a
   wheel slips; the encoders fix the "assumed speed" error.
6. Add encoder counts and wheel speed to `/sensors`, and add a wheel test that
   checks counts while the motor runs.
7. Measure the real `counts_per_output_rev` on the bench. Do not trust the PPR
   from the listing.

The motor trim code in the README can stay as a fallback, but once both wheels
have closed-loop speed control it is no longer the main correction.

## Mechanical

- Gearbox diameter: 20.0mm; body about 20.4 x 15.4 x 32mm plus a 15.9-20.4mm
  gearbox, depending on ratio.
- Output shaft: 4mm D-cut, 8-10.5mm long. The D flat is 3.5mm.
- Mounting: 2x M2.5 threaded holes, 15mm apart.
- Weight: about 55-65g each.
- Check that your wheels fit a 4mm D shaft. If not, add a hub or new wheels.
- Put the motor connectors near the driver, and leave the DevKit USB ports
  accessible at the board edge.

## PCB / fabrication notes

- 2-layer, 1.6mm FR4, 1oz copper, HASL is enough.
- Motor and battery traces: 1.5-2.0mm. 5V: 1.0mm. Logic: 0.25mm.
- Keep the encoder traces short and away from the PWM outputs and motor leads.
  A ground trace between them helps.
- Star ground at the battery negative. Do not route motor current through the
  logic ground plane.
- Add test points for 5V, 3V3, GND, VM, one encoder A and one encoder B.
- Add four M3 mounting holes and silkscreen labels for every connector,
  especially the 6-pin motor/encoder pinout.
- Suggested board size for the current chassis: about 100 x 80mm. Measure the
  chassis before committing.

## KiCad note

`BOM_GM20-180SH.csv` is a procurement/assembly BOM with `Ref`, `Qty`, `Value`,
`Footprint`, `Description`, `MPN`, `Status` and `Notes`. KiCad's own BOM exporter
is output-only; use this file as the source for schematic capture and ordering.
The module rows are drawn as sockets/headers, so create connector symbols for
them rather than trying to find a library symbol for every breakout board.

If you want a single soldered PCB instead of a carrier, the main changes are:

- Replace the DevKit with an `ESP32-S3-WROOM-1-N16R8` module and add the USB/UART
  and reset/boot circuitry.
- Replace the TB6612 module with the bare `TB6612FNG` (SSOP-24) plus its passives.
- Replace the MP1584 module with a `TPS54331`/`TPS5430` buck circuit and inductor.
- Replace the OLED/MPU/VL53L0X/INMP441 breakouts with the bare chips. That is a
  much larger redesign; the carrier board above is the low-risk path.
