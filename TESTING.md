# Bench testing

This is the quick path for checking the robot without the maze and without opening
the firmware. Most of it works over WiFi; USB is only for the first flash.

## Reach the robot

- Fallback AP: join `MazeRunner` / `mazerunner123`, open `http://192.168.4.1`.
- Same network as the robot: the welcome OLED shows `WiFi <ip>`. Open
  `http://<ip>` or `http://mazerunner.local`.

The web page is the main bench tool. It shows:

| Tile | What it means |
|---|---|
| front | HC-SR04 distance in cm, plus raw echo in microseconds |
| left / right | VL53L0X distance in mm |
| OK / OUT / TIMEOUT | whether that sensor produced a valid reading |
| yaw / bias | bias-corrected gyro rate and the boot-time gyro bias |
| accel / gyro xyz | raw MPU6050 axes (accel in m/s2, gyro in deg/s) |
| wheel PWM | the last commanded left/right PWM |
| drive / test | stopped, forward, backward, turning, straight test or wheel test |
| reset / heap | last ESP32 reset reason and free/minimum heap |
| wifi | STA RSSI, or AP-only address |

Raw JSON is at `/sensors`. A compact health check is at `/health`:

```
curl http://<robot-ip>/health
```

`"reset":"brownout"` after a motor stall means the supply sagged. Check the motor
battery, the common ground, and whether the ESP32 is fed from the same pack. A
separate 5V power bank for the ESP32 avoids brownouts during stall tests.

## Remote control

Open `http://<robot-ip>/remote` on a phone (or `http://mazerunner.local/remote`).
It is a full-screen controller with a speed strip and a large STOP:

- throttle stacked on the left, LEFT/RIGHT side by side on the right
- hold any two buttons at once, e.g. FORWARD + LEFT, to drive an arc
- WASD or arrow keys work on a laptop, space or Esc stops
- `AUTO` starts autonomous mode, the same button becomes `STOP AUTO`
- STOP cuts manual drive and autonomous mode
- `SPD` opens the speed slider
- the gear opens all settings: speed, steering, ramp, watchdog, trim,
  direction, wheel tests, auto speeds/distances, WiFi, reboot

The page talks to `GET /rc?x=<steer>&y=<throttle>` where both are -100..100.
`x` is positive to the right and `y` is positive forward. It is a manual
takeover: the first non-zero packet halts autonomous mode.

For a phone app you can keep: open the settings sheet and tap `DOWNLOAD APP
FILE` (or `http://<robot-ip>/app`). Save the HTML file on the phone. It opens
offline, connects to the robot over WiFi, remembers the address, and has the
same controls and settings. It is a single file, so it also works when the
robot is on its fallback AP (`192.168.4.1`).

## Sensor checks

Cover and uncover each sensor by hand and watch its tile:

- HC-SR04: front distance should change; if it stays `out`, check the 4-pin plug.
- Left/right VL53L0X: move a card in front of each pod; only that side should change.
- MPU6050: rotate the robot by hand; heading and yaw should move, and accel should
  read about 9.8 m/s2 on the down axis.

## Independent wheel tests

The page has `L fwd`, `L rev`, `R fwd`, `R rev`, each for 0.9 s, plus `BOTH fwd`,
`BOTH rev` and `STOP`. The OLED names the active test.

Expected mapping on the current chassis:

- `L fwd` drives the physical left wheel forward.
- `R fwd` drives the physical right wheel forward.
- `BOTH fwd` drives toward the HC-SR04 end.

The same tests are available as JSON:

```
/test?wheel=1   # left forward
/test?wheel=2   # left reverse
/test?wheel=3   # right forward
/test?wheel=4   # right reverse
/test?both=f    # both forward, 2 s
/test?both=b    # both reverse, 2 s
```

Put the robot on the floor for these. Lift it if you only want to watch the wheels;
the heading will not change while it is in the air.

## Trim

Do this on open floor with at least 1 m clear in front.

1. Reset trim to 0%.
2. Press `BOTH fwd` and watch the heading tile.
3. If it curves left, use `TRIM +`; if it curves right, use `TRIM -`. The trim is a
   percentage scale on the physical left wheel, in 5% steps, clamped to
   -50% .. +60%.
4. Repeat until a 2-second run drifts less than about 10 degrees.
5. The value is saved in NVS automatically.

If no trim value straightens it, check wheel traction and weight distribution
before changing the firmware.

## OTA over WiFi

```
py -3.13 -m platformio run -e ota -t upload
```

`[env:ota]` uses `mazerunner.local` and the OTA password `mazerunner`. If it prints
`No response from device`, the uploader picked the wrong host interface (common
with VMware/VPN adapters). Run `espota.py` directly with the laptop's WiFi IP:

```
py -3.13 "D:\.platformio\packages\framework-arduinoespressif32\tools\espota.py" ^
  -i <robot-ip> -I <laptop-wifi-ip> -p 3232 -a mazerunner ^
  -f ".pio\build\ota\firmware.bin" -r -d
```

Find the package path with `pio system info`; the core directory may not be under
`%USERPROFILE%`.

## Serial console

USB serial at 115200. Commands start with `!`:

| Command | Action |
|---|---|
| `!P` | one sensor line (F, L, R, heading, balance, invert) |
| `!J` | full `/sensors` JSON |
| `!1` .. `!4` | one-wheel tests, same as the page |
| `!S` | 2 s both-wheel straight test, reports heading change |
| `!T109` | set left trim to 1.09 |
| `!0` | reset trim to 1.000 |
| `!I` | swap the forward/reverse translation direction (saved) |
| `!W` | WiFi scan (drops the STA briefly) |
| `!L` / `!R` | short spin test |
| `!F` / `!B` | 500 ms forward/back burst (blocking, no gyro report) |
| `!A` / `!X` | start autonomous page / stop |
| `!C` | re-zero the gyro |

`!F` and `!B` block the loop, so do not use them to measure heading. Use `!S` or
the web `BOTH fwd` test for that.

## Work in progress

The `ml/` test files are experimental. `ml/test_sim.py` and
`ml/test_train_rl.py` may fail while the teacher policy and CEM trainer are being
reworked; that is not a firmware regression. The drive page, wheel tests and
`/sensors` are the authoritative bench checks.

The voice/laptop path also needs Python packages, vosk and ollama; it is separate
from driving and is not required for these tests.
