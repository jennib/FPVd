# FPVd · South Field

Run **`build\Release\FPVd-Flight.exe`** on Windows. This is an experimental
five-inch quad with a native controller, a Direct3D 11 practice field and
five gates. The [plan](FPVd-Plan.txt) describes the longer-term goals.

## First flight

Press **Space**, hold **W** for about half a second and release it. The
trainer settles into a hover. Use the **up arrow** to fly forward, then
release it to brake. Go through the orange gates in order. They count on
forward crossings along the course. The fifth completes the course and
leaves you free to fly. **R** puts you back on the launch pad.

| Key | Flight controls |
|---|---|
| Space | Start, pause or resume. Losing focus pauses flight. |
| W / S | Trainer climb or descend. Acro increases or decreases throttle. |
| A / D | Yaw left or right |
| Arrows | Pitch forward / back and roll left / right |
| R | Reset to the pad and clear unsaved telemetry |
| M | While on the start screen, toggle keyboard Trainer and Acro |
| H | Set approximate level hover throttle in keyboard Acro |
| Tab | While on the start screen, cycle through USB controllers and keyboard |
| [ / ] and - / + | Adjust camera tilt and horizontal field of view |
| V | Mute or unmute the motors |
| Page Up / Page Down | Unmute and adjust motor volume in 10% steps |
| F1 / F3 | Pause for help / toggle live inputs, rates, motors and scheduling |
| F4 | At the start screen, edit Acro rates and expo |
| F5 | Pause and save up to 60 seconds of telemetry, including after a crash |
| G / P | At the start screen, toggle ground effect / propwash independently |
| F2 | At the start screen, cycle through calm, steady wind and gusts |
| , / . | Rotate the wind direction in 45° steps before starting |
| N | Select the next repeatable gust pattern before starting |
| F6 | At the start screen, fly a three-second automated drop and recovery |
| Esc | Exit |

Trainer commands velocity and actively brakes. Acro commands body rates,
with no automatic leveling or altitude hold. Start Acro at zero throttle.
The native mixer can raise collective to maintain attitude control.

### Acro rates

Press **F4** before starting. **Tab** cycles through roll, pitch and yaw.
Use **Up / Down** to select a field and **Left / Right** to adjust it.
Hold **Shift** for ten times the step size. You can also click the axis
tabs, adjustment arrows and footer controls. **Enter** saves all three axes,
**Esc** cancels and **Backspace** previews the defaults for all axes.
On keyboard, press **M** to switch from Trainer to Acro before starting.
Radio input uses Acro automatically.

| Setting | Default | Effect |
|---|---:|---|
| Center sensitivity | 70 °/s | Slope of the curve around center stick |
| Max rate | 670 °/s | Requested rotation at full stick |
| Expo | 0% | Higher values soften the midrange while keeping the endpoints |

This uses the [Actual Rates curve](https://github.com/betaflight/betaflight/blob/4.5.2/src/main/fc/rc.c#L192-L201)
and [defaults](https://github.com/betaflight/betaflight/blob/4.5.2/src/main/fc/controlrate_profile.c#L38-L54)
from Betaflight 4.5.2. It replaces the original linear Acro response.
Trainer is unchanged. FPVd still uses its native controller and mixer.

The graph shows the saved curve in gray and your changes in mint. The
gold marker follows the selected radio axis. With keyboard input it shows
a half-stick example. At half stick the defaults request 185 °/s. Increasing
expo to 50% drops this to about 115 °/s. Keyboard Acro keys use fixed
22% roll and pitch and 32% yaw, so use a radio to try the entire curve.
In flight **F3** shows both requested and measured roll, pitch and yaw.

Settings are stored in `rates.txt` beside the flight executable. Each row
contains center sensitivity, max rate and expo as three integers, in roll,
pitch and yaw order. Rates range from 0 to 2000 in steps of 10, with center
at or below max. Expo ranges from 0 to 100. A zero maximum disables
rotation commands on that axis. Invalid files are ignored as a whole.

### Motor sound

Start with **F6** to hear the drop and recovery. Press **R**, **P**, **F6**
to compare with propwash disabled. Each rotor drives its own tone from
simulated shaft speed. Wake losses add flutter and broadband noise. The
sound assumes three blades and 27,000 RPM at full speed. Those are audio
estimates. The synth has yet to be calibrated against flight recordings.

Volume starts at 40% and survives resets until you exit. Pause, loss of
focus, crashes and reset fade the sound out. **F3** shows the current
level during flight. The simulation sends a single packed snapshot to a
separate Windows audio thread. It keeps running if audio is unavailable.

From the build directory, run `Release\sound_tests.exe --preview` to
write a five-second stereo `motor-preview.wav` without a playback device.
For a silent device check, run this in PowerShell from the build directory.

```powershell
(Start-Process .\Release\FPVd-Flight.exe -ArgumentList '--audio-check' -Wait -PassThru).ExitCode
```

Zero means Windows accepted a buffer on the default output. Exit code 13
means the check timed out.

### Crosswind practice

Start in calm air and press **F6** for a hands-off reference flight. Note
the final sideways drift. Press **R**, **F2**, **F6** to repeat in steady
wind. Repeat that sequence for gusts. The reset key keeps the wind mode,
direction and pattern, then restarts the weather clock. **F5** exports
each run before reset. Try **N** to change the gusts.

The angle is the direction the air **travels toward**, clockwise from
the launch heading. At 0° wind moves down the course. At 90° it blows
to the right of the launch pad. The arrow rotates relative to the
quad's heading. The displayed speed is the local wind, including gusts.
The numeric angle is the configured prevailing direction.

Steady wind is 4 m/s. Gusts add smooth pulses on top of that base,
with a small sideways variation. The pulses move through the field at
6 m/s. Drag is distributed across the four hubs, and old wake segments
drift with the air sampled when emitted. Trainer still regulates velocity
over the ground. In Acro the pilot has to correct drift.

This is a synthetic, horizontal wind field. It does not model shelter,
building turbulence, vertical gusts or live weather. The wind test
executable checks repeatability, opposite directions, friction on the
pad and wake advection. Run it with `build\Release\wind_tests.exe`.

### Compare airflow effects

Press **F6** before starting. A scripted pilot begins 12 m above the field
with slight forward drift, drops throttle and recovers. Your sticks are
ignored during this test. Compare final clearance and peak loss at any
one rotor. Save with **F5**, then press **R**, **P**, **F6** to repeat
with identical commands and the opposite propwash setting. Reset preserves
the two toggles and clears the wake. F3 shows four lift gains and wake
losses in motor order. F5 logs these as fractions, so 0.02 means 2%.

For partial ground effect, the automated test places the quad over each
edge of the same raised slab and checks that the direction of roll reverses.
Run `build\Release\airflow_tests.exe` for the numerical comparisons.

### Radio

Connect in USB joystick mode. Select with **Tab**. Radio always uses Acro.
Use **F3** before starting to check throttle at zero, roll right positive,
pitch forward negative and yaw right positive. Move the sticks to send
a report. Space requires throttle below 8% for the initial start.

By default throttle, roll, pitch and yaw use channels **3 1 2 6** (Z, X, Y,
Rz). Check your actual assignments in Input Lab. To change them, put four
space-separated channel numbers in **radio.txt** beside FPVd-Flight.exe.
Use a minus sign to reverse that axis. For example, `-3 1 2 4` reverses Z
for throttle and puts yaw on Rx. Restart after editing. Changing devices
resets the run. This is strictly simulator input.

### Diagnostics without a server

- **F5** saves `flights\flight-*.csv` beside the executable at 100 Hz plus
  a crash sample. Save before resetting. Position is in meters, forward
  and right from launch. Height is measured at the center of the quad,
  while the HUD shows clearance under its 0.145 m collision radius.
  Positive vertical velocity is down. Angular rates are radians per second.
  Motors 1 to 4 are normalized shaft speeds, front right clockwise in plan
  view. Late steps count scheduler starts at least 1 ms behind the target.
  Wind modes 0, 1 and 2 mean calm, steady and gusts. The CSV includes
  heading, gust seed, forward and right wind components in launch axes,
  and airspeed in meters per second. The last twelve columns record the
  three controller targets in radians per second and the nine Acro
  settings. Trainer uses its own targets regardless of the saved profile.
- For a reproducible check, run the following from the project directory.
  A scripted Trainer pilot uses the same dynamics and course as the
  interactive window. This is a regression check, not measured flight data.

```powershell
.\build\Release\fpvd-flight-check.exe --csv > build\route.csv
```

### What is modeled

The independent 1 ms simulation uses quaternion attitude, rigid-body
inertia, four motor speeds, speed-squared thrust, motor response delays,
torque mixing, directional drag and a simplified battery voltage drop.
Obstacles use swept sphere versus box contact. Hard contact ends flight.
The painted landing pad and distant mountain backdrop are visual features.

Ground effect increases thrust near horizontal surfaces under individual
rotors. It fades with height, tilt and lateral speed. See the [experimental
study of partial ground effect](https://onlinelibrary.wiley.com/doi/10.1155/2017/1823056)
for the phenomenon. Our coefficients are estimates for the prototype.

The experimental CPU wake stores 30 slices of rotor positions, directions
and estimated induced speeds at 10 ms intervals. It moves and spreads each
slice in world space. Reentry reduces thrust independently at each rotor.
The correction is capped at 22% and does not model turbulent breakdown,
vortex ring state or interaction between the wake and obstacles. There is
no added camera shake. These are model comparisons, not calibrated results.

Mass, drag, thrust, inertia and controller parameters are estimates.
Betaflight does not drive flight yet. Individual prop strikes,
geographic scenery and VR remain future work. Display updates
use vertical sync. The desktop prototype does not establish the final
simulator's latency or frame rate.

## Input Lab

Run **`build\Release\FPVd.exe`**. With no controller attached, press **R**,
hold **Space** until the marker turns white, release it, then press **R**
again. Press **P** to replay. The app writes captures beside the executable.
Keep the window focused while recording. Switching away saves the run.

For a radio, connect in USB joystick mode. Use **D** to select its vendor
and product ID. Move a stick to identify the channel, then select its row.
The channels follow HID axes. Assignment, direction and travel depend on
the radio. Values use the device's declared limits, without calibration,
added filtering or a dead zone. An unsupported channel stays at zero.

| Key | Action |
|---|---|
| D | Cycle through detected controllers and keyboard test mode |
| 1–8 | Select the axis that switches the black/white marker at +50% |
| Space | Apply a full positive pulse in keyboard mode |
| R | Start recording or stop and save |
| P | Replay the most recent capture at original speed or stop playback |
| O | Open a saved input CSV for playback |
| B | Check the local Betaflight endpoint once |
| C | Clear live timing statistics |

### Timing and files

The marker is a reference for external measurement. **To blit** measures
time from dispatch of the latest input message to return from the Windows
GDI copy. It excludes the radio, USB transport, Windows input queue,
compositor and display scanout. A low reading cannot establish the
stick-to-screen latency target. Film the physical stick and marker together
with a high-speed camera and compare the same threshold crossing. Record
the display refresh rate and camera frame interval with those results.

- The live P50 and P99 are nearest-rank percentiles over the last 2,048
  input-driven paints. Inputs / paints shows how often input was combined.
  Multiple reports in a single Windows message share a timestamp.
- Mean HID rate counts decoded reports over the interval from first to
  last report. A device may send reports only when its state changes.
- Each run saves two files in `captures\`. The input CSV carries elapsed
  microseconds and eight axes from -1000 to +1000. The first and last
  rows preserve the start state and duration. Runs stop at five minutes
  or 600,000 rows. Replay selects the latest sample due on each update,
  so a pulse shorter than a refresh can be invisible. Select the same
  marker axis when opening an old capture.
- The companion `.frames.csv` records the last dispatch time, software
  delay in microseconds, number of reports combined, axis and marker
  state for each input-driven paint. Use the input CSV for replay.

### Check Betaflight

Start a local [Betaflight SITL](https://betaflight.com/docs/development/SITL)
instance and free its raw MSP UART endpoint from other clients. Press **B**
or run `build\Release\fpvd-probe.exe 5761`. The CLI accepts a different
loopback TCP port. Use the raw serial stream, not the WebSocket proxy.

The probe requests API version, firmware identity and firmware version.
It checks MSP v1 frames and requires the BTFL identifier. It sends no
settings, arm or motor commands. A successful reply confirms the endpoint
speaks Betaflight MSP. It does not demonstrate a running flight loop or
tuning support. The program neither installs nor launches firmware.

## Build and test

Use a Windows x64 developer machine with CMake 3.23 or newer, a C++20
compiler, Windows SDK and Python 3 for the loopback test. The local build
uses Visual Studio 2026 with CMake 4.4. No package downloads are needed.

```powershell
cmake -S . -B build -A x64
cmake --build build --config Release
ctest --test-dir build -C Release --output-on-failure
```

Close the relevant running executable before rebuilding in the same
folder. Tests include assisted flight through all five gates, hover,
coasting, rate response, collision checks and a Direct3D software-rendered
frame in `build\flight-smoke.bmp`. Other tests cover input normalization, malformed captures, replay ordering,
timing statistics, hidden-window marker pixels, save/replay, and a simulated
MSP peer with valid, corrupt, wrong-firmware and delayed replies. Window
tests write to `build\Release\test-output\`. The portable capture library
and its tests also build without Windows.
