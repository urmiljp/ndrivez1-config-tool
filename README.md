# NDrive Z1 config tool

A local web page to set up, calibrate and test an NMotion **NDrive Z1** motor driver from a PC.

This is an independent project. It is not made, endorsed or supported by NMotion.

## Safety first
This program energizes a motor and writes driver settings. It is provided without any warranty.

- **It cannot stop the motor if the USB cable is pulled or the PC freezes.** Be ready to disconnect power.
- Keep the rotor free and keep hands off unless a step asks you to touch it.
- The built-in preset, with its motion limits, is for one small motor. Check it against yours.

## Screenshots
The readings in these pictures are sample values from the test stand-in driver, not measurements of a motor.

**Settings.** The driver's values next to the preset's, with differences highlighted.

![Settings tab with three differences between the driver and the preset highlighted](docs/images/settings.png)

**Calibration.** The result, and what to do next.

![Calibration tab after a calibration that passed](docs/images/calibration.png)

**Confirmation.** Before activating, writing settings or calibrating, the page lists the exact driver calls.

![Activation dialog listing the driver calls and limits, waiting for GO to be typed](docs/images/confirm.png)

**Motion.** The header changes colour while the motor is energized.

![Motion tab with the motor energized and running at 120 degrees per second](docs/images/motion.png)

## What you need
| | |
|---|---|
| Driver | NDrive Z1 with **firmware 0.3.3**. Other firmware can be read but not written. |
| Connection | NLink USB adapter, which appears as `/dev/ttyACM*` or `/dev/ttyUSB*` |
| Computer | Linux, x86_64 |
| Python | 3.10 |
| Vendor SDK | NMotion Transport Library **0.1.8-beta** (not included here) |

No other Python packages are needed.

## Run
```bash
./run.sh
```

Run it from the root of this repository, in a terminal. The first time, it asks to download NMotion's SDK into
`vendor/` (from the [vendor's downloads page](https://nmotion-docs.pages.dev/support/downloads/software)) and
installs it only if the file matches the checksum written in the script. Then it serves `http://127.0.0.1:8765/`
and opens it in the browser. Quit with Ctrl+C.

To install the SDK by hand instead, download `nmotion_transport_python_linux_x86_64_v0-1-8-beta.zip` from that
page and unzip it into `vendor/`.

It needs Python 3.10 and, for the first run, `curl`. It looks for a `.venv*` folder here, then `python3.10`.
If you have neither, one way to get it is `conda create -p ./.venv python=3.10`. To use a particular
interpreter: `PYTHON=/path/to/python3.10 ./run.sh`.

**Serial port:** choose it in the list at the top of the page, which updates when you plug in the NLink. The
tool starts with `/dev/ttyACM0`, or with another port that exists if that one does not. To start with a
particular one: `./run.sh --port /dev/ttyACM1`. If `run.sh` reports "No permission", add yourself to the serial
port group, then log out and in:

```bash
sudo usermod -aG dialout "$USER"
```

Only one program can hold the serial port: disconnect on the page before using the command-line tools, and the
other way round.

## Using it
The top of the page shows the next thing to do, with a button that opens the right tab, and the live readings
(angle, turns, velocity, torque, current, bus, temperature, calibration, state, error).

1. **Connect**, then check the settings table: driver value, profile value, differences highlighted.
2. **Apply profile** (or type new values and **Apply new values**). The dialog lists the exact driver calls.
   Values go to RAM, are read back, and are lost at power-off.
3. **Save to EEPROM** makes them permanent, reboots the driver and checks them again.
4. **Calibration** tab: check the encoder by hand (**Reset turned**, one turn, about 360°), then
   **Calibrate**, then save.
5. **Motion** tab: **Activate**, choose a mode, **Send** (or press Enter in a field). In the position modes,
   **Angle** is 0 to 360°: the motor goes there the short way (at most 180°). Values outside 0 to 360 are
   refused. For full turns use a velocity mode.

**Motion is locked until you have run the three safety probes below** on your own driver.

> **The built-in preset** is for a 5010 360 kV motor (7 pole pairs) on a 4S battery with a **2 Ω brake
> resistor**. Check that yours match before applying it. If anything differs, make your own profile: see
> [Adding a motor](#adding-a-motor).

### Changing the node ID
On the **Settings** tab, type the **New node ID** (0 to 127), press **Change node ID** and type `CHANGE` in the
dialog. The tool sends `setNodeId`, reconnects with the new ID and reads it back; the top of the page shows the
node it is connected to. Then use **Save to EEPROM**, or the old ID returns at power-off. Saving also makes every
other unsaved setting permanent. Update anything else that addresses the old ID, and give each device on a CAN
bus its own ID.

## Safety probes
The probes measure how your driver behaves before the page is allowed to move the motor. Each one energizes
the motor, needs a calibrated driver with saved settings, and asks you to type `go`. Without `--go` a probe
only prints what it would do. The exception is `--verify`, which energizes nothing and only reads the driver.

```bash
./run.sh config_tool/probes/probe_activation.py --go
./run.sh config_tool/probes/probe_torque_cap.py --go       # then power-cycle the driver
./run.sh config_tool/probes/probe_torque_cap.py --verify
./run.sh config_tool/probes/probe_comms_loss.py --go
```

They use the built-in preset and `/dev/ttyACM0` unless you add `--profile <file name without .json>` or
`--port /dev/ttyACM1`.

Results go to `docs/driver_behaviour.json` and `.md`. Read them. If your driver keeps executing commands after
communication is lost, only position moves are unlocked. To unlock velocity and torque modes too, and only
after you have understood that result, set `"persistence_reviewed": true` in the JSON file. After the probes,
or any change to that file, disconnect and connect again on the page.

## What stops the motor
E-STOP, Stop, Esc, Space, hiding or closing the browser tab, 2 s without the page, any failed read, a driver
error, leaving closed loop, more than 5 missed polls, over-speed, over-torque, driver temperature, bus voltage,
quitting the tool. If the driver process dies, the server starts another that sends idle and restores.

**It cannot stop the motor if the USB cable is pulled or the PC freezes.**

## Motion limits
The selected motor preset sets how fast and how hard the **Motion** tab may drive the motor:

```json
"motion": {"max_speed_dps": 1300, "max_torque_nm": 0.08, "velocity_integrator": 3.0}
```

| Field | Meaning |
|---|---|
| `max_speed_dps` | Largest speed command and speed limit, in degrees per second (1 to 3000). In torque mode it is also the speed limit sent to the driver. |
| `max_torque_nm` | Largest torque command. Activation lowers the driver's current limit in RAM to match (`torque × kv / 8.27` amps); it cannot exceed what the motor's current limit gives. |
| `velocity_integrator` | Optional. A stiffer velocity integrator for smooth low speed, used in the velocity modes only, and only while the driver's velocity gain equals the preset's. |

The built-in preset allows 1300 °/s and 0.08 Nm. A preset without a `motion` block gets 360 °/s and 0.08 Nm.

- The page stops the motor above 1.2 × the maximum speed, or 1.5 × the maximum torque.
- **Raise limits in steps**, with the rotor free. A fast motor keeps turning if the cable is pulled, and braking
  from speed returns energy to your supply or brake resistor.
- In torque mode the driver limits torque to `velocity gain × (speed limit − speed)`, so a low maximum speed
  also makes torque mode weak.
- The same for every preset (`config_tool/safety/limits.py`): ±360° per position command (the page never asks
  for more than 180°), 3600 °/s² acceleration, 36000 °/s³ jerk, 90 °/s for holding on activation.

The velocity integrator of the driver stays on, so holding the rotor off target builds up torque (up to the
limit) that is released when you let go. The original current limit and gains are kept in
`logs/config_tool/motion_snapshot.json` until they are confirmed restored, and saving is blocked until then.

## Adding a motor
Copy `config_tool/motor_profiles/builtin/ndrive_z1_5010_360kv.json` (or use **Export profile**), change `name`
and the values, and use **Import profile**. Imports are stored in `config_tool/motor_profiles/user/` (ignored by
git; move a file to `builtin/` to keep it in git). To replace an imported profile, delete its file and restart
the tool. **Export driver settings** makes a new profile file from what is on the driver (type a name first).

- A profile contains values only. The driver calls behind them are fixed in `config_tool/registry.py`.
- Add a `motion` block for the limits you want (see [Motion limits](#motion-limits)).
- `motor`, `calibration`, `motor_encoder`, `dc_bus` and `startup` are required; closed loop at boot is refused.
- `supply` is the battery window used to allow calibration and motion.
- The allowed ranges in `config_tool/registry.py` are sanity bounds chosen for this tool, not datasheet
  ratings. The 25 A current ceiling stays until the driver's rating is confirmed.

## Command-line tools
`calibrate_driver.py` and `setup_driver.py` in `config_tool/driver/` do calibration and a fresh setup without
the page. Add `--help` to see their options, for example `./run.sh config_tool/driver/setup_driver.py --help`.
Without `--go` they only read.

## Layout
The tool is in `config_tool/`.

| Path | Contents |
|---|---|
| `web/` | The page |
| `motor_profiles/` | The built-in preset, and your imported profiles |
| `driver/` | Connection to the driver, calibration and setup |
| `safety/` | Limits, motion watchdog, and the lock that keeps motion off until the probes pass |
| `probes/` | The three safety probes |
| `*.py` | The local web server and the process that owns the driver |

`tests/` holds automated checks of the code. You do not need them to use the tool.

## Development
The tests run without a motor or the vendor SDK: a stand-in driver in `tests/` takes its place. Run them after
changing the code, before trying the change on hardware.

```bash
conda create -p ./.venv python=3.10
./.venv/bin/python -m pip install -r requirements-dev.txt
./.venv/bin/python -m pytest
```

## Not included
Changing the CAN bit rate, firmware flashing, thermistor and output-encoder setup, plots.
Choosing which driver to connect to: the page connects to the single driver it finds on the port.

## License
[MIT](LICENSE).
