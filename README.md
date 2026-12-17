# Skydive4Real 🪂

### Chatting Is All You Need

*Bringing Skydive to Real-World Robotic Manipulation on Linux.*

[中文部署指南](README_CN.md) · [Station configuration](config.example.yaml) · [Component credits](THIRD_PARTY.md)

Skydive4Real puts two camera views and a set of motion controls in a local browser. You can move a UR5e yourself, or let Skydive use the same buttons through [Freefall](https://github.com/colonelpanic8/freefall), an unofficial Linux desktop client. Try the whole pick-and-place sequence in MuJoCo before connecting hardware.

<img src="docs/assets/ur5e-real.gif" width="100%" alt="Front and wrist views of a UR5e placing a radish in a white tray">

The front camera (left) and wrist camera (right) show a **real UR5e** picking up a radish and placing it in the white tray. The footage plays at **4× speed**.

## Try it in simulation

Use Linux x86_64 with Python 3.11 including `venv` and `ensurepip`, Git, curl, tar, sha256sum, OpenCV's graphical dependencies and a WebGL browser.

```bash
git clone https://github.com/FreePolaris/Skydive4Real.git
cd Skydive4Real
bash install.sh
bash start.sh sim
```

Open [127.0.0.1:18764](http://127.0.0.1:18764) on the same computer. Wait for **Ready**. Choose a step size, jog along X, Y or Z, or select **Rotate** to turn the gripper around the tool Z axis. **Reset scene** restores the layout. Press Ctrl+C in the terminal to exit.

The installer downloads pinned dependencies from PyPI and GitHub, creates `.venv/`, copies [the template](config.example.yaml) to `config.yaml` on first use and runs local checks. It preserves existing station settings. Set `PYTHON=/path/to/python3.11` if needed. After installation the simulations run offline without an account. To skip the optional Freefall download, copy the template to `config.yaml` before installation and set `skydive.enabled` to `false`.

![Two simulated camera views of a UR5e picking up a cube and placing it in a tray](docs/assets/ur5e-sim.gif)

*UR5e simulation. A browser script clicks the controls in 10 mm steps. The clip shows completed steps at an accelerated pace. No live robot or online agent was involved.*

## How control works

```mermaid
flowchart LR
    User["Text or voice"] --> F["Freefall desktop bar"]
    F -->|"Selected display"| D["Skydive"]
    D -->|"Mouse and keyboard"| F
    F -->|"Linux input"| C["Browser console"]
    C -->|"Visible on desktop"| F
    C <-->|"Commands and feedback"| S["Local Python server"]
    S <--> M["MuJoCo simulation"]
    S <--> R["UR5e, Robotiq and RealSense"]
```

Each server runs one mode. The default address is `127.0.0.1`. The console works independently of Freefall.

| Run from the project directory | Port | What it does |
| --- | --- | --- |
| `bash start.sh sim` | 18764 | Builds a UR5e scene from the station configuration. |
| `bash start.sh panda` | 18765 | Opens the standalone Panda demo. |
| `bash start.sh replay` | 18766 | Plays a local recording and logs clicks. Supply a recording first. |
| `bash start.sh observe` | 18767 | Reads the real cameras and device feedback without commanding motion. |
| `bash start.sh supervised` | 18768 | Requires confirmation in an interactive terminal for each physical action. |
| `bash start.sh direct` | 18769 | **Live hardware.** Startup can move the gripper. Clicks execute without individual confirmation. |

## Connect Skydive

**Connecting Freefall shares a desktop display and allows system mouse and keyboard input.** Use a dedicated desktop, close unrelated windows and hide notifications. An online session uses account quota. Start with the simulator.

1. Keep the console visible. In a second terminal on the same Linux desktop, run `bash freefall.sh panel`.
2. Choose **Sign in** in the bar, or run `bash freefall.sh login` separately. Credentials stay in `.run/state/`.
3. On X11, put the console on the primary display. On Wayland, follow the desktop capture prompt. For voice, enable the microphone before **Connect**. Voice requires `pacat` and PulseAudio or PipeWire-Pulse. To add voice to a text session, enable the microphone and reconnect.
4. Click **Connect** and describe a task. For the default simulation, try “Move the cube into the tray and release it.” The client sees the visible desktop. This project adds no background task prompt. The planner, microphone and wake word start disabled by default.

**The two Stop buttons act independently.** Freefall's **Stop** ends the sharing session. A command already sent to hardware may continue. The console's **Stop** or **Esc** with page focus requests a robot stop and locks the live session. Desktop sharing stays active until you disconnect Freefall.

## Configure a station

Edit `config.yaml` and restart the service. To use a second profile, run `bash start.sh sim --config profiles/station.yaml`. The profile path is relative to the invoking directory. Asset and log paths inside YAML are relative to the project root.

### Simulation

Change the `simulation` section to try another scene.

```yaml
simulation:
  scene: kitchen
  objects: [carrot, bowl]
  randomize: true
  seed: 42
  table:
    size: [1.45, 1.15]
  cameras: {front: auto, wrist: auto}
```

Available scenes are `pick_place`, `kitchen`, `sorting`, `stacking`, `empty` and `custom`. Choose up to six objects from `cube`, `cylinder`, `carrot`, `bowl` and `tray`. Use **New layout** to resample. Auto cameras use matching calibration when available and fall back to virtual views. The generated files are under `logs/<session>/generated/`.

The simulator uses approximate finger geometry and simplified physics. It omits robot self-collision. Check reach, clearance and grasp geometry separately on the installed station.

### Real hardware

The supported setup uses a UR5e, a Robotiq 2F-85 over Modbus and two RealSense cameras. New device protocols require [driver and station adapters](drivers/README.md).

1. Set `robot.ip`, `gripper.ip` and `gripper.port`. Verify the actual TCP offset against the teach pendant. The template uses metres and a rotation vector in radians. The example offset belongs to the simulation. Additional XYZ bounds are unset by default.
2. Run `bash doctor.sh --cameras`. Match front and wrist roles by quoted serial numbers with `model: auto`, or by unique models such as D455 and D435i. Run `bash start.sh cameras` while the cameras are idle to sample 60 frame pairs. This opens the cameras only. Leave `cameras.directions` null unless you have matching calibration.
3. Start **observe** and verify feedback and camera roles. Exit it before starting a controller. Use one writer per robot. The project lock only coordinates processes sharing the same lock file.
4. Before enabling motion, check the work area, controller limits and access to the physical emergency stop. Keep a trained operator on site. In **supervised** mode, review the action and enter `RUN <code>` within 15 seconds. Enter `NO` or allow the request to expire to cancel.
5. **Direct mode can initialize the gripper at startup and accepts clicks immediately.** Keep the console visible. A hidden tab pauses input. After a stop or connection loss, check the hardware and logs before restarting a locked session. A software stop cannot replace the physical emergency stop.

## Checks and deployment

| Task | Command or location |
| --- | --- |
| Check settings, interfaces and models locally | `bash doctor.sh` |
| Verify installed versions and runtime files offline | `bash install.sh --verify` |
| Override a busy port | `bash start.sh sim --port 18800` |
| Inspect feedback or a disconnect | See `logs/<session>/events.jsonl` for the console and **Log** in Freefall for sharing. |
| Test the browser and simulated devices | Install Node.js 20.11+, npm, Xvfb and xauth, then run `bash install.sh --dev`, `bash check.sh` and `bash demo.sh stop`. |
| Create a source archive and SHA-256 checksum | `bash scripts/package.sh` writes to `dist/`. Local profiles, credentials, recordings, logs and dependencies stay out of the archive. |

To install from an archive, place the checksum next to it and run the following commands in that directory.

```bash
sha256sum -c Skydive4Real-v0.1.0-linux-x86_64.tar.gz.sha256
tar -xzf Skydive4Real-v0.1.0-linux-x86_64.tar.gz
cd Skydive4Real
bash install.sh
bash start.sh sim
```

## Credits and licensing

Thanks to [Freefall](https://github.com/colonelpanic8/freefall) for the Linux client, [skydive-in-robotics](https://github.com/619lyz/skydive-in-robotics) for the Panda demo and rendering assets, and [Universal Robots](https://github.com/UniversalRobots/Universal_Robots_ROS2_Description) for the UR5e meshes. See [component origins and licenses](THIRD_PARTY.md). A project-wide license remains undecided.
