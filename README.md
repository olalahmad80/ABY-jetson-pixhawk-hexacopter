# Jetson Nano and Pixhawk hexacopter

Supervised prototype for ArduCopter with GPS and a downward-facing camera. Incompatible with PX4. Tested with synthetic images and mock telemetry only. No actual SITL, Jetson or flight test has been performed.

## Mission

After pilot arming, the aircraft climbs to the selected altitude and travels 10 metres along its initial heading. Three consecutive camera frames showing a white H trigger an early LAND request. The aircraft lands at its current location without centering over the marker.

- [Mission and camera detector](mission.py)
- [Unit tests](test_mission.py)

## Offline animation

![Two simulated flights showing normal and early landing](preview.gif)

The upper flight reaches the 10 m goal within the controller's 15 cm tolerance. The lower flight confirms a marker at 6 m and brakes during descent. The H detector runs on generated downward camera views. The simulation shares the forward controller and detector with mission.py. It models acceleration and braking with simple limits, without wind, attitude dynamics, GPS errors, or autopilot hardware. This demonstration cannot validate flight safety.

To regenerate the MP4, install the development dependencies below and FFmpeg with libx264 on your PATH. Run these commands from the repository folder. The output file is overwritten on each run.

```bash
python simulate.py
python simulate.py --pad 8 --output pad8.mp4
```

Playback runs at twice simulated speed. Choose a marker position from 2 to 9 metres. The simulation opens no hardware connections.

## Run tests on a development computer

Use Python 3.12 in a separate virtual environment. These tests use generated images and mock MAVLink messages. They require no aircraft or camera. GitHub Actions runs the same tests on pushes and pull requests.

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements-test.txt
python -m unittest -v
```

## Jetson Nano setup

Use a JetPack-compatible Python 3 environment with OpenCV, NumPy, pyserial and pymavlink. For example, on Ubuntu with compatible system Python packages run

    sudo apt install python3-opencv python3-numpy python3-pip
    python3 -m pip install --user -r requirements.txt
    python3 -m unittest -v

Older Nano images may require versions compatible with their Python or a newer compatible environment. Use the Jetson build of OpenCV for CSI cameras. Supply a camera index or a tested GStreamer pipeline ending in appsink with drop=true max-buffers=1 via --camera.

Connect a dedicated MAVLink 2 serial port to the Jetson. For UART verify 3.3 V logic, cross TX/RX and share ground. Do not feed power through the telemetry cable. Check serial console conflicts, user permissions, baud rate and the actual device name. Use an independent RC control link and ground station.

## Camera bench test

With propellers removed run

    python3 mission.py --camera 0

This opens no flight link. Test at flight height and in sunlight, shadow and motion. Use a white capital H on a dark field, optionally inside a separate white ring. The reference H is 48 units wide by 60 high with 10-unit strokes. The whole H must be in view, at least 30 pixels across. Adjust sees_h for your images. Three consecutive positive frames trigger LAND during ascent or travel. Keep the takeoff area free of H signs. Check false positives on the full route. The detector cannot verify a clear landing site, distinguish all lookalikes or detect a camera replaying frozen frames.

## Simulation first

With all real vehicles disconnected, use ArduPilot SITL from an ArduPilot checkout with simulation prerequisites installed. In ArduCopter run

    sim_vehicle.py -v ArduCopter -f hexa --console --map

Use MAVProxy's default UDP output to localhost port 14550. Wait for GPS and EKF readiness and enter `mode guided` in MAVProxy. On the same machine use a webcam pointing at a dark background.

    python3 mission.py --fly --link udpin:127.0.0.1:14550 --altitude 3 --camera 0

Only after READY, enter `arm throttle` in MAVProxy. Arming triggers automatic takeoff. Test once without a sign, then show an H during the flight. Verify distance and LAND in logs. Separately test camera failure, RC mode takeover and connection loss. The simulated camera is independent of the simulated vehicle.

## Hardware commissioning

Have a qualified pilot verify the hex frame, motor order, calibration, GPS, EKF, home position, heading, battery, geofence, LAND behavior and independent RC takeover. Keep arming checks enabled. Configure and test autopilot failsafes for RC, battery, companion process and link loss. The script sends GCS heartbeats as system 254. Check the autopilot's monitored GCS ID and timeout, including interactions with other stations. A dead process or broken link cannot send LAND. Mode changes are observed via heartbeat and may be delayed. The pilot must be ready to take over and confirm disarming, including after errors or a failed takeoff.

Use an authorized, flat, obstacle-free area with no people and safe landing space everywhere along and beyond the route. There is no obstacle avoidance or precision landing. GPS error, wind and braking can move touchdown several metres. Only after validation, adapt this example to your serial port, baud and approved altitude (2–5 m relative to home).

    python3 mission.py --fly --link /dev/ttyTHS1 --baud 57600 --altitude 3 --camera 0

Start disarmed in GUIDED. After READY the pilot has 30 seconds to arm. Check the console for errors before arming. The script requests takeoff, then uses local NED velocity with a 0.75 m/s forward limit along the heading recorded at arming. It requests LAND near 10 m projected displacement from the top of the climb or on confirmed detection, whichever comes first. LAND descends at the current location and can drift. Camera loss, position timeout and route deviations also trigger a LAND attempt while still in GUIDED. A pilot mode change ends guidance. Monitor until safely disarmed.
