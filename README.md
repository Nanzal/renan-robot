# Team 714 robot code

Command-based RobotPy code for a swerve robot:

- 4 SDS MK5n modules (Kraken X60 driving, Kraken X44 steering, CANcoders)
- Pigeon 2
- Limelight named `limelight`
- Xbox controller on port 0
- Elastic dashboard

It is written for the **2026** control system (roboRIO). The 2027 season uses a new
robot controller (Systemcore), and this code will need updating for it.

## Install (once per computer)

You need **Python 3.14**, the same version that runs on the roboRIO. In this folder:

```
python -m pip install robotpy==2026.2.2
python -m robotpy sync
```

`sync` needs internet. It installs everything listed in `pyproject.toml`, and also
downloads what the roboRIO needs.

## Run the simulation with Elastic

1. Start the simulator:

   ```
   python -m robotpy sim
   ```

2. Open Elastic. In **Settings**, set **IP Address Mode** to **localhost**.
3. The first time, choose **File > Load Layout From Robot** and pick `elastic-layout`.
4. In the simulator's **Robot State** window, click **Teleoperated**. It starts as
   "Disconnected", and the robot ignores the controller until you choose a mode.
5. Click on the simulator window, then drive with the keyboard:

| Keys | Same as on the controller |
| --- | --- |
| W A S D | Left stick (move) |
| Q E | Right stick (turn) |
| F | Left trigger (slow) |
| Z | A (aim at tag) |
| C | X (drive to the center and back) |
| X | B (go to the blue wall and stay) |
| N | Right bumper (lock wheels) |
| B | Left bumper (robot-centric) |
| V | Y (reset heading) |

To use a real Xbox controller, drag it from **System Joysticks** to **Joystick[0]** and
make sure **Map gamepad** is checked.

The simulated Limelight sees the 2026 field's AprilTags, so aiming and position
correction work too. It has no video.

Keys drive "away from your driver station". On the red alliance the robot moves left
on the field picture when you press W.

## Controls

| Button | What it does |
| --- | --- |
| Left stick | Move (relative to the field) |
| Right stick left/right | Turn |
| Left trigger | Slow down; the further you pull, the slower |
| Left bumper (hold) | "Forward" means the front of the robot |
| A (hold) | Turn to face the AprilTag; you still control the movement |
| X (hold) | Drive to the center of the field, then back to where you pressed it. Release to stop |
| B (hold) | Go to the middle of the blue side's boundary (x = 0, y = 4) and stay there |
| Right bumper (hold) | Lock the wheels in an X |
| Y (or Start) | The direction the robot is facing becomes "forward" |

The **Speed Limit** slider in Elastic starts at 50%.

**Careful with X and B:** the robot drives by itself, up to 2 m/s, in a straight line. It does
not avoid anything, including the hubs. The slider doesn't change its speed. They only
work after the Limelight has seen an AprilTag, and they trust the position on the Elastic
map, so check that the map is right before you press them.

## Before the first drive

Put the robot on blocks with the wheels off the ground, and keep a hand near the
disable button (Enter, or Space for emergency stop).

### 1. Confirm these values in `constants.py`

They weren't on the builds team's sheet, or the sheet is unclear.

| Constant | Now | How to check |
| --- | --- | --- |
| `TRACK_WIDTH_M`, `WHEELBASE_M` | 11.5 in | Measure from wheel center to wheel center. If 11.5 in is from the **robot's center** to the wheel, use 23 in |
| `DRIVE_PINION_TEETH` | 14 (R2) | Count the teeth on the drive motor's gear: 12, 14 or 16 |

### 2. Check the steering direction

In Elastic's **Setup** tab, turn each wheel by hand counter-clockwise, seen from above.
Its "angle now" must go **up**. If it goes down, change that wheel's
`*_CANCODER_INVERTED`.

Then enable. If a wheel spins and doesn't stop, disable immediately and change that
wheel's `*_STEER_INVERTED`.

### 3. Wheel offsets

The offsets on the sheet are rounded, and wheels must be within about a degree.

1. With the robot disabled, point all the wheels straight ahead, with the bevel gears all
   facing the **left** side of the robot. Use a long straight bar to line them up.
2. Copy each **OFFSET** number from the **Setup** tab into the matching
   `*_STEER_OFFSET` in `constants.py`, like `math.radians(-31.4)`.
3. Deploy again. With the wheels still straight, every "angle now" should be close to 0.

If the wheels are stiff to turn by hand, set the steering motors to Coast in Tuner X.

### 4. Check the driving direction

Push the left stick forward a little. All the wheels should roll forward. If one rolls
backward, its offset is wrong by 180 degrees: turn that wheel around and repeat step 3.
If **all** of them roll backward, do the same for all four.

### 5. Set up the Limelight

Open `http://limelight.local:5801`, then:

- Set the name to `limelight`.
- Make an AprilTag pipeline.
- Enter where the camera sits on the robot.

The field position will be wrong until the camera's position is entered. You can turn
**Use Vision** off in Elastic until then.

## Deploy to the robot

Connect to the robot's Wi-Fi or USB, then:

```
python -m robotpy deploy
```

This runs the tests first. In Elastic, set **IP Address Mode** back to
**Driver Station**.

## At a match

Place the robot facing **away** from your driver station. The code assumes this when it
learns which alliance you are on. If "forward" is ever wrong, point the robot away from
the driver and press **Y**.

Choose the autonomous routine in Elastic's **Autonomous** tab. If you don't choose one,
the robot runs **Stay at Blue Wall**: it waits until it sees an AprilTag, then drives to
x = 0, y = 4 and stays there, the same as the B button. Choose **Do Nothing** if the
robot must not move.

## Where things are

| File | What's inside |
| --- | --- |
| `constants.py` | All the numbers: IDs, sizes, speeds, tuning |
| `robotcontainer.py` | Which button does what |
| `subsystems/drivetrain.py` | Swerve drive and Pigeon |
| `subsystems/limelight.py` | Camera |
| `subsystems/limelight_sim.py` | Pretend camera for the simulation |
| `commands/drive_commands.py` | Driving, aiming, driving to a position |
| `commands/autos.py` | Autonomous routines |
| `dashboard.py` | Everything sent to Elastic |
| `deploy/elastic-layout.json` | The Elastic layout |
| `tests/robot_test.py` | Tests: `python -m robotpy test` |
