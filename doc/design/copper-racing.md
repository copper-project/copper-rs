# Copper Racing

**Proposal.** Build a browser time attack where a 1:10 autonomous car races at
the limit of grip. Model predictive contouring control (MPCC) chooses the
line and speed together inside the track boundaries.
Then run the same controller on a physical car. The question
for the driver is simple. How much later could you brake if you could count on
the next command arriving on time?

## Driving the prototype

The first playable slice lives in [examples/cu_racing](../../examples/cu_racing).
From that directory, run `cargo run -r`. From the workspace root, run
`cargo run -r -p cu-racing`. Both open the 3D circuit and a top-down Copper Twin.
The default car follows the borders for one survey lap before handing its measured
reference to the two-second MPCC. Hold **X** to inspect the latest returns and
ICP correspondences near the car. Press **R** to start a fresh session.

The [sensor graph](../../examples/cu_racing/sensors.ron) captures the rolling
Hokuyo scan and VESC feedback. Copper streams them over UDP with forward
error correction, including on loopback. The Twin can also run on a
[separate laptop](../../examples/cu_racing/docs/README.md#run-the-car-and-twin-separately).
It uses generated `LiveReplay` to reconstruct the map, pose and controller
state from the first survey sample. Joining late or losing a record beyond
the repair window requires a fresh survey.

Survey and race are separate [missions](mission-migration.md). At lap closure
the car transfers the brake latch and moves the completed map and pose into
the prepared race graph. The next 4 ms sample starts a new CopperList sequence
at zero. Each mission has its own stream session under the same run ID.
The Twin displays the mission from the session manifest and the start and
stop times from runtime lifecycle records. On race start it transfers its
own reconstructed map.

The survey assumes a 2.4 m corridor, a forward start at the grid and one
crossing of the launch line near the origin per lap. It distributes closure
error along the survey lap and retains its smoothed centerline for localization.
The simulator models rolling acquisition, occlusion and millimeter range
quantization. Reflectivity, bias and packet loss still need hardware validation.

Use `just race` for MPCC or `just pursuit` for pure pursuit. Both run
the same survey with physical borders. After survey closure the Twin shows
the measured reference and, for MPCC, the latest two-second prediction.
Pure pursuit computes a separate closed line at survey closure. It minimizes
changes in direction with a small path length penalty, using 96 projected
iterations at roughly half-meter spacing. A periodic spline keeps offsets
within 50 cm of the measured centerline. The Twin independently reconstructs
this line and draws it in green. The tracker keeps its 4 m/s speed target.

Use `just train` to regenerate the dry skidpad calibration.

Open the resolved [Copper graph](../../examples/cu_racing/copperconfig.ron)
with `just graph` or `just graph pursuit`. The `pursuit` Cargo feature selects
[pursuit.ron](../../examples/cu_racing/pursuit.ron) in place of
[mpcc.ron](../../examples/cu_racing/mpcc.ron). Both branches mark the
driver output for reconstruction. The Twin runs the selected task from
the captured inputs and reads its local state between iterations.

The Twin shows estimated speed against nominal unloaded motor speed, the
reconstructed steering and drive requests, and attitude. Wheel geometry,
delayed steering, estimated body velocity and IMU rates give the lateral
slip angle at each tire. Motor eRPM measures the mean tread speed, so
overspin is a single signed estimate across the drivetrain. Negative values
indicate braking slip. The ratio uses a 1 m/s denominator floor near rest.
The Twin estimates motor current from delayed commands and encoder speed.
It estimates downforce with the nominal shell and wheel loads from IMU
specific force and static moment balance. Body changes in the simulator
are invisible to the Twin. Load estimates are approximate during suspension
transients. The simulator shows surface settings and grip loss.

Lap 1 starts when the survey closes. Forward crossings of the estimated grid line update the
last and best race times. Resetting the session clears all times.

After survey closure, manual driving keeps the sensor stream, localization
and lap timer running. Twin commands and predictions show what the autonomous
driver would do. Only manual input reaches the actuators until Auto resumes.

Press **C** for overhead view or **R** to restart. The optimizer runs
synchronously in the simulator, so slow solves can affect frame pacing.
If navigation or prediction fails after launch, the car brakes until reset.

| Input | Action |
| --- | --- |
| F | Hold for 8× simulation speed. Release to return to 1×. Physics stays at 250 Hz in simulation time. |
| Tab | Toggle manual control. After survey closure, Auto resumes in place. During an unfinished survey, returning to Auto starts a new survey at the grid. |
| Left stick horizontal | Progressive steering with 80% cubic expo |
| Right stick vertical | Up for power, center to coast, down to brake |
| A / Z | Build power / braking. Tap to trim the request. |
| , / . | Build left / right steering. Release to unwind gradually. |
| C | Cycle chase (default), overhead, inspection and hood views. Left/right arrows orbit in inspection. |
| Left drag / wheel | Orbit and zoom around the car. The hood camera pans and changes its field of view. |
| Right click | Restore the current camera preset. |
| V | Cycle the shell, electronics deck and bare chassis with their aerodynamic profiles |
| D | Toggle center differential damping between Soft (default) and Stiff (previous). The selection survives resets. |
| M | Hold for an overhead view of the whole circuit. Driving continues. |
| L | Toggle the translucent driven trail. It uses simulator pose only for display. |
| X | Hold to frame the full MPCC prediction in the Twin. The white arrow shows the current heading and green arrows show predicted headings. Without a prediction, the view follows the car. |
| Backspace | Take manual control and rejoin the nearest section facing forward, or reset on the skidpad |
| P | Take manual control and switch between the circuit and the paved skidpad |
| R | Reset pose, velocities, steering and wheel state on the same surface |
| G | Apply the next grip seed in place. Survey, lap timing and trail continue. |

Use `cargo run -r -- --grip-seed 42` to replay seeded grip losses.
The HUD shows the seed and the largest current loss at a loaded tire.
Omit the option or pass `--grip-seed dry` for uniform asphalt.

The hood camera follows chassis roll, pitch and yaw directly. Its fixed 60°
vertical field of view and 6° downward tilt keep the hood in frame. Compare
the nose direction with the motion of the track during a slide.

### Comparing the controller and keyboard

Check for “Gamepad” on the manual HUD. Each driving axis has a 7% center
dead zone. The right stick stays linear. Left stick steering uses
`0.2x + 0.8x³` after the dead zone. At 25%, 50% and 100% of usable
travel the servo targets 1.5°, 4.8° and 24° respectively. The HUD shows
the steering request after this curve. The test percentages below refer
to that request. Moving either driving axis
takes over both commands. Center both sticks or disconnect to return to
keyboard control. Stick commands bypass the keyboard ramps and use the
same servo, motor and tire dynamics. Compare the requested steering
percentage (positive left) with the actual steering angle on the skidpad.
On Linux the Bevy gamepad backend needs libudev development files to build.

### Power-on circles and the truck shell

Press P for a 50 m square dry skidpad, then press C twice for overhead view. The orange
ring has a 5 m radius. From rest hold A and comma together for six seconds,
reset and repeat with period. The regular track puts the inside tires on
grass during this maneuver. Use the pad to isolate the drivetrain.

The earlier tire law pointed the friction force using small-slip stiffness
even at extreme wheelspin. Sliding tires now transition toward opposing
the actual tread velocity relative to the ground. The blend spans 35% to
100% relative sliding speed, an estimate pending tire measurements. In
the final two seconds of the full-lock test, both directions settled at
about 6.8–6.9 rad/s with Soft. These are simulated results. High power can still
initiate a spin, especially when grip changes under one side of the car.

**Rolling circle test.** On flat dry pavement, hold 25% steering with 40%
power for 0.8 s and 6% power for 2 s. At about 3 m/s step to 75% steering
and full power. With Soft the car reached 53° sideslip after 1.2 s
and 41° at 5.8 m/s after 3 s. The headless test
`rolling_circle_to_full_power` checks both directions at 75%. Use D then R
to compare from the same starting point. Front Fx shows the front share
of summed positive tire forces along each wheel under power, or the
negative forces under braking. This excludes opposing forces and measures
neither shaft torque nor lateral grip.

The default [truck shell](../../examples/cu_racing/src/shell.rs) uses
the supplied side and front photographs as textures and the three-quarter
view as a shape reference. The wheelbase sets the scale. The opposite side,
bed and tailgate are approximations. Confirm rights to the photo assets
before redistributing them.

### Aerodynamics

Press V to compare the three bodies. The HUD shows the active body and
downforce in newtons. Mass, inertia and collision geometry stay fixed at
the loaded robot values to isolate the aerodynamic changes.

The shell uses the [lift equation](https://www.grc.nasa.gov/WWW/k-12/VirtualAero/BottleRocket/airplane/lifteq.html)
with still air at 1.225 kg/m³. Integrating the shell widths gives 0.1399 m²
of plan area. Assume a modest net downward pressure of 5% of dynamic
pressure over that area. The [product description](https://www.rcsuperstore.com/new-traxxas-slash-4x4-brushless-rtr-short-course-truck-w-tsm-tqi-sport/)
claims increased downforce. The coefficient and even the sign of the net
load need measurement. Geometry alone cannot determine either.

The resultant acts at the plan area centroid, about 22 mm aft of the
center of mass. This gives approximately 45% front and 55% rear load
in steady level motion. Avian integrates the pitching moment and suspension
response. Forward speed squared sets the load. Projecting the downward
axis perpendicular to airflow keeps lift from driving the car. The model
omits ground effect, angle-dependent pressure shifts, crosswind and stall.
Reverse and sideways travel produce no modeled downforce.

At 10, 18 and 20 m/s the shell adds 0.43, 1.39 and 1.71 N respectively.
At a held 18 m/s, switching from the deck to the shell increased front
axle load by 0.63 N and rear load by 0.76 N. In a separate coasting turn
from that speed, 10% steering for 300 ms produced 0.746 rad/s yaw with
the shell and 0.738 rad/s with the deck. This is a small effect.

Drag acts at the mass center. A rough 0.043 m² frontal silhouette
(including exposed tires) and assumed drag coefficient of 0.70 give
0.030 m² drag area for the shell. The exposed deck retains its previous
0.034 m² estimate. Removing the deck reduces that estimate to 0.026 m².
Neither exposed configuration gets an assumed vertical force. Compare
coast-down traces and changes in axle load versus speed on each body
before using these estimates for a hardware deployment.

### Keyboard and grip checks

Both axes build from neutral to full in 600 ms and return from full to
neutral in 1 s on release. Pressing the opposite key removes full input
in 80 ms, then builds the other way. Partial travel takes proportionally
less time. When keys overlap the newer press takes priority. A 60 ms
pulse followed by 100 ms off maintains a partial request. The HUD shows
power and brake requests and the actual steering angle. Motor and servo
dynamics still apply after the keyboard mapping.

The [Gym concrete reference](https://f1tenth-gym.readthedocs.io/_/downloads/en/latest/pdf/#page=18)
sets μ to 1.0489. The combined-slip curve now reaches μ times normal
load before falling to 88% in a full slide. Its shape remains an estimate.
The flat skidpad test measured 0.76 g averaged over one second at about
5.5 m/s, 12° steering and 20% power. In a separate recovery test starting
at 10.2 m/s and 13° sideslip, a 100 ms countersteer request followed by
centering left 1.3° of sideslip after 400 ms at 40% power. These fixtures send direct commands, bypassing the keyboard.

### Braking

Z requests braking at the single motor. The same three differentials act
under power and braking. Tire loads, grip and shaft speeds determine how
much braking force each contact delivers. The HUD reports the front share
of longitudinal braking force at the tire patches. Around −100% slip
indicates a locked wheel during forward motion.

**Straight-line braking comparison.** At equal acceleration the distance
scales with speed squared. Divide full-size speeds by √10 for a 1:10
distance comparison. Thus 150 km/h becomes 13.18 m/s and 68 km/h becomes
about 6 m/s. The HUD displays actual RC speed.

| Initial speed | Gym to 6 m/s | Deck to 6 m/s | Shell to 6 m/s | Shell to rest |
| --- | ---: | ---: | ---: | ---: |
| 13.18 m/s | 7.24 m | 9.33 m | 9.41 m | 11.87 m |
| 18 m/s | 15.14 m | 18.44 m | 18.66 m | 21.13 m |
| 20 m/s | 19.14 m | 22.78 m | 23.12 m | 25.58 m |

Run `cargo test -p cu-racing full_brake_distances -- --nocapture` for
both body profiles. Start on level pavement with rolling wheels and zero
motor current, then command full brake immediately. Rest means below
0.05 m/s. The [Gym acceleration constraint](https://github.com/f1tenth/f1tenth_gym/blob/main/gym/f110_gym/envs/dynamic_models.py#L39-L51)
allows 9.51 m/s² braking over this interval. Its high-speed power reduction
applies only to acceleration. The simulator now limits motor braking to
64 A and shaft braking power to 550 W. This moves the onset of power
limiting from 7.9 to 18.4 m/s of equivalent tread speed. The previous
60 A and 222 W assumptions gave long high-speed stops. In the 2° sideslip
test, 65 A exceeded 50% peak wheel slip. At 72 A the turn-in test also
lost lateral authority. The selected limits still allow wheel lock and
use the same motor and differentials as before.

These estimates describe the simulator only. Shaft power does not
account for conversion losses, battery charge acceptance or temperature.
The [VESC setup guide](https://vesc-project.com/node/180) distinguishes
motor and battery limits. Measure both and log actual speed during stops
before treating these results as physical car performance.

**Combined braking and cornering.** The old square-root law kept increasing
cornering stiffness as the outside front loaded up. In a 10.6 m/s turn
with Soft, the inside rear reached 119% braking slip after 0.5 s while
the car rotated. Straight-line runs averaged 0.79 g on launch over 0.8 s
and reached about 0.71 g under braking. Coasting through the turn still
produced about 0.80 g lateral acceleration at 0.6 s.

The revised model uses the [Pacejka cornering stiffness load curve](https://www.kesterbroatch.com/assets/racing-simulator/Laptime-Simulator.pdf#page=71)
normalized to the Gym coefficients at static load. The estimated stiffness
peak is 9 N per tire. Front differential damping increased from 1.6 to
2.4 N·s/m to limit left-right speed differences. Rear damping stays at
0.8 N·s/m. Peak friction and center settings are unchanged.
These are simulation choices. Measure tire force versus slip angle under
several loads and differential torque versus speed before hardware use.

Hold 25% steering (6°) for 100 ms before braking and keep steering fixed.
With the shell, Soft and full brake, peak sideslip was 13.8° and sideslip
at 0.6 s was 5.1°. At 60% brake these were 14.8° and 9.7°. The regression
checks both directions for peak sideslip, lateral acceleration and exit
speed. With the exposed deck at 40% steering and 60% brake the car still reached 79° sideslip
in one second. Repeat this case when refining the tire and differential fits.

### Where to resume

1. **Drive the lap.** Start at the checkered line. The signs show the turn
   number and distance to its modeled apex in meters. The labels **15**,
   **10** and **5** omit the unit. Short approaches omit
   boards that would overlap the previous corner. T8 covers the Corkscrew
   pair. The boards give distances only. Braking points depend on speed.
2. **Check the crest.** Follow the uphill straight past T6 through T7,
   then turn left at T8 and right at T8A. Use Backspace to repeat a section
   and R for the grid. Falling below the circuit returns the car to the
   nearest section. P still switches to the isolated dry skidpad.
3. **Tune from observations.** [car.rs](../../examples/cu_racing/src/car.rs)
   applies four spring-damper and combined-slip tire forces at Avian ray
   hits. The chassis runs at 250 Hz with two solver substeps and 16 tread
   speed updates per wheel per tick. Front steering uses Ackermann geometry.
   The HUD shows world-relative roll and pitch, body sideslip, normal loads
   in newtons and longitudinal slip percentages. Slip uses a 1 m/s speed
   floor near rest. A positive slip indicates overspeed in forward travel.
4. **Validate before automation.** [tests.rs](../../examples/cu_racing/src/tests.rs)
   checks static equilibrium, launch and braking, cornering, crest unloading,
   landing recovery, descent dimensions and the lap seam. Next, compare measured stopping
   distances and steering ramps with the Gym reference, then repeat against
   recordings from a loaded physical car. Keep these fixtures when adding
   the baseline tracker and actuator queue.

### Straight jump regression

The original synthetic two-hairpin circuit remains a headless test fixture.
The fixture holds A from the grid. The car crosses the curbs and grass
on the way down. The suspension rays read individual surface materials.
The chassis contacts one welded Avian mesh with internal edge correction
across all materials. This prevents the underside from catching on triangle
edges when the suspension bottoms out. The original landing lost over
10 m/s of forward speed in a single 4 ms tick.

Run `cargo test -p cu-racing straight_crest_jump_lands_and_recovers`.
The test follows the jump through all four wheels unloading, touchdown and
recovery 34 m down the starting direction. With the original immediate full-power request, the car also landed upright in
headless simulation sweeps at lateral offsets of ±0.3, ±0.6 and ±0.9 m.

### Hardware target and calibration

The [current RoboRacer Core Kit](https://orders.ambimat.com/product/roboracer-core-kit/)
uses a Slash 4×4 Brushless 68454-4 with one V3200 motor, VESC 6 MkVI,
Jetson Orin Nano Super and Hokuyo lidar. The procedural
[car model](../../examples/cu_racing/src/model.rs) approximates the chassis
from the supplied overhead photo and the [F1TENTH deck layout](https://f1tenth.readthedocs.io/en/ros1/getting_started/build_car/upper_level_chassis.html).
It is suitable for visual inspection. Sensor poses, component clearances
and the simplified chassis collision box need physical measurements.

[drivetrain.rs](../../examples/cu_racing/src/drivetrain.rs) uses the
[68454-4 gearing and tire reference](https://www.rctunelab.com/vehicles/traxxas-slash-4x4-brushless)
with 18/54 teeth, 37/13 axle reduction and 109.2 mm tire diameter.
Motor speed follows the four-wheel average through the reduction.
Three viscously damped differential modes allow wheel speed differences
across axles and left to right. Braking acts on the motor.
Soft and Stiff use effective center damping of 4 and 32 N·s/m respectively
in tread-speed coordinates. Both are estimates. The [68454-4 parts list](https://www.rcflight.se/pdf/pdf.aspx?a07=9521)
lists a 500K center assembly. Fluid grade alone cannot determine torque
versus axle speed difference. The [Gym single-track model](https://github.com/f1tenth/f1tenth_gym/blob/main/gym/f110_gym/envs/dynamic_models.py#L109-L160)
takes longitudinal acceleration and steering rate directly. It has no
individual wheel speeds or center torque to fit. Measure the installed
center drive under load before choosing a hardware baseline.

In the simulation graph, `Imu`, `Shaft` and `Actuators` are Copper simulation
endpoints. On the reference vehicle the Jetson talks to the
[VESC over USB](https://f1tenth.readthedocs.io/en/main/getting_started/firmware/firmware_vesc.html).
The VESC drives the brushless motor and supplies the steering signal on its
PPM port. It also reports [IMU data](https://f1tenth.readthedocs.io/en/main/getting_started/driving/drive_autonomous.html)
and [motor ERPM for odometry](https://f1tenth.readthedocs.io/en/main/getting_started/driving/drive_calib_odom.html).
No separate Jetson encoder pins are needed for this estimate.

The [VESC bridge](../../components/bridges/cu_vesc) owns a nonblocking
[serial resource](../../components/libs/cu_serial). The simulator overrides its
channels directly. Use the [read-only bench](../../examples/cu_racing/docs/README.md)
for USB bring-up. Calibrate steering center, limits, ERPM
conversion and motor braking. The simulator's normalized pedal represents
drive or braking effort. Sending it as a velocity setpoint would change
the plant the controller predicts.

The HUD reports modeled phase current and mechanical RPM. The
[F1TENTH stack](https://github.com/f1tenth/f1tenth_system/blob/foxy-devel/f1tenth_stack/config/vesc.yaml)
uses electrical RPM and a calibrated steering servo position.

The [Gym reference](f1tenth-gym.json) still supplies the 330.2 mm wheelbase,
mass, center of mass, yaw inertia, cornering coefficients, dry friction and
drive envelope. Verify the following on the loaded car before deployment.

| Estimate in this simulation | Measurement needed |
| --- | --- |
| 254 mm track, zero front toe, 2.5° toe-in per rear wheel from a [related Slash variant](https://traxxas.com/media/productattach/C-68386-4/2/68386-4-OM-EN-R00.pdf#page=23) | Measure loaded geometry, toe and rolling radius on the exact chassis |
| 640 N/m springs, 24 N·s/m dampers, pitch/roll inertias 0.041/0.019 kg·m² | Corner weights, ride height, bounce and roll response |
| 24 ms steering and 18 ms motor response, 64 A brake current and 550 W shaft braking power limits | Log step responses, current limits, motor pole pairs and servo travel. These values are simulation assumptions only. |
| 0.075 kg equivalent wheel mass, rotor inertia 0.000009 kg·m², differential damping, rolling and aerodynamic drag | Coast-down, wheel spin and split-grip tests |
| Combined-slip saturation, 9 N peak cornering stiffness load, grass friction 0.48 | Repeat fixed-radius, steering ramp and braking maneuvers on measured surfaces |

**Deck regression result.** In the flat-road braking fixture, both runs enter at
about 10.6 m/s longitudinal speed and 2° sideslip. Changing only rear alignment
at brake application with Soft gave 1.03° peak absolute yaw with zero toe and 1.30°
with 2.5° per side. The test bounds both below 2° since toe no longer reduces peak yaw in this case. The result
does not establish real stopping performance. Next, collect and compare
time-aligned wheel speed, motor current, IMU and steering traces. The 1 kHz
target below remains a separate benchmark.

## The lap

Open in hood view approaching the blind crest at Laguna Seca. The car
commits to the Corkscrew, drops through the left-right and accelerates
toward Rainey Curve. Show the braking point, tire slip and lap delta.
Let the visitor turn up aggression, then inject a delay just before turn-in.

Draw a translucent car at the predicted pose when the command takes effect.
Connect it to the pose at measurement time. At 20 m/s, a 10 ms delay costs
20 cm of travel even before accounting for brake response. Show the actual
distance once the command lands. Let visitors compare a fixed delay with
bursty jitter at the same mean delay.

Pause on the first excursion or supervisor intervention. One scrubber links
three views of that moment.

- **Chase** shows the car, ghost lap and sector times.
- **Engineering** overlays sensor observations, predicted path, grip limits
  and braking envelope on the track.
- **Runtime** follows the observation from its time of validity through task
  execution to actuation. Mark stale inputs and missed deadlines separately.

Click a task to inspect its typed inputs, output, RON wiring and Rust source.
Make changing one braking margin and racing the previous lap the first tutorial.

## Flagship circuit — Laguna Seca at 1:10

The native demo now uses [laguna.rs](../../examples/cu_racing/src/laguna.rs)
for a continuous 360.17 m lap through T1–T11 including T8A. The hand-built
Bézier plan uses the [Laguna Seca diagram](https://commons.wikimedia.org/wiki/File:Laguna_Seca.svg)
as a visual reference. The [raceway's published dimensions](https://weathertechraceway.com/pages/track-information)
constrain lap length and the Corkscrew. The rest of the vertical profile,
individual radii and curb placement are estimates. For manual driving,
the pavement is deliberately widened from 1.30 m to 2.00 m, about 6.5
truck widths. Both edge lines and distance boards moved 35 cm outward.
The centerline, grades and braking distances are unchanged.
The model has no banking. Use surveyed geometry for physical trials.

[track.rs](../../examples/cu_racing/src/track.rs) samples the lap at about
10 cm intervals. Eight strips across the asphalt keep the steeper inner
edge of a downhill turn from changing the centerline normal. Curbs rise
4–8 mm beside white limits. The grass extends to 2 m from the centerline
and tapers to 1.65 m inside tight bends to prevent overlapping triangles.
[neighborhood.rs](../../examples/cu_racing/src/neighborhood.rs) adds visual
scenery outside the racing surface. Full-size houses, garden fences, trees,
a 76 cm patio table and chairs establish the RC scale. Scenery and boards
have no collision shapes. The streetscape is fictional.

Headless checks cover lap closure, turn direction, shoulder geometry, drops,
board distances, recovery on the hill and Avian rays at the center and
2 cm inside both asphalt edges at all 3,602 sections.

| Feature | Full size | Simulation |
| --- | ---: | ---: |
| Lap length | 2.238 miles | 360.17 m |
| Turn 8 entry through 8A exit | 450 ft | 13.72 m |
| Drop over that section | 59 ft | 1.80 m |

Scale all three axes uniformly to preserve grade and banking. Keep gravity
and car parameters in SI units. Derive speed from the model and available
grip. A scaled track does not imply a scaled lap time.

### Next step for surveyed geometry

1. Check [USGS elevation coverage](https://www.usgs.gov/the-national-map-data-delivery/gis-data-download)
   and obtain compatible, licensed orthophotography. Record dates, datums,
   resolution, attribution and redistribution terms. Verify point density
   on pavement before promising bank or curb accuracy.
2. Trace both pavement edges from the approach to Turn 8 through Turn 9.
   Register imagery and ground returns in local metric coordinates. Exclude
   bridge decks and vegetation. Fit smooth road cross sections and flag
   inferred elevations or banking. Preserve the crest through smoothing.
3. Derive the driving surface, collision mesh, camera occlusion and visible
   asphalt from the same cross sections. Bake scenery separately at multiple
   detail levels. Render the approach from onboard and trackside cameras
   to check when the downhill exit becomes visible.
4. Use surface distance for progress and the local road frame for MPCC
   errors and clearance. Include gravity along the slope and account for
   bank and crest unloading in available tire force. Test against a flat
   version with identical horizontal geometry, grip and controller settings.
5. Validate the drop, section length and continuity of normals. Log minimum
   tire load, braking point and exit speed. If contact is lost, flag the
   run as outside the bicycle model's validity. Expand to the full circuit
   only after validating this section, then check lap length and seam.

The signature replay freezes just before the crest. Overlay the planned
path from the known map, what the camera can currently see and the predicted
pose when braking takes effect. Race the same approach with delayed vision
to show whether localization uncertainty changes the commitment point.

## Reference car and dynamics

Target the 1:10 Traxxas Slash 4x4 Premium chassis from the
[F1TENTH build guide](https://f1tenth.readthedocs.io/en/ros1/getting_started/build_car/).
Start with the [saved parameter set](f1tenth-gym.json) from
[F1TENTH Gym](https://f1tenth-gym.readthedocs.io/en/stable/customized_usage.html).
These values describe a reference F1TENTH car on concrete. They give a
330.2 mm wheelbase, 3.74 kg mass and 0.04712 kg·m² yaw inertia. The 20 m/s
model limit says nothing about achievable speed on our build.

Use the [single-track equations](https://github.com/f1tenth/f1tenth_gym/blob/main/gym/f110_gym/envs/dynamic_models.py)
as a numerical reference. Compare straight braking, steering ramps and the
low-speed transition against the upstream model before adding tire saturation
and actuator dynamics. The [visual model](https://github.com/f1tenth/f1tenth_simulator/blob/master/racecar.xacro)
is a simple rendering reference. Reconcile its dimensions with the physics.

For hardware, measure the loaded car's mass distribution, steering response,
drive and brake delays and grip. Validate on separate recorded maneuvers.

## Localization and perception

The car starts at the grid with a local origin and forward heading.
During survey it integrates the IMU at 250 Hz and corrects forward speed
from the simulated VESC motor ERPM. Side ranges and a second pair of
forward-looking rays guide it between the walls. When only one side is
visible it assumes half the corridor width. This relies on a known width
and a single crossing of the starting line near the origin per lap.

Survey targets 3 m/s in bends and up to 4 m/s on clear straights.
The shorter of two forward wall ranges at ±12° limits the preview.
Closer central returns shorten it further. The speed planner reserves
3 m of preview and 0.8 m for response delay, then assumes 3 m/s²
deceleration to reach the corner target. Steering demand reduces the
extra speed. These are simulation assumptions pending hardware tests.

After the first closure, both controllers use the same smoothed reference.
The estimator reduces shaft weighting and aligns the rolling scan to
the surveyed walls by point-to-line ICP. The inertial prior constrains
motion along straight walls. Height comes from the surveyed profile.
Losing usable scan updates for over 200 ms latches braking until reset.
The [Hokuyo driver and data sheet](../../components/sources/cu_hokuyo)
describe the physical scanner. Validate the timestamp offset, mounting
transform, range bias and drivetrain calibration before hardware trials.

## Copper graph and simulation

**The driver must work unchanged on the real car.** Only device bindings,
calibration and the external environment change. Keep Bevy, Avian, scoring,
the browser and fault injection outside the driver crate. Only the sensor
models and independent scorer may read plant truth for autonomy tests.
Never pass pose, sideslip, grip, nearest track sample, applied tire forces
or a simulator flag from the plant into the graph. A surveyed map is allowed.
The car must estimate its own location on it.

```text
Hokuyo + VESC feedback → survey and localization → MPCC or pursuit → VESC drive
```

The harness generates instrument readings with sample times and finite
resolution. It may substitute only source and
sink I/O. Run every perception, estimation, planning and control task in
Copper. Check that identical recorded sensor messages and timing produce
identical commands with the simulator absent. Use new closed-loop runs
when comparing controller performance.

| Proposed message | Fields needed for control and diagnosis |
| --- | --- |
| VehicleState | Estimate time, pose, body velocities, yaw rate, steering, uncertainty, last valid observation time per sensor |
| PlanRequest | Sequence, state snapshot, predicted application time, queued commands, track and limits revisions |
| RacePlan | Request ID, validity interval, timed states and inputs, progress, minimum margins, solver status and iteration count |
| DriveCommand | Tick, consumed plan ID, steering and drive requests, limited outputs, supervisor mode and reason |

Schedule sensor acquisition, delivery and actuator response separately on
robot time. Preserve acquisition time through delays. Propagate a short
history of IMU and wheel updates after each delayed scan correction.
Reject observations outside that history and increase uncertainty during
dropouts. Test wheel slip and stale scans separately. A fresh estimator
timestamp alone cannot establish that localization is current.

## MPCC chooses the racing line

Follow the [Liniger MPCC formulation](https://github.com/alexliniger/MPCC)
as a starting point. The centerline provides coordinates for progress and
clearance. The car can enter wide, clip the apex and use the exit width.
Show the predicted line moving as the available grip or latency changes.

### Track and prediction model

1. Fit a periodic centerline indexed by arc length in meters. Tabulate tangent,
   normal, curvature and left and right widths. Validate the seam and narrow
   sections offline. Project locally around the previous position to avoid
   jumping between adjacent legs of a hairpin.
2. Predict position, heading, longitudinal and lateral velocity, yaw rate and
   steering angle. Add unwrapped virtual progress s. Optimize steering rate,
   motor torque request and virtual progress rate v_s. Model brake and
   motor response, axle wheel speeds, load transfer, combined tire slip and
   front/rear drive coupling. Fit the reduced predictor to measured data. Integrate
   s[k+1] = s[k] + dt * v_s[k]. Wrap only for track lookup.
3. Start the prediction at expected actuation time by propagating the measured
   state through commands already queued. Use a low-speed kinematic model
   transitioning to a dynamic bicycle model. Keep the simulation plant
   independent so tire, grip and delay mismatch appear in tests.
4. Project position error relative to the centerline point at s onto the
   tangent (lag error) and normal (contouring error). Penalize lag strongly
   and bound virtual progress relative to physical motion. A stationary car
   must never earn progress by advancing s alone.

### Objective and constraints

Minimize the sum over the horizon of

```text
dt * (w_contour * contour_error² + w_lag * lag_error²
    + w_slip * (sideslip - beta_ref)² + w_yaw * (yaw_rate - yaw_ref)²
    + input_cost + input_change_cost
    - w_progress * v_s)
```

Start with grip driving. Generate candidate rotation, slide and recovery
references from validated skidpad maneuvers. Bind both references to each
candidate so the solver cannot cancel its penalties by choosing them freely.
Require a feasible exit into the measured recovery region. Select a slide
only if it improves valid sector time including exit. Score deliberate drift
demonstrations separately. The fast stabilizer corrects yaw rate, sideslip
and traction with steering and motor feedback between plans.

Normalize errors by physical scales before tuning weights. Start with a
modest contour penalty so using the full track width is worthwhile. Let the
aggression control adjust progress reward within a tested range. Keep
supervisor thresholds and physical limits independent of this slider.

- Check the swept car footprint against both boundaries, including clearance
  for localization uncertainty and tracking error. Check between knots too.
- Bound steering angle, steering rate, speed, acceleration and braking.
  Constrain combined lateral and longitudinal tire demand using a conservative
  grip estimate. Braking into a corner consumes available lateral force.
- Precompute a conservative speed envelope by propagating braking limits
  backward from upcoming turns. Check terminal speed against this envelope
  and verify a braking continuation. Reject a fast plan that ends just
  before a bend with no room left to slow down.

Score actual laps using ordered gates, track containment and simulated
vehicle pose independently of solver progress. Compare against a geometric
tracker following the centerline with a curvature-based speed profile. Give
both controllers the same sensors, actuator limits and disturbance script.

## Deadline and plan handoff

Treat these rates as experiments. Measure the achievable actuator update
rate separately from the software loop.

| Work | Initial target | Scheduling rule |
| --- | --- | --- |
| Plant, state propagation, stabilizer and supervisor | 4 ms tick initially | Advance without waiting for optimization or rendering |
| MPCC | New request every 20 ms | One active solve, retain only the newest pending request |
| Prediction | 20 intervals of 25 ms | Shift warm starts by elapsed robot time, interpolating between knots |
| Display | Browser refresh | Read completed snapshots, skip frames under load |

The initial 0.5 s horizon covers only 10 m at 20 m/s. The shell needs
23.12 m to reach 6 m/s in the flat braking fixture. Keep the backward speed
envelope and compare against 1.5–2.5 s predictions with closely spaced
early knots and coarser distant knots. Measure solve time and exit speed.
The request period and knot interval differ, so advancing the solver by
one knot per request would cause timing drift.

1. Seed the first solve from the conservative baseline. Shift subsequent
   solutions to the new application time. Reset on a discontinuous pose
   correction, changed track or invalid warm start.
2. Prototype sequential quadratic programming with a capped number of
   linearizations and bounded inner solver iterations. Evaluate native and
   WebAssembly support, numerical stability and workspace needs before
   choosing a solver. Reject nonfinite values and failed solves explicitly.
3. Roll each candidate through the nonlinear prediction model. Check bounds,
   residuals, clearance and braking continuation before publication. Keep
   the best validated candidate if optional refinement runs out of time.
4. Publish a complete versioned plan at a tick boundary. Discard obsolete
   requests and expired results. Sample the plan at expected actuation time
   and correct tracking error with state feedback. PID remains an option
   for low-level speed control.
5. In deterministic simulation, schedule solver work and result delivery by
   tick. On native hardware isolate solving from the fast loop and log the
   actual publication tick. Verify that deliberately blocking the solver
   cannot block the tracker. Benchmark the handoff before choosing a Copper
   execution layout.

### Supervisor behavior

| Condition | Proposed response |
| --- | --- |
| Fresh state and valid plan | Track within independently checked command limits |
| Late or infeasible solve | Continue the prior plan only while its remaining trajectory passes current checks |
| Rising uncertainty or reduced grip | Reduce speed and request a more conservative plan |
| Expired plan, invalid state or lost control authority | Leave racing mode, invoke the platform-specific stop policy and latch the reason |

Recheck freshness, deviation and limits on every fast tick. Require explicit
rearming after a stop. Set thresholds from measured actuation and stopping
tests before physical trials. The software supervisor cannot cover a stalled
runtime or failed actuator. Keep an independent hardware stop path.

## Rewind or race the ghost

| Action | What stays fixed | What to compare |
| --- | --- | --- |
| Verify replay | Same build and target, recorded inputs, robot time and restored task state | Compare steering, drive and supervisor outputs bit for bit each cycle. Report the first differing tick and field. |
| Diagnose a change | Same recorded observations, one controller change | Find the first different decision and inspect its inputs. The recording describes the original lap. |
| Race the ghost | Same starting snapshot, track, seed and scripted disturbances | Simulate each controller with its own vehicle and fresh observations. Overlay white baseline and copper challenger, with time delta at equal track distance. |

Record plan publication, rejection and consumption ticks. First replay the
fast loop using recorded plans. Separately rerun the optimizer from recorded
requests and warm starts, comparing candidate outputs before applying the
recorded publication schedule. Report these checks separately so replaying
a recorded plan cannot hide solver divergence.

For a mid-lap restart, capture estimator history, active plan, solver warm
start, pending requests, supervisor latch, plant state, pending sensor
and actuator events, random generator state and scenario position. Check that
restarting the unchanged simulation reproduces the original finish. Keep wall
clock profiling data out of the equality check.

## Acceptance scenarios

| Scenario | Evidence to save |
| --- | --- |
| Dry hairpin and lap seam | Valid lap, minimum footprint clearance, braking point, sector delta versus baseline, continuous progress |
| Equal mean delay with different jitter | Measurement age, command application distance, missed deadlines and first diverging command |
| Unexpected wet patch | Predicted versus measured slip, grip estimate, intervention tick and track exits |
| Solver stall, infeasible problem and invalid numeric result | Separate reason codes, last accepted plan ID, expiry tick and uninterrupted supervisor trace |
| Sensor faults | Scan age, correspondence count, shaft slip, clearance and braking response |
| Camera dropout during braking | Last camera acquisition time, uncertainty, mode transitions and reproducible stop request |

Keep failed runs in the report. Rank only complete laps within track limits
that pass scenario checks. Show the fastest valid lap alongside completion
rate and lap-time spread over a published seed set.

## Evidence and milestones

### Implemented

- [x] Manual 250 Hz Avian plant and scripted dynamics regressions.
- [x] Both controller graphs use the same simulated sensors and physical
  borders. From the example directory run
  `cargo test -r --bin cu-racing survey_race -- --ignored` and
  `cargo test -r --features pursuit --bin cu-racing survey_race -- --ignored`.
  Each test drives one survey lap and one race lap with a brief manual
  takeover. With Twin enabled
  it checks that captures omit driver outputs, reconstructed commands
  agree each tick and both sides build the same reference.

- [x] Offline line comparison. The simulator and Twin never load this output.
  From `examples/cu_racing/driver`, run
  `cargo run -r --example racing_line > /tmp/racing-line.csv`. The
  [optimizer](../../examples/cu_racing/driver/examples/racing_line.rs)
  updates all 720 lateral offsets together with accelerated projected
  gradient descent. It penalizes heading changes, variation in those
  changes and path length. The survey center defines coordinates and the
  launch position. There is no penalty for staying off center elsewhere.
  Reserve 61 cm of lateral travel on approaches and open the inside to
  90.5 or 94 cm at [surveyed curbs](../../examples/cu_racing/driver/src/curbs.rs).
  Soft clip targets allow a compromise across linked bends. A second pass
  tries smooth changes at three scales around the closed loop. It scores
  flying seconds plus 18 s/m² of squared clip error and 1 s/m² of squared
  grid error. Also charge 0.7 s/rad of absolute heading change and
  1.5 s·m per unit of total curvature variation, including the seam.
  This discourages alternating steering corrections on shallow bends.
  Rotating the input must preserve the solution. Replace the
  survey, curb extents and clip targets together for a different course.

- [x] Compare lines by integrating `2 ds / (v_start + v_end)` across the
  periodic speed profile. The optimizer and driver use the same combined
  force calculation. The offline estimate omits launch, transient tire
  dynamics and controller delay.

### Earlier control experiments

The [pre-cleanup design notes](https://github.com/copper-project/copper-rs/blob/ade3c47c71775cbf6eeb4954d99d1259d2f7bd98/doc/design/copper-racing.md#evidence-and-milestones)
retain the earlier sensor, fixed-map and controller experiments, including
their test commands and timing measurements. Use that revision to reproduce them.

### Rebuilding the skidpad response table

1. Update the shared plant in [car.rs](../../examples/cu_racing/src/car.rs)
   and [drivetrain.rs](../../examples/cu_racing/src/drivetrain.rs) after
   measuring the car. Adjust the grid or horizon in the
   [generator](../../examples/cu_racing/src/build_lut.rs) if needed.
2. From the workspace root run `cargo run -r -p cu-racing --example build-lut`.
   To compare a calibration before replacing the assets, append
   `-- --output-dir target/skidpad-trial`.
3. Run `cargo run -r -p cu-racing --example build-lut -- --check` to
   regenerate in memory and compare all four assets byte for byte.
   Use the same host and toolchain for exact floating-point comparisons.
4. Rebuild the simulator. Rust embeds [skidpad.lut](../../examples/cu_racing/assets/skidpad.lut)
   and its [calibration record](../../examples/cu_racing/assets/skidpad.json)
   plus the two tire curves via `include_bytes!` and `include_str!`.
   Keep all four with the corresponding
   binary for replay.

The target uses the simulator's fixed-step Avian plant and dry flat asphalt.
Each of 6,750 trials starts at settled ride height with zero roll, pitch,
steering and motor current. All four treads initially roll at body forward
speed. Hold the input for 25 ticks (100 ms). The independent variables are
planar speed (1–16 m/s), signed sideslip (±35 degrees), yaw rate (±4 rad/s),
normalized steering and pedal (both ±1). Positive rotation and lateral
motion are leftward. The actuator dynamics run inside the trial. The
navigation queue is outside it.

The 13 outputs are forward and left displacement, yaw change, final body
forward and left speeds, final yaw rate, mean forward, left and yaw
accelerations, and four final tread speeds. Displacement and mean linear
acceleration use the initial frame. The JSON records channel order, units,
grid sizes, physical parameters, BLAKE3 digest and per-channel RMS errors.
On 256 held-out Halton samples the first calibration measured 2.6 mm RMS
position error, 0.0102 rad yaw error, 0.044 m/s forward speed error and
0.196 rad/s yaw rate error after 100 ms.

The simulator holds a [cu-lut](../../components/tasks/cu_lut/README.md)
view into the image. On an embedded target use the same bytes with
`Lut::<5, 13>::from_bytes` or bind a `CuLut` task to a static source.
Lookup uses 32 neighboring nodes and rejects out-of-domain inputs.
No track data enters this campaign. This first table measures responses
from a standardized initial actuator and suspension state. Chaining it
would reset those hidden states at every step. Validate history-dependent
predictions against independent trajectories before using it in live MPCC.

### Which states matter between commands?

Run `cargo run -r -p cu-racing --example build-lut -- --history` after
regenerating the table. This read-only campaign samples 512 pairs of
independent steering and pedal commands using a Halton sequence. Start at
4–14 m/s with up to 25 degrees of sideslip and 3 rad/s of yaw rate in either
direction. After the first 100 ms, use the measured planar velocity and yaw
rate to query the table and restart the plant with selected state retained.
Compare each prediction to the uninterrupted second 100 ms. Six transitions
fell outside the table. All rows use the same 506 accepted transitions.

| State retained on top of planar motion | Position RMS (mm) | Yaw RMS (rad) | Yaw rate RMS (rad/s) |
|---|---:|---:|---:|
| LUT, neutral actuators | 16.7 | 0.1052 | 1.4505 |
| Plant, neutral actuators | 16.9 | 0.1092 | 1.5540 |
| Drivetrain | 13.5 | 0.1027 | 1.5091 |
| Steering | 9.6 | 0.0184 | 0.2302 |
| Steering and current | 6.0 | 0.0176 | 0.2064 |
| Steering and shaft speeds | 3.8 | 0.0078 | 0.0945 |
| Steering and full drivetrain | 0.8 | 0.0053 | 0.0729 |

The neutral plant already incurs the large yaw error before interpolation.
Carry servo angle, shaft and differential speeds and motor current between
prediction steps. The last row uses true simulator state and resets chassis
tilt, vertical motion and suspension history. It measures the effect of that
reset over one interval. It leaves state estimation and accumulated error
over a full optimization horizon to be validated.

### Chaining the hybrid predictor

Run `cargo run -r -p cu-racing --example build-lut -- --rollout` to
compare open-loop predictions with the uninterrupted Avian car. Pass
`--output-dir` to evaluate a separate calibration. Only the offline
campaign reads the files at runtime. The simulator embeds the same bytes
and validates the tables at startup.

The [predictor](../../examples/cu_racing/src/build_lut/predictor.rs)
integrates steering, motor current, shaft and differential speeds, chassis
translation and rotation at 250 Hz with 16 motor and two body substeps.
It computes suspension travel from the flat road plane. Each contact
uses two one-dimensional curves generated from the dry tire model.

| Asset | Input | Outputs | Bytes |
|---|---|---|---:|
| gain.lut | Wheel load 0–40 N at 0.25 N spacing | Front and rear cornering gains | 1,308 |
| traction.lut | Combined demand 0–2.5 at 0.01 spacing | Force magnitude divided by friction capacity | 1,024 |

Excess wheel load fails the prediction. Traction holds its final value in
full sliding. Direction follows the plant's combined-slip law. No map,
racing line or maneuver label enters the predictor.

Each of three command sequences runs on 96 dry skidpad starts at 5–15 m/s
with alternating turn direction. After 100 ms under power, initialize two
predictions once. Both receive identical steering and drivetrain state.
One receives the full body state. The other starts level at rest height
with vertical velocity, roll rate and pitch rate zeroed. Compare horizontal
position and heading at 100, 240, 500 and 1,000 ms without feedback.

| One-second result | Full state RMS (mm) | Full state yaw RMS (deg) | Level start RMS (mm) | Level start yaw RMS (deg) |
|---|---:|---:|---:|---:|
| Brake, reverse steering, accelerate | 0.05 | 0.0008 | 110 | 0.49 |
| Hold steering and full power | 0.40 | 0.0599 | 141 | 5.48 |
| Countersteer, center under power | 0.24 | 0.0086 | 432 | 7.10 |

In the last group, 81 cars sustained 15–60 degrees of sideslip for at
least 200 ms under power. Of those, 58 ended below 5 degrees. All runs
contribute to the error metrics, including failed recoveries. The worst
one-second position error across all groups was 3.79 mm with full state
and 1.25 m after leveling. At 240 ms the level-start recovery group
already had 3.04 degrees RMS yaw error.

These results measure consistency with shared simulator physics. The
curves still need physical calibration. The live controller still uses
its existing prediction model.

### Earlier prediction campaigns

The [historical prediction results](https://github.com/copper-project/copper-rs/blob/ade3c47c71775cbf6eeb4954d99d1259d2f7bd98/doc/design/copper-racing.md#forecasts-from-navigation-and-command-history)
cover the old navigation fixture and variable-resolution preview.

See the [Laguna lap-time history](../../examples/cu_racing/docs/laguna-lap-times.md)
for the timing milestones and current comparison procedure.

### Closed-loop two-second optimizer

The [optimizer](../../examples/cu_racing/src/optimizer.rs) receives
the estimated state, its command history and the learned 3D reference.
Run `just race` to drive it after the survey lap.

Every 20 ms the solver shifts the previous plan, tries three constant
pedal seeds and searches blocks of pedal and steering adjustments, up to
18 forecasts. Each forecast covers 500 ticks including two pending commands.
It holds 99 free commands for five ticks each and the last for three ticks.
Maximum integration steps grow from 4 to 8 to 12 ms. Steering adjustments
are relative to feedback on predicted contour error, lateral velocity,
yaw rate and survey curvature. This restricts the search compared with
optimizing every actuator sample independently.

The objective rewards displacement projected onto the local road tangent.
It penalizes contour error, yaw rate, changes in both commands and projected
body reach beyond 0.82 m from road center. This soft penalty leaves room for
forecast error. Independent scoring checks the tire shoulders and body against
the road and curbs every 4 ms. There is no saved line, speed profile, slip
target or turn identifier in the solver. A trial using change in centerline
station instead of tangent displacement left the road on dry and seed 42.
Tangent displacement can reward a longer path through a bend.

| Grip | Standing lap | Minimum body clearance | Peak sideslip | Full power | Full power above 15° slip |
|---|---:|---:|---:|---:|---:|
| Dry | 36.592 s | 12.0 cm | 79.54° | 20.064 s | 6.536 s |
| Seed 7 | 36.396 s | 14.0 cm | 47.89° | 17.408 s | 2.920 s |
| Seed 42 | 35.872 s | 10.5 cm | 89.82° | 23.124 s | 8.436 s |
| Seed 2026 | 36.416 s | 5.1 cm | 58.52° | 16.388 s | 2.956 s |

Sideslip uses simulated body velocity above 1 m/s. Full power counts applied
pedal at or above 99%. The dry lap improved by 6.684 s over the 43.276 s
line-based controller. These runs cannot isolate how much time sliding saves.
The extreme angles need validation against measured tires and drivetrain.

One dry run took 2.82 ms median, 4.64 ms p99 and 9.29 ms maximum per solve.
107 of 1,828 solves exceeded the synchronous 4 ms tick before graph overhead.
The optimizer remains simulator-only pending timing and robustness work.
The test rejects uncalibrated forecasts and fails if every candidate is invalid.

Earlier [corner-exit and powered slide campaigns](https://github.com/copper-project/copper-rs/blob/ade3c47c71775cbf6eeb4954d99d1259d2f7bd98/doc/design/copper-racing.md#power-on-corner-exit)
used the previous navigation fixture.

### Controlled slide experiment

Run `cargo test -r -p cu-racing controlled_slide -- --nocapture` for the
isolated flat pad. The bench integrates short IMU-only trials from rest
with the normal three-tick queue. It approaches at 6.5 m/s, turns in for 300 ms, feeds back sideslip
for 260 ms and countersteers under partial power for 400 ms.

Across both directions on dry tires and seeds 42 and 2026, peak slip was
22.9–23.4 degrees. The car spent the entire hold between 8 and 30 degrees
and traveled 2.64–2.65 m during recovery. Exit slip stayed below 0.4 degrees,
yaw rate below 0.063 rad/s and exit speed above 6.86 m/s.

Before the axle stiffness revision, open-loop replay from release missed by at most 1.95 cm and 0.37 degrees
of sideslip. Starting the same exercise at the beginning of the hold and
forecasting through exit (660 ms total) missed by up to 42.3 cm and
8.9 degrees. The two windows differ in both duration and initial state.
The revised model reduced the worst hold-to-exit miss to 24.8 cm and
5.6 degrees. Keep slides off the live course until the predictor covers rotation and
recovery across entry speeds, grip, latency and load, with a validated
exit corridor and a timed advantage over grip driving.

### Spin and recovery sweep

Run `cargo test -r -p cu-racing spin_sweep -- --ignored --nocapture`.
Keep the lines beginning with `pad,` for CSV, including the header. The
regular `spin_and_recovery` test checks both outcomes in both directions.

On the flat pad, request 6.5, 9 or 12 m/s, then hold 65% or full steering
with 60% braking, 25% power or full power for 300, 600 or 900 ms. At
release, issue the controlled slide's countersteer from estimated sideslip
with 20% power. Measure from command issue, including queued delay. Only
the scorer reads chassis truth. Record actual entry speed, speed at release,
signed sideslip and yaw rate at release, peak absolute sideslip since
turn-in, and path length and time from release to the outcome. Empty
release fields mean the run ended during turn-in.

- **Slow** takes precedence below 2 m/s, where slip becomes less informative.
- **Spin** marks loss of forward motion in body coordinates at 90 degrees
  of absolute sideslip. This does not prove recovery is impossible.
- **Recovered** requires 100 consecutive ms below 1 degree of absolute
  sideslip and 0.12 rad/s of absolute yaw rate.
- **Timeout** means none of these occurred within 2 s of release.

At full steering and power, bisect the 600–900 ms interval down to one
4 ms command tick. This locates one local transition. Longer holds can
also reduce speed, so the result need not be monotonic. Repeat at 6.5 m/s
with transient tire losses, doubled command delay or 350 g added at the
center of mass. Check the endpoints again on held-out grip seed 2026.

The dry right turn gave these adjacent results with 12 ms delay. Slip
and path length refer to the recovered run.

| Entry (m/s) | Recovered hold (ms) | Spin hold (ms) | Slip at release (degrees) | Recovery path (m) |
|---:|---:|---:|---:|---:|
| 6.51 | 848 | 852 | 77.7 | 3.31 |
| 8.97 | 744 | 748 | 75.7 | 4.87 |
| 11.78 | 608 | 612 | 70.5 | 8.55 |

At 11.78 m/s, holding full steering for 600 ms under 60% braking led to
a spin despite releasing at only 60.1 degrees of slip. Include pending
pedal and steering commands when assessing recovery. A stable exit on
the pad can still miss the next gate by meters.

### Recovery in MPCC

When predicted sideslip reaches 12 degrees at a knot, check a competitive
candidate from its terminal state with its pending commands intact.
Countersteer using the pad feedback at 250 Hz for up to 2 s. Reject a
spin, slow exit, backwards progress or exhausted forecast. At each 20 ms
block inflate the five body sections at the middle pose by three ticks
of peak translation and rotational motion, in addition to navigation
uncertainty. This sweep applies to the recovery continuation. The initial
plan still checks discrete poses.

After 100 ms settled, require crossing the next spline station plane
within 10 degrees of its tangent including three sigma of yaw uncertainty.
Apply the braking profile tolerance there. Charge 0.02 per meter traveled
through the gate plus squared heading error in radians. Both the angle
and cost weights are provisional. Each continuation spends part of the
same 180 knots per solve. A move without enough budget to establish
recovery cannot win.

If observed slip reaches 12 degrees, immediately replan around countersteer
and 20% power. Compare one 20 ms move followed by the recovery forecast.
Return to pursuit at a solve after 25 consecutive settled observations.
This countdown changes the experimental driver keyframe format. The
existing latched brake remains the fallback if no move qualifies.

An 8 degree trigger rejected normal cornering near gate 381. The provisional
12 degree trigger retained the 45.160 s dry lap. Mirrored straight-line
tests at 6.5 m/s exercise recovery and rejection near the edge in the
reduced model. Deliberate slide entries still need independent plant
validation in corners.

### Driving milestones

1. **Baseline robustness.** Exercise bias,
   jitter, false matches, clock loss, mid-corner dropout and survey errors.
   Test whether the car can stop within the available clearance.
2. **Recoverability.** Sweep speed, signed sideslip and yaw rate on the pad.
   Vary grip, load, entry direction and delay. Record successful recovery,
   distance consumed and failures under feedback. Validate on held-out runs.
3. **MPCC.** Beat baseline sector times under identical sensor and actuator
   limits. Pass the acceptance scenarios and reproduce an intervention from
   a keyframe.
4. **Drifting.** Command entry, sustained rotation and exit in both directions.
   Score tracking error, recovery margin, footprint and speed at the next gate.
5. **Calibration and learning.** Fit the physical model from synchronized logs.
   Compare learned residuals against that baseline on separate maneuvers.
   Measure inference cost and retain a validated fallback.

### Deployment and presentation

1. **Browser time attack.** Validate the native lap against survey
   data and port the course to the browser. Ship the three views, rewind and ghost comparison.
   Add wet patches, obstacles and sensor dropout as repeatable scenarios.
   Check that changing render rate leaves the control trace unchanged.
2. **Native benchmark.** Explore a 1 kHz inner loop as a target. Publish
   hardware, build, logging settings, workload, duration and raw traces.
   Report p50, p99, p99.9 and maximum execution time, deadline misses, CPU
   use and observation-to-actuation latency under idle and stressed conditions.
   Separate injected delays from measured costs. Browser frame rate cannot
   establish a real-time guarantee.
3. **Physical car.** Evaluate an F1TENTH-style platform. Validate actuator
   timing, loss of command, independent watchdog, manual takeover and
   hardware emergency stop on a bench before low-speed closed-course trials.
   Keep fault injection in simulation. Compare synchronized onboard logs
   with the model before increasing speed.

## Reuse and follow-up work

Start from the [BalanceBot](../../examples/cu_rp_balancebot) simulation and
hardware split. Evaluate [cu-pid](../../components/tasks/cu_pid) for low-level
speed tracking, [cu-bmi088](../../components/sources/cu_bmi088) for inertial data,
[cu-aligner](../../components/tasks/cu_aligner) for sensor alignment and
[cu-crsf](../../components/bridges/cu_crsf) for operator input. Confirm device
compatibility and rates before choosing hardware. A vehicle
model, racing controller and supervisor are candidate new components.

Once the baseline is measurable, explore bounded trajectory refinement using
the [anytime example](../../examples/cu_anytime_rrt_star), compare
[profile-guided schedules](profile-guided-scheduling.md), and stream a pit-wall
twin over a lossy link. Keep optional planning work outside the mandatory
control budget. Record refinement decisions if they depend on elapsed time.

The longer-term goal is head-to-head racing with independent Copper runtimes,
limited perception and overtaking. A community leaderboard could run submitted
controllers on identical scenarios and compute budgets, publishing consistency,
constraint violations and resource use alongside lap times.
