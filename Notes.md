# Engineering Log – GT3 Traction Control Simulation

**Project goal:** Design a traction control system for a GT3 race car
(Corvette Z06 GT3.R) that gets it out of a corner quickly without spinning the
rear tires, and test it with realistic sensors, delays, changing grip and a
control unit on a hardware-in-the-loop (HIL) bench.

**Status:** Phases 1 to 5 finished. Next is Phase 6.

**Phases (core):**
1. Vehicle model
2. Baseline PI slip controller
3. Realism: engine lag, noisy wheel-speed sensors, Kalman filter for car speed
4. Wet, Dry and Auto modes, with a grip estimate from driveshaft torque
5. Robustness: many runs with random mass, grip, delay and noise
6. Hardware-in-the-loop bench: generated C code on an STM32 control unit,
   connected over CAN to a real-time car simulation, with fault injection and
   automated pass/fail tests

**Potential add-ons:** a second vehicle model, a scale car, and
model predictive control

---

Scripts named here that are not in the repository belong to earlier versions of the model.

## Phase 1: Vehicle model

### Car choice

Compared FSAE, F1 and GT3. Chose GT3 because traction control is a real,
driver-adjustable system on these cars. F1 has banned it since 2008. Chose the
Corvette Z06 GT3.R because it is rear-wheel drive, has a naturally aspirated
engine (no turbo lag to model) and races at Daytona.

### Parameters

All values and sources are in gt3_params.m. Mass, wheelbase, engine torque,
engine power and rev limit have sources. These are assumed: center of gravity,
front weight share, wheel and engine inertia, gear ratios, aero, tire radius
and peak tire grip.

### Tire curve

![Tire curve](figures/tire_curve.png)

- Plotted the Magic Formula for dry and wet (tire_curve.m)
- Grip peaks at about 18% slip in the dry (1.40) and about 9% in the wet (1.00),
  so one slip target won't suit both surfaces
- Past the peak, grip falls as slip grows. The drop is much larger in the wet.
- Hand calculation, straight line with no downforce: the rear tires can hold
  15,754 N dry and 10,361 N wet. Peak engine force is 15,391 N in 1st gear and
  12,437 N in 2nd, so the car can spin its wheels in the wet in 1st and 2nd.
  In the dry it is just under the limit.
- Peak grip and gear ratios are assumed values, so these numbers depend on them.

### Car body

![Car body model](figures/car_body_model.png)

![Car body response](figures/car_body_speed.png)

- Built m · dv/dt = Fx − drag − rolling resistance in tc_vehicle.slx
- Test: constant Fx = 4430 N from rest
- Hand calculation: top speed = √((4430 − 194)/0.63) = 82.0 m/s (295 km/h)
- **Problem:** the first run levelled off near 372 km/h
- **Cause:** the Drag gain was placed before the square block, so the model
  computed (0.63·v)² instead of 0.63·v². The drag was too small.
- **Fix:** swapped the two blocks. The speed now levels off at about 295 km/h,
  matching the hand calculation.

### Rear wheels, slip and tire force

Torque now spins the rear wheels, slip sets the grip through a lookup table, and
the tire force pushes the car and slows the wheel. Wet tire, 70 km/h start,
fixed axle torque, rear load fixed at its at-rest value (8,649 N).

![Wheel and tire model](figures/wheel_slip_model.png)

![Holding vs. spinning](figures/wheel_slip_runs.png)

| Axle torque | Car speed at 2 s | Tire speed at 2 s | Slip at 2 s |
|---|---|---|---|
| 2,900 N·m | about 106 km/h | about 112 km/h | 5.8%, steady |
| 3,500 N·m | about 100 km/h | about 786 km/h | about 690%, still rising |

- Hand calculation: the wet tires can pass 8,649 x 0.345 = 2,984 N·m to the
  road. Adding about 67 N·m to speed up the wheels puts the limit near
  3,051 N·m, so 2,900 holds and 3,500 spins.
- More torque gave a slower car, because grip falls once slip passes its peak.
- Limitation: the tire speed in the second run is not realistic. Torque is fixed
  and there is no rev limit yet, and the tire table holds grip constant above
  100% slip.

### Load transfer and downforce

Rear tire load is now load at rest + load transfer (Fx·h/L) + rear downforce
(0.66·v²), instead of a fixed 8,649 N. A 0.05 s first-order lag (assumed) models
the time the load takes to shift and avoids an algebraic loop, since Fx depends
on Fz and Fz depends on Fx. Same wet test from 70 km/h.

![Model with load transfer](figures/load_transfer_model.png)

![Load transfer runs](figures/load_transfer_runs.png)

| Axle torque | Car speed at 2 s | Slip | Rear load at 2 s |
|---|---|---|---|
| 3,500 N·m | about 114 km/h | peaks near 8.5%, then falls to 5% | about 10,950 N |
| 4,000 N·m | about 106 km/h | about 670%, still rising | about 10,580 N |

- Hand calculation at 2 s for 3,500 N·m: 8,649 + 1,643 + 662 = 10,954 N, which
  matches the model.
- 3,500 N·m spun the wheels in the previous step (about 100 km/h). With the
  extra rear load it holds.
- The wheels are closest to spinning in the first 0.1 s, before the load has
  shifted to the rear.
- Problem and fix: deleting the old Tire Force block left the Fx line with no
  source. Deleted the line and redrew it from the new Product block.

### Engine and gears

A torque map, gear ratio and rev limiter replace the fixed torque. The map is
583 N·m up to the power limit (6,355 rpm), then constant power, then zero torque
by 8,100 rpm (assumed shape). Engine inertia is added at the wheels as Je·G².
Wet track, full throttle from 70 km/h, one fixed gear per run.

![Model with engine and gears](figures/engine_gears_model.png)

![2nd vs. 3rd gear](figures/engine_gears_runs.png)

| Gear | Wheel torque at the start | Car speed at 2 s | Slip | Engine |
|---|---|---|---|---|
| 2nd | 4,291 N·m | about 110 km/h | peaks near 60%, about 19% at 2 s | reaches 8,000 rpm at about 0.6 s |
| 3rd | 3,540 N·m | about 113 km/h | peaks near 6.5%, about 5% at 2 s | about 6,000 rpm at 2 s |

- Matches the hand calculation: the wet limit is about 3,680 N·m at 70 km/h, so
  2nd gear spins and 3rd holds.
- 2nd gear has 21% more torque but is slower, because the spinning tires lose grip.
- In 2nd, slip falls after 0.6 s only because the rev limiter caps the tire at
  about 130 km/h while the car catches up. It stays far above the 8.8% peak.

### Automatic upshifts

The gear now comes from car speed, with upshifts at the speed that equals
7,500 rpm without slip. Torque is cut for 0.05 s during each shift. Full throttle
from 70 km/h in 2nd gear, no traction control. Shift point and cut time are assumed.

![Model with upshifts](figures/upshifts_model.png)

![Wet vs. dry with upshifts](figures/upshifts_runs.png)

| | Wet | Dry |
|---|---|---|
| Shift to 3rd | about 2.56 s | about 2.10 s |
| Shift to 4th | about 4.03 s | about 3.57 s |
| Peak slip | near 60% | near 6.5% |
| Car speed at 5 s | about 162 km/h | about 168 km/h |

- Hand calculation: upshifts at 121.9 and 147.8 km/h, and about 6,470 rpm after
  the first shift. Both match the model.
- The gearbox remembers its last gear and only shifts up. The car slows slightly
  during the torque cut, which could otherwise make it hunt between two gears.
- Slip drops to almost zero during each cut, then returns when torque comes back.
- Problem and fix: curves showed kinks because Simulink was taking large time
  steps. Setting Max step size to 1e-3 smoothed them.
- Simplification: engine speed changes instantly at a shift, so the jolt from
  slowing the engine down is not modeled. The model also has no downshifts.
- Times from 70 to 150 km/h in a straight line: 4.23 s wet, 3.77 s dry.

### Grip used for cornering

A tire shares its grip between cornering and driving (friction circle). Cornering
uses 90% of the rear grip at the start and falls to zero over 1.5 s as the
driver opens the steering. The grip left for driving is sqrt(1 - k^2). A new
score, sideways grip left = 100·cos(atan(10·s)), shows how well the rear can hold
the car sideways. The 90%, 1.5 s and factor of 10 are assumed.

![Final Phase 1 model](figures/corner_exit_model.png)

![Corner exit without traction control](figures/corner_exit_runs.png)

Corner exit from 70 km/h in 2nd gear, full throttle, no traction control:

| | Wet | Dry |
|---|---|---|
| Peak slip | about 81% | about 56% |
| Lowest sideways grip | about 12% | about 18% |
| Car speed at 5 s | about 157 km/h | about 167 km/h |

- Wet baseline from the script: 70 to 150 km/h in 4.56 s, peak slip 81.3%, 2.55 s
  above the 8.8% peak-grip slip, lowest sideways grip 12%.
- Dry baseline from the script: 70 to 150 km/h in 3.83 s, peak slip 55.9%, 0.72 s
  above the 18% peak-grip slip, lowest sideways grip 18%.
- The dry car did not spin in a straight line, but it does once cornering uses
  part of the grip. This matches the hand calculation: the dry tires can take
  about 1,874 N·m at the start and 2nd gear gives 4,291 N·m.
- In the dry, wheelspin costs little time but removes most of the sideways grip,
  so the main job of traction control there is stability. In the wet it costs both.
- Problem and fix: the sideways grip table still had its default values. The
  block icon showed the wrong curve shape, which is how it was caught before the run.

### Phase 1 summary

The model includes a Magic Formula tire, wheel and engine inertia, drag, rolling
resistance, load transfer, downforce, an engine map with a rev limiter, upshifts
with a torque cut, and combined cornering and driving. Main limits: many values
are assumed, both rear wheels are treated as one, cornering is a set time
profile instead of a full steering model, and there are no downshifts.

## Phase 2: slip controller

Goal: hold slip at 6% by adjusting the throttle.

### Step 1: how slip responds to the throttle

- Script: linearize_slip.m. Model for small changes: G(s) = b/(s + a), rear load held constant.
- Results from the script, wet, 2nd gear: 70 km/h at 6% slip 6.52/(s+22.30); 90 km/h 5.07/(s+17.66);
  70 km/h cornering 6.52/(s+8.78); 70 km/h at 12% slip 6.52/(s-5.00), unstable.
- The pole crosses zero near the 8.8% grip peak: slip settles below it and runs away above it.
- Adding 2% throttle: from 6% slip it settles near 6.6%; from 12% it reaches about 21% in 0.3 s.
- The slope of the grip curve, not the speed, changes the response the most.

![Slip linearization](figures/slip_linearization.png)

### Step 2: PI gains

- Script: design_pi.m. C(s) = Kp + Ki/s, designed on the 70 km/h cornering case because the test starts there.
- Targets: damping ratio 0.8, natural frequency 25 rad/s. Gains: Kp = 4.8, Ki = 96 (throttle per unit of slip).
- Results: 70 km/h cornering overshoot 9.2%, settles in 0.20 s; 70 km/h straight 0%, 0.16 s;
  90 km/h straight 0.4%, 0.13 s; 12% slip 34.9%, 0.30 s. All stable, including the 12% case
  that is unstable without control. Matches the hand calculations.

![PI step response](figures/pi_step_response.png)

### Step 3: stability margins

- Script: check_margins.m, using the Step 2 gains on the same four cases.
- Results (crossover, phase margin, delay margin): 70 km/h cornering 35.0 rad/s, 74.3 deg, 37.1 ms;
  70 km/h straight 30.2, 92.9, 53.7; 90 km/h straight 25.4, 86.6, 59.4; 12% slip 35.6, 52.6, 25.8.
- With 20 ms of delay the 12% case settles; with 30 ms it goes unstable, as the margin predicts.
- The delay from the engine and sensors in Phase 3 will use up part of this margin.

![Stability margins](figures/margins.png)

### Step 4: controller in Simulink with anti-windup

- PI controller on the Throttle input of Axle torque, limited to 0 to 1, with back-calculation
  anti-windup (Kb = Ki/Kp = 20 1/s). tc_on = 0 gives the Phase 1 baseline.
- Wet corner exit, read from the scopes: with tc_on = 0 slip peaks near 81%, the same as Phase 1, so the
  new blocks don't change the car. With control on, slip peaks near 14% and settles close to 6%.
- The throttle drops to about 0.26 at the start and is fully open again at about 2.0 s.
- Without anti-windup (Kb = 0) the integral climbs to about 7.6 by 5 s. With it, the integral stops at 1.
- Problem and fix: the + input of Over limit was left unconnected. Found in the wiring check before the run.
- From plot_first_control.m, wet: no control peak slip 81.3%, 70 to 150 km/h in 4.56 s; PI with
  anti-windup 13.9%, 4.27 s, integral 1.00 at 5 s; PI without anti-windup 14.4%, 4.27 s, integral 7.56.

![First runs with the PI controller](figures/first_control_runs.png)

![Model with the PI controller](figures/pi_control_model.png)

### Step 5: four tests

- Script: four_tests.m. Dry and wet corner exits from 70 km/h, a wet patch from 0.8 to 1.3 s on a dry
  road, and an upshift while the controller is working (wet, starting at 115 km/h).
- Results from four_tests.m (Simulink), no control then PI:
  - Dry: 3.83 / 4.02 s to 150 km/h, peak slip 55.9 / 12.0%, 0.72 / 0.00 s past peak grip, lowest sideways grip 18 / 64%
  - Wet: 4.56 / 4.27 s, 81.3 / 13.9%, 2.55 / 0.10 s, 12 / 58%
  - Wet patch: 3.92 / 4.09 s, 55.9 / 12.0%, 1.28 / 0.00 s, 18 / 64%. Peak slip on the patch 34.9 / 6.8%
  - Upshift from 115 km/h: 2.18 / 2.22 s, 13.2 / 11.0%, 0.35 / 0.10 s, 60 / 67%
- The PI is faster only in the fully wet test. The 6% target is too low for dry tires, which peak near 18%.
  Phase 4 adds separate wet and dry settings.
- Problem and fix: the Wet patch block was connected to slip instead of the Clock. Found in the wiring check before the run.
- Phase 2 complete. These results assume exact slip measurement and an instant engine.

![Four tests](figures/phase2_tests.png)

## Phase 3: Realism

Goal: the controller works without an instant engine and without being given the true speed.

### Step 1: engine lag

- Engine torque follows the throttle with a 0.05 s first-order lag (assumed). Script: engine_lag.m.
- Results: phase margin 74.3 to 19.9 deg (cornering), 92.9 to 47.3 deg (70 km/h straight), 86.6 to 43.1 deg
  (90 km/h straight), 52.6 to -11.4 deg (12% slip, unstable).
- Wet corner exit with the Phase 2 gains: 4.27 to 4.31 s, peak slip 13.9 to 23.1%, 0.10 to 0.15 s past peak grip.
- Problem and fix: throttle_act was connected to the Engine torque output instead of the Engine lag output.

### Steps 2 and 3: sensors and Kalman filter

- Sensors: 5 ms samples, noise 0.1 m/s on wheel speeds and 0.5 m/s^2 on the accelerometer, 0.05 m/s and
  0.01 m/s^2 rounding, 0.3 m/s^2 accelerometer bias. All assumed.
- Kalman filter states: car speed and accelerometer bias. Script: sensors_test.m.
- Results, wet corner exit with the Phase 2 gains (exact slip / front wheels only / Kalman filter):
  - Time to 150 km/h: 4.31 / 4.31 / 4.31 s. Peak slip: 23.1 / 23.8 / 24.1%
  - Throttle jitter: 0.1 / 4.7 / 3.2% per sample
- Typical car speed error: 0.37 km/h from the front wheels, 0.07 km/h from the Kalman filter.
- Kalman gain: 0.0442 for speed, -0.1383 for bias.
- Problem and fix: runs were very slow because Simulink picked ode15s and took far too many steps. Changed to fixed-step ode4, 1e-4 s.

![Sensors and Kalman filter](figures/sensors_kalman.png)

### Step 4: retuned gains

- PI times (0.05s + 1) gives a PID: Kp 9.6, Ki 96, Kd 0.24, derivative filter 0.02 s. Script: phase3_tests.m.
- Phase margin with engine lag, Phase 2 gains to new gains: 19.9 to 51.6, 47.3 to 71.6, 43.1 to 72.1, -11.4 to 32.7 deg.
- Four tests with lag, sensors and Kalman filter (no control / Phase 2 gains / new gains):
  - Dry: 3.83 / 4.05 / 4.03 s, peak slip 55.9 / 18.1 / 12.2%, lowest sideways grip 18 / 48 / 63%
  - Wet: 4.56 / 4.31 / 4.28 s, 81.3 / 24.1 / 15.8%, 12 / 38 / 53%
  - Wet patch: 3.92 / 4.13 / 4.10 s, 55.9 / 18.1 / 12.2%, 18 / 48 / 63%
  - Upshift: 2.18 / 2.25 / 2.22 s, 13.2 / 13.0 / 10.7%, 60 / 61 / 68%
- Cost: wet throttle jitter rises from 3.2 to 14.0% per sample. The engine lag smooths it before the tires.
- Problem and fix: phase3_tests.m used g for the gains, which replaced gravity in the model. Renamed to pid.
- Phase 3 complete.

![Phase 3 tests](figures/phase3_tests.png)

## Phase 4: Wet, Dry and Auto modes

Goal: give the controller the right slip target for the road, and compare every controller on every test.

### Modes and grip estimate

- Driver switch: Wet target 7%, Dry target 9%, Auto. Grip estimate comes from a driveshaft torque sensor
  (20 N*m noise, assumed). Code: tc_mode_select.m. Script: phase4_tests.m.
- Auto goes to Wet below a grip of 1.03 (with slip above 5.5%) and to Dry above 1.10.
- Limits: the thresholds are tuned for these two tire curves, and the cornering share is known from the model.
- Gain scheduling with speed was left out. In a separate check it made almost no difference.
- Results (time to 150 km/h, peak slip, time past peak grip, lowest sideways grip):

| Test | No control | Phase 3 (6%) | Wet (7%) | Dry (9%) | Auto |
|---|---|---|---|---|---|
| Dry | 3.83 s, 55.9%, 0.72 s, 18% | 4.03 s, 12.2%, 0.00 s, 63% | 3.96 s, 12.9%, 0.00 s, 61% | 3.90 s, 14.1%, 0.00 s, 58% | 3.90 s, 14.1%, 0.00 s, 58% |
| Wet | 4.56 s, 81.3%, 2.55 s, 12% | 4.28 s, 15.8%, 0.10 s, 53% | 4.21 s, 16.8%, 0.11 s, 51% | 4.17 s, 18.3%, 0.46 s, 48% | 4.21 s, 18.3%, 0.13 s, 48% |
| Wet patch | 3.92 s, 55.9%, 1.28 s, 18% | 4.10 s, 12.2%, 0.00 s, 63% | 4.03 s, 12.9%, 0.00 s, 61% | 3.96 s, 14.1%, 0.30 s, 58% | 3.97 s, 14.1%, 0.06 s, 58% |
| Upshift | 2.18 s, 13.2%, 0.35 s, 60% | 2.22 s, 10.7%, 0.09 s, 68% | 2.19 s, 11.5%, 0.12 s, 65% | 2.18 s, 12.7%, 0.21 s, 62% | 2.20 s, 12.2%, 0.12 s, 64% |

- Auto went to Wet at 0.030 s (wet), 0.840 s (patch starts at 0.8 s) and 0.040 s (upshift test).
- Typical grip estimate error: 0.024 dry, 0.022 wet, 0.032 wet patch, 0.078 upshift.
- Choice: Auto. It matches the best setting for each road and spends little time past peak grip.
- Still 0.07 s slower than no control in the dry, but with 58% instead of 18% sideways grip left.
- Phase 4 complete.

![Phase 4 tests](figures/phase4_tests.png)

## Phase 5: Robustness

### Random cars

- 480 random cars (160 dry, 160 wet, 160 wet patch), each with no control, Phase 3 (6%) and Auto. The controller keeps its normal settings.
- Goals (chosen): at most 0.25 s past peak grip, at least 40% sideways grip, not slower than no control in the wet and at most 0.20 s slower in the dry and on the wet patch.
- All ranges are assumed and listed in robustness_tests.m. Results come from robustness_results.m.
- Check with normal values matched Phase 4: 4.21 s, 18.3% peak slip.

| Runs that met every goal | Dry | Wet | Wet patch | All |
|---|---|---|---|---|
| No control | 7% | 0% | 1% | 3% |
| Phase 3 (6%) | 52% | 88% | 64% | 68% |
| Auto | 94% | 84% | 95% | 91% |

- Auto: 437 of 480 (91.0%), 95% confidence range 88% to 93%.
- The first 120 cars gave 89% (107 of 120). Added 360 more cars to get a more certain number, without changing the controller or the goals.
- Auto vs. no control, middle time difference: +0.07 s dry, -0.27 s wet, +0.06 s wet patch. Auto was faster in all 160 wet runs.
- Worst case for Auto: 29.1% peak slip and 33% sideways grip (wet).
- Causes of the 43 misses, checked by rebuilding the same cars in a separate Python copy of the model:
  - 17 runs: engine lag over 60 ms with heavy cornering on a wet road
  - 13 runs: thought a wet road was dry
  - 13 runs: thought a dry road was wet
- Kept the Auto settings. A Dry target of 8% instead of 9% only added 0.4 points on 900 new cars in the Python copy.
- Phase 5 complete.

![Robustness](figures/robustness.png)

## Animation

- animate_wet_exit.m plays back the saved Phase 4 wet runs (no control and Auto) as a side view video. It does not run the model.
- Car positions, speeds and slip are to scale. Wheel rotation is slowed down by the same amount for both cars. The spray only shows when slip is past peak grip.
- Result: 150 km/h in 4.56 s with no control and 4.21 s with Auto. Final gap 6.6 m.
- Files: figures/wet_exit.mp4 and figures/wet_exit.gif.
- Includes captions, a TC light from the throttle data, 1/5 speed for the first 0.6 s, results screen. Rain, reflections and car details are only for looks.
