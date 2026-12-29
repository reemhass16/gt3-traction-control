# GT3 Traction Control – Simulation in MATLAB/Simulink

A traction control system for a GT3 race car modeled on the Corvette Z06 GT3.R, designed and tested in simulation. It holds rear wheel slip near the tire's best grip as the car leaves a corner, using noisy sensors, a Kalman filter and a grip estimate that tells a wet road from a dry one.

**Tools:** MATLAB, Simulink, Control System Toolbox

**Status:** Simulation complete. Next: running the controller on an STM32 board, then hardware-in-the-loop testing over CAN.

![Wet corner exit with and without traction control](figures/wet_exit.gif)

**Key results** (all from simulation)

- **Wet corner exit:** 70 to 150 km/h in **4.21 s instead of 4.56 s**, with peak rear wheel slip of **18% instead of 81%**
- **Wet patch on a dry road:** detected **0.04 s** after it starts
- **480 cars with random differences:** met every goal in **91%** of runs, compared with 3% without control

The car model uses published Corvette Z06 GT3.R data where it exists. The rest, including gear ratios, center of gravity, aerodynamics and peak tire grip, is estimated and marked `ASSUMED` in [gt3_params.m](gt3_params.m).

---

## 1. The problem

A tire grips best at a small amount of slip. Past that point, more throttle gives less grip, so the wheels spin, the car accelerates more slowly, and the rear can slide out. The best slip is also different on each road: about 18% in the dry and 9% in the wet for the tires in this model.

![Tire grip against slip](figures/tire_curve.png)

The main test is a corner exit at full throttle from 70 km/h, while the rear tires are still using part of their grip to turn.

## 2. How it works

![System diagram](figures/system_diagram.png)

The controller is in blue and the simulated car is in gray.

- **Car model:** Magic Formula tires, load transfer, downforce, drag, engine torque map, automatic upshifts, and grip shared between cornering and driving
- **Slip controller:** a PID with anti-windup that adjusts the throttle. The gains come from a linearized model of the car. The derivative term makes up for most of the 50 ms engine lag, which would otherwise make the loop unstable at 12% slip.
- **Kalman filter:** estimates car speed from the front wheels and an accelerometer, and removes the accelerometer's constant error. Typical speed error is 0.07 km/h, compared with 0.37 km/h from the front wheels alone.
- **Wet, Dry and Auto modes:** the driver can pick a 7% or 9% slip target. In Auto, the controller estimates grip from driveshaft torque and picks the target itself.

![Simulink model](figures/phase4_model.png)

### Controller design

I linearized the slip response around several operating points, designed a PI controller on the cornering case (damping ratio 0.8, natural frequency 25 rad/s), and checked the stability margins. Adding engine lag made one case unstable, so I redesigned it as a PID that cancels most of the lag.

| | PI | PID (final) |
|---|---|---|
| Gains | Kp = 4.8, Ki = 96 | Kp = 9.6, Ki = 96, Kd = 0.24 |
| Phase margin, 70 km/h cornering | 20° | 52° |
| Phase margin, 70 km/h straight | 47° | 72° |
| Phase margin, 90 km/h straight | 43° | 72° |
| Phase margin, 70 km/h at 12% slip | −11° (unstable) | 33° |

All margins include the 50 ms engine lag, but not the sensor delay. The cost of the derivative term is more throttle movement from sensor noise.

## 3. Results

Each cell shows no control → Auto.

| Test | Time to 150 km/h | Peak slip | Lowest sideways grip |
|---|---|---|---|
| Dry corner exit | 3.83 → 3.90 s | 56 → 14% | 18 → 58% |
| Wet corner exit | 4.56 → **4.21 s** | 81 → 18% | 12 → 48% |
| Dry road with a wet patch | 3.92 → 3.97 s | 56 → 14% | 18 → 58% |
| Wet upshift, from 115 km/h | 2.18 → 2.20 s | 13 → 12% | 60 → 64% |

Sideways grip is how much of the rear tires' cornering ability is left while they are also driving the car.

![Results for every controller](figures/phase4_tests.png)

**Trade-off:** Auto is much faster in the wet but 0.02 to 0.07 s slower in the other tests. In return, the rear tires keep far more sideways grip, so the car is less likely to spin.

## 4. Does it still work if the car is different?

I ran 480 cars with random changes in tire grip, mass, center of gravity, engine lag, cornering, starting speed and sensor noise. The controller kept its normal settings. A run passed only if it met all three goals, which I set myself:

- at most 0.25 s past peak grip
- at least 40% sideways grip left
- no slower than no control in the wet, and at most 0.20 s slower in the other tests

| Runs that met every goal | Dry | Wet | Wet patch | All |
|---|---|---|---|---|
| No control | 7% | 0% | 1% | 3% |
| Fixed 6% target | 52% | 88% | 64% | 68% |
| **Auto** | 94% | 84% | 95% | **91%** |

The 95% confidence range for Auto is 88% to 93%. It was also faster than no control in all 160 wet runs.

![Robustness results](figures/robustness.png)

**Why 43 runs missed a goal:** in 26, Auto picked the wrong setting for the road. In the other 17, the engine was slow to respond (over 60 ms) during heavy cornering in the wet. On a real car, I would measure the engine lag first and add a second signal to tell wet from dry.

## 5. Limits

- Everything here is simulation. It has not been checked against data from a real car.
- Many car values and all sensor noise levels are estimates.
- Both rear wheels are treated as one, and cornering follows a set time profile instead of a full steering model. The model does not calculate the car sliding or spinning out.
- The grip limits in Auto are tuned for the two tire curves in this model, and Auto is given the share of grip used for cornering. A real car would have to estimate it.

## Run it

Made with MATLAB R2026b, Simulink and Control System Toolbox. Keep all the files in one folder.

| File | What it does |
|---|---|
| `gt3_params.m` | Car, sensor and controller values, with sources. Run this first. |
| `tc_vehicle.slx` | The Simulink model |
| `tc_mode_select.m` | Grip estimate and mode code used inside the model |
| `tire_curve.m`, `linearize_slip.m`, `design_pi.m`, `check_margins.m` | Tire curves and the first controller design (before engine lag) |
| `phase4_tests.m` | Every controller on every test |
| `robustness_tests.m`, `robustness_results.m` | The 480 random cars. The first one takes about half an hour from scratch. |
| `animate_wet_exit.m` | Makes the video from saved results |
| `*.mat` | Saved results, so the plots and video can be made without running the model |

The engineering log, with each step, result, problem and fix, is in [Notes.md](Notes.md).

## Sources

**Car data**

1. IMSA, [Technical Bulletin IWSC 26-08, November 2025 test](https://www.imsa.com/wp-content/uploads/sites/32/2025/11/07/TB-IWSC-26-08-November-Test-BoP-11072025.pdf): minimum mass and rev limit
2. TF Sport, [Corvette Z06 GT3.R specifications](https://www.tfsport.co.uk/cars-details-corvette-gt3.php): wheelbase
3. iRacing, [Corvette Z06 GT3.R user manual](https://s100.iracing.com/wp-content/uploads/2024/06/Chevrolet-Corvette-Z06-GT3_manual_V2.pdf): engine torque and power (racing simulator data)
4. MathWorks, [Tire-Road Interaction (Magic Formula)](https://www.mathworks.com/help/sdl/ref/tireroadinteractionmagicformula.html): tire formula and road tire coefficients. Peak grip was raised to represent racing tires.
5. Porsche, [911 GT3 R press release](https://newsroom.porsche.com/en/2022/motorsports/porsche-911-gt3-r-generation-992-customer-racing-car-premiere-29201.html): rear tire size of a similar GT3 car, used to estimate the tire radius

**Methods and rules**

6. IMSA, [2026 GTD Technical Regulations](https://www.imsa.com/wp-content/uploads/sites/32/2026/06/16/TR-IWSC-2026-GTD-Technical-Regulations-REDLINE-06162026.pdf): driveshaft torque sensors, the basis for the grip estimate
7. MathWorks, [Anti-Windup Control Using a PID Controller](https://www.mathworks.com/help/simulink/slref/anti-windup-control-using-a-pid-controller.html): back-calculation method
8. MathWorks, [Design Kalman filter for state estimation](https://www.mathworks.com/help/control/ref/kalman.html): discrete-time Kalman filter
