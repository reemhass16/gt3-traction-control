%% gt3_params.m
% Parameters for the GT3 traction control simulation
% Car: Chevrolet Corvette Z06 GT3.R (mid-engine, rear-wheel drive, 6-speed)
% Run this script before opening or running the Simulink model.
%
% Sources:
%   [1] IMSA Technical Bulletin IWSC 26-08, GTD Balance of Performance,
%       November 2025 test
%   [2] TF Sport (team that races the car), Corvette Z06 GT3.R spec page
%   [3] iRacing Corvette Z06 GT3.R user manual, tech specs page (simulator)
%   [4] MathWorks, "Tire-Road Interaction (Magic Formula)", typical values
%       for road tires on dry and wet tarmac
%   [5] Porsche newsroom, 911 GT3 R (992): rear tire size 31/71-18
%   ASSUMED = estimate with no source. Replace if better data turns up.

%% Mass and geometry
g        = 9.81;              % gravity (m/s^2)
m_car    = 1395;              % minimum car mass, no fuel or driver (kg) [1]
m_driver = 80;                % driver with gear (kg) ASSUMED
m_fuel   = 45;                % about half a tank (kg) ASSUMED
m        = m_car + m_driver + m_fuel;   % total mass (kg)
L        = 2.722;             % wheelbase (m) [2]
wf       = 0.42;              % share of weight on the front axle ASSUMED (mid-engine)
h        = 0.45;              % center of gravity height (m) ASSUMED

%% Rear wheels (both rear wheels lumped into one)
r        = 0.345;             % rolling radius (m) ASSUMED, from a 0.71 m tire
                              % diameter [5] minus some squash under load
Jw       = 2*2.0;             % inertia of both rear wheels (kg*m^2) ASSUMED

%% Engine
T_max    = 583;               % peak torque (N*m) [3]
P_max    = 388e3;             % peak power (W) [3]
rpm_max  = 8000;              % rev limit (rpm) [1]
Je       = 0.12;              % engine and clutch inertia (kg*m^2) ASSUMED

%% Gearbox (6 forward gears)
% Total ratio = gear x final drive. The real ratios are not public. These are
% spaced for about 105 km/h in 1st and 290 km/h in 6th at the rev limit.
G        = [9.9 8.0 6.6 5.4 4.4 3.6];   % total ratios ASSUMED
eta      = 0.92;              % drivetrain efficiency ASSUMED

%% Aerodynamics and rolling resistance
rho      = 1.2;               % air density (kg/m^3)
CdA      = 1.05;              % drag area (m^2) ASSUMED, set so that peak power
                              % balances drag at about 290 km/h
ClA      = 2.0;               % downforce area (m^2) ASSUMED
aero_r   = 0.55;              % share of downforce on the rear axle ASSUMED
Crr      = 0.013;             % rolling resistance coefficient ASSUMED

%% Tires: mu = D*sin(C*atan(B*s - E*(B*s - atan(B*s)))), s = slip ratio (0.1 = 10%)
% B, C and E are the road-tire values from [4]. D (peak grip) is raised from
% 1.00 dry and 0.82 wet to represent racing slicks and rain tires: ASSUMED.
%              B    C    D     E
tire_dry   = [10  1.9  1.40  0.97];   % slicks, dry track
tire_wet   = [12  2.3  1.00  1.00];   % rain tires, wet track

%% Simulation
v_min    = 1;                 % lowest speed used in the slip formula (m/s)

%% Hand calculation: engine force vs. rear grip in each gear (straight line, no downforce)
mu_pk   = [tire_dry(3) tire_wet(3)];
F_grip  = mu_pk .* m*g*(1-wf) ./ (1 - mu_pk*h/L);   % includes load transfer (N)
F_eng   = T_max*G*eta/r;                            % peak engine force at the tires (N)

fprintf('Total mass:           %6.0f kg\n', m);
fprintf('Rear grip limit, dry: %6.0f N\n', F_grip(1));
fprintf('Rear grip limit, wet: %6.0f N\n', F_grip(2));
for k = 1:numel(G)
    fprintf('Gear %d engine force:  %6.0f N\n', k, F_eng(k));
end

%% Tire lookup table (used by the 1-D Lookup Table block)
mf        = @(p,s) p(3)*sin(p(2)*atan(p(1)*s - p(4)*(p(1)*s - atan(p(1)*s))));
slip_bp   = -1:0.001:1;             % slip points
mu_dry    = mf(tire_dry, slip_bp);  % grip at each slip, dry
mu_wet    = mf(tire_wet, slip_bp);  % grip at each slip, wet

%% Starting conditions and rear load
v0        = 70/3.6;                 % car speed at the start of the run (m/s) ASSUMED
Fz_static = m*g*(1-wf);             % weight on the rear tires at rest (N)

%% Load transfer
t_load    = 0.05;                   % time for load to move to the rear tires (s) ASSUMED

%% Engine torque map and total inertia (for the lookup tables)
rpm_bp    = [0:50:8000 8100];       % engine speed points (rpm)
T_map     = min(T_max, P_max ./ max(rpm_bp*2*pi/60, 1));   % full-throttle torque (N*m)
                                    % ASSUMED shape: flat torque, then constant power
T_map(end) = 0;                     % rev limiter: no torque by 8100 rpm
J_total   = Jw + Je*G.^2;           % wheels plus engine, felt at the wheels (kg*m^2)

%% Shifting and road surface
gear_start = 2;                     % gear at the start of the run ASSUMED
shift_rpm  = 7500;                  % upshift point with no slip (rpm) ASSUMED
t_shift    = 0.05;                  % torque cut during a shift (s) ASSUMED
v_shift    = shift_rpm*2*pi/60 ./ G(1:5) * r;   % car speed at each upshift (m/s)
mu_road    = mu_wet;                % road surface for the run: mu_wet or mu_dry

%% Cornering (the car leaves the corner while the driver opens the steering)
corner_use  = 0.9;                  % share of rear grip used by cornering at the start ASSUMED
t_exit      = 1.5;                  % time until the car is going straight (s) ASSUMED
t_corner    = 0:0.01:t_exit;                        % time points
corner_share = corner_use*(1 - t_corner/t_exit);    % cornering share, falling to zero
drive_share  = sqrt(1 - corner_share.^2);           % grip left for driving (friction circle)
B_side      = 10;                   % how fast slip takes away sideways grip ASSUMED
side_grip   = 100*cos(atan(B_side*slip_bp));        % sideways grip left at each slip (%)

%% Slip controller (Phase 2)
slip_target = 0.06;                 % slip the controller aims for (0.06 = 6%)
Kp          = 4.8;                  % proportional gain, from design_pi.m
Ki          = 96;                   % integral gain, from design_pi.m
Kb          = Ki/Kp;                % anti-windup gain (1/s)
tc_on       = 1;                    % 1 = traction control on, 0 = full throttle

%% Wet patch (Phase 2 tests)
patch_on   = 0;                     % 1 = the road turns wet between the two times below
t_wet      = 0.8;                   % start of the wet patch (s)
t_dry      = 1.3;                   % end of the wet patch (s)

%% Engine lag (Phase 3)
t_engine   = 0.05;                  % time for engine torque to follow the throttle (s) ASSUMED

%% Sensors: front wheel speed, rear wheel speed, acceleration, driveshaft torque
Ts          = 0.005;                % time between sensor readings (s) ASSUMED
sensor_sd   = [0.1 0.1 0.5 20];     % typical noise (m/s, m/s, m/s^2, N*m) ASSUMED
sensor_step = [0.05 0.05 0.01 1];   % smallest change each sensor can report ASSUMED
accel_bias  = 0.3;                  % constant accelerometer error (m/s^2) ASSUMED
sensors_on  = 1;                    % 1 = controller uses the sensors, 0 = exact slip
kf_on       = 1;                    % 1 = car speed from the Kalman filter, 0 = front wheels only

%% Kalman filter: estimates car speed and accelerometer bias
bias_drift  = 0.2;                  % how fast the filter lets the bias change, chosen
Ad   = [1 -Ts; 0 1];                % next speed = speed + Ts*(measured acceleration - bias)
Cd   = [1 0];                       % the front wheels measure speed
Q    = diag([(Ts*sensor_sd(3))^2, Ts*bias_drift^2]);   % uncertainty added each step
R    = sensor_sd(1)^2;              % front wheel speed noise
K_kf = dlqe(Ad, eye(2), Cd, Q, R);  % Kalman gain
A_kf = Ad*(eye(2) - K_kf*Cd);       % matrices for the Discrete State-Space block
B_kf = [Ad*K_kf, [Ts; 0]];
C_kf = Cd*(eye(2) - K_kf*Cd);
D_kf = [Cd*K_kf, 0];

%% Retuned slip controller (Phase 3): the Phase 2 PI times (t_engine*s + 1), to cancel the engine lag
Kd          = Kp*t_engine;          % derivative gain (s)
Kp          = Kp + Ki*t_engine;     % new proportional gain, Ki does not change
Kb          = Ki/Kp;                % anti-windup gain for the new Kp (1/s)
Tf          = 0.02;                 % smooths the derivative so noise is not amplified as much (s), chosen

%% Traction control modes (Phase 4)
tc_mode     = 3;                    % 1 = Wet, 2 = Dry, 3 = Auto, 0 = fixed slip_target (Phase 3)
target_wet  = 0.07;                 % slip target on a wet track, chosen
target_dry  = 0.09;                 % slip target on a dry track, chosen
grip_low    = 1.03;                 % Auto goes to Wet when the grip estimate is below this, chosen
grip_high   = 1.10;                 % Auto goes to Dry when the grip estimate is above this, chosen
slip_check  = 0.055;                % Auto only goes to Wet when slip is above this, chosen
t_grip      = 0.02;                 % smoothing time for the grip estimate (s), chosen
mode_cfg    = [tc_mode slip_target target_wet target_dry grip_low grip_high slip_check ...
               Ts/(t_grip + Ts) Ts r Jw Fz_static m*h/L 0.5*rho*ClA*aero_r];
