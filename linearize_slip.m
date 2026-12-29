%% linearize_slip.m
% Phase 2, Step 1: how slip responds to small throttle changes.
% Works on its own. It does not need the Simulink model to be open.
gt3_params;
if ~exist('figures','dir'), mkdir('figures'); end

gear   = 2;
T_full = T_max*G(gear)*eta;          % wheel torque at full throttle (N*m)
J      = J_total(gear);              % wheel and engine inertia (kg*m^2)

%% Cases:   speed (km/h)  slip   share of grip left for driving
cases  = [  70            0.06   1
            90            0.06   1
            70            0.06   sqrt(1 - 0.9^2)
            70            0.12   1 ];
names  = {'70 km/h, straight, 6% slip'
          '90 km/h, straight, 6% slip'
          '70 km/h, cornering, 6% slip'
          '70 km/h, straight, 12% slip'};

fprintf('\nWet road, 2nd gear\n');
for k = 1:size(cases,1)
    [a, b] = slip_model(cases(k,:), tire_wet, mf, T_full, J, m, g, r, L, h, ...
                        Fz_static, rho, CdA, ClA, aero_r, Crr);
    fprintf('%-29s G(s) = %.2f/(s %+.2f), pole at %+.1f\n', names{k}, b, a, -a);
    if k == 1, G6  = tf(b, [1 a]); end
    if k == 4, G12 = tf(b, [1 a]); end
end

%% Plots
slips = 0.03:0.001:0.20;
poles = zeros(size(slips));
for k = 1:numel(slips)
    a = slip_model([70 slips(k) 1], tire_wet, mf, T_full, J, m, g, r, L, h, ...
                   Fz_static, rho, CdA, ClA, aero_r, Crr);
    poles(k) = -a;
end
t   = 0:0.001:0.3;
du  = 0.02;                          % small throttle step: 2% more throttle
y6  = 6  + 100*du*step(G6, t);
y12 = 12 + 100*du*step(G12, t);

fig = figure('Color', 'w', 'Position', [100 100 1000 420]);
theme(fig, 'light');                 % white background for the saved figure
subplot(1,2,1);
plot(100*slips, poles, 'LineWidth', 1.8); hold on; grid on;
plot([3 20], [0 0], 'k--');
xlabel('Slip (%)'); ylabel('Pole (1/s)');
title('Pole location, wet, 70 km/h');
subplot(1,2,2);
plot(t, y6, t, y12, 'LineWidth', 1.8); grid on;
xlabel('Time (s)'); ylabel('Slip (%)');
title('Slip after adding 2% throttle');
legend('Starting at 6% slip', 'Starting at 12% slip', 'Location', 'northwest');
print(fig, fullfile('figures', 'slip_linearization.png'), '-dpng', '-r200');

%% Linear model around one operating point: G(s) = b/(s + a)
function [a, b] = slip_model(c, tire, mf, T_full, J, m, g, r, L, h, ...
                             Fz_static, rho, CdA, ClA, aero_r, Crr)
    v     = c(1)/3.6;                % car speed (m/s)
    slip  = c(2);
    share = c(3);
    mu    = share*mf(tire, slip);                                     % grip
    slope = share*(mf(tire, slip+1e-6) - mf(tire, slip-1e-6))/2e-6;   % slope of the grip curve
    Fz    = (Fz_static + 0.5*rho*ClA*aero_r*v^2)/(1 - mu*h/L);        % rear load (N)
    accel = (mu*Fz - 0.5*rho*CdA*v^2 - Crr*m*g)/m;                    % car acceleration (m/s^2)
    b     = r*T_full/(v*J);
    a     = Fz*slope*(r^2/(J*v) + (1 + slip)/(m*v)) + accel/v;
end
