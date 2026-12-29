%% design_pi.m
% Phase 2, Step 2: PI gains for the slip controller.
% Works on its own. It does not need the Simulink model to be open.
if ~exist('figures','dir'), mkdir('figures'); end

%% Design targets
zeta = 0.8;                 % damping ratio, chosen for a small overshoot
wn   = 25;                  % natural frequency (rad/s), for settling in about 0.2 s

%% Design case from Step 1: 70 km/h, cornering, 6% slip
b = 6.52;
a = 8.78;
Kp_calc = (2*zeta*wn - a)/b;
Ki_calc = wn^2/b;
fprintf('Calculated: Kp = %.2f, Ki = %.1f\n', Kp_calc, Ki_calc);

Kp = 4.8;                   % rounded gains used from here on
Ki = 96;
fprintf('Used:       Kp = %.2f, Ki = %.1f\n\n', Kp, Ki);

%% Check the same gains on all four cases from Step 1
s     = tf('s');
C     = Kp + Ki/s;          % PI controller
cars  = {6.52/(s + 8.78),  '70 km/h, cornering, 6% slip'
         6.52/(s + 22.30), '70 km/h, straight, 6% slip'
         5.07/(s + 17.66), '90 km/h, straight, 6% slip'
         6.52/(s - 5.00),  '70 km/h, straight, 12% slip'};

t   = 0:0.001:0.5;
fig = figure('Color', 'w', 'Position', [100 100 800 450]);
theme(fig, 'light');
hold on; grid on;
for k = 1:size(cars,1)
    T    = feedback(C*cars{k,1}, 1);       % closed loop, target slip to slip
    p    = pole(T);
    info = stepinfo(T);
    fprintf('%-29s poles %6.1f %+5.1fi, %6.1f %+5.1fi, overshoot %4.1f%%, settles in %.2f s\n', ...
            cars{k,2}, real(p(1)), imag(p(1)), real(p(2)), imag(p(2)), ...
            info.Overshoot, info.SettlingTime);
    plot(t, step(T, t), 'LineWidth', 1.8);
end
plot([0 0.5], [1 1], 'k--');
xlabel('Time (s)'); ylabel('Change in slip (%)');
title('Slip after raising the target by 1%');
legend([cars(:,2); {'Target'}], 'Location', 'southeast');
print(fig, fullfile('figures', 'pi_step_response.png'), '-dpng', '-r200');
