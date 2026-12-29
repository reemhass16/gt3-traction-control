%% check_margins.m
% Phase 2, Step 3: stability margins of the slip control loop.
% Works on its own. It does not need the Simulink model to be open.
if ~exist('figures','dir'), mkdir('figures'); end

s    = tf('s');
Kp   = 4.8;                 % gains from Step 2
Ki   = 96;
C    = Kp + Ki/s;
cars = {6.52/(s + 8.78),  '70 km/h, cornering, 6% slip'
        6.52/(s + 22.30), '70 km/h, straight, 6% slip'
        5.07/(s + 17.66), '90 km/h, straight, 6% slip'
        6.52/(s - 5.00),  '70 km/h, straight, 12% slip'};

%% Margins, with no delay in the loop
fprintf('\nNo delay\n');
for k = 1:size(cars,1)
    [~, PM, ~, wc] = margin(C*cars{k,1});
    DM = PM*pi/180/wc;                       % delay margin (s)
    fprintf('%-29s crossover %4.1f rad/s, phase margin %4.1f deg, delay margin %4.1f ms\n', ...
            cars{k,2}, wc, PM, 1000*DM);
end

%% Plots
w   = logspace(0, 3, 500);
fig = figure('Color', 'w', 'Position', [100 100 1050 480]);
theme(fig, 'light');
for k = [1 4]
    [mag, ph] = bode(C*cars{k,1}, w);
    mag = squeeze(mag);
    ph  = squeeze(ph);
    ph(ph > 0) = ph(ph > 0) - 360;           % keep phase between -360 and 0
    subplot(2,2,1); semilogx(w, 20*log10(mag), 'LineWidth', 1.8); hold on; grid on;
    subplot(2,2,3); semilogx(w, ph, 'LineWidth', 1.8); hold on; grid on;
end
subplot(2,2,1);
plot([1 1000], [0 0], 'k--');
ylabel('Gain (dB)'); title('Loop gain and phase');
legend('Cornering, 6% slip', 'Straight, 12% slip', 'Location', 'southwest');
subplot(2,2,3);
plot([1 1000], [-180 -180], 'k--');
xlabel('Frequency (rad/s)'); ylabel('Phase (deg)'); ylim([-280 -80]);

subplot(2,2,[2 4]);
t = 0:0.001:0.5;
for Td = [0 0.02 0.03]
    loop = ss(C*cars{4,1});
    loop.InputDelay = Td;                    % delay between throttle command and torque
    plot(t, step(feedback(loop, 1), t), 'LineWidth', 1.8); hold on; grid on;
end
xlabel('Time (s)'); ylabel('Change in slip (%)');
title('12% slip case with delay in the loop');
legend('No delay', '20 ms delay', '30 ms delay', 'Location', 'northwest');
print(fig, fullfile('figures', 'margins.png'), '-dpng', '-r200');
