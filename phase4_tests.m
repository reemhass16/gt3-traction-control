%% phase4_tests.m
% Phase 4: every controller on every test.
% Needs tc_vehicle.slx with the TC mode block, phase2_tests.mat and phase3_tests.mat.
evalc('gt3_params');                % runs the parameters without printing them
tests  = {'Dry corner exit', 'Wet corner exit', 'Wet patch', 'Upshift under control'};
roads  = {mu_dry, mu_wet, mu_dry, mu_wet};
patchy = [0 0 1 0];
starts = [70 70 70 115];            % speed at the start (km/h)
ctrl   = {'No control', 'Phase 3 (6%)', 'Wet (7%)', 'Dry (9%)', 'Auto'};
P2     = load('phase2_tests.mat');
P3     = load('phase3_tests.mat');
runs   = cell(4,5);
[~, i] = max(mu_wet);  wet_limit = 100*slip_bp(i);

for k = 1:4
    fprintf('\n%s\n', tests{k});
    mu_road = roads{k};  patch_on = patchy(k);  v0 = starts(k)/3.6;
    [~, i]  = max(mu_road);  road_limit = 100*slip_bp(i);
    for c = 1:5
        if c == 1
            out = P2.runs{k,1};
        elseif c == 2
            out = P3.runs{k,3};
        else
            mode_cfg(1) = c - 2;            % 1 = Wet, 2 = Dry, 3 = Auto
            out = sim('tc_vehicle', 'StopTime', '5');
        end
        runs{k,c} = out;
        t     = out.slip_pct.Time;
        y     = out.slip_pct.Data(:);
        limit = road_limit*ones(size(t));                 % slip with the most grip (%)
        if patch_on, limit(t >= t_wet & t < t_dry) = wet_limit; end
        over  = sum(diff(t) .* (y(1:end-1) > limit(1:end-1)));
        t150  = out.speed.Time(find(out.speed.Data >= 150, 1));
        fprintf('  %-13s to 150 km/h in %.2f s, peak slip %.1f%%, %.2f s past peak grip, lowest sideways grip %.0f%%\n', ...
                ctrl{c}, t150, max(y), over, min(out.side_pct.Data));
    end

    % When Auto changed its mind, and how good the grip estimate was
    tt   = out.target.Time;   tg = out.target.Data(:);
    j    = find(diff(tg) ~= 0);
    name = {'Wet', 'Dry'};
    for q = j'
        fprintf('  Auto went to %s at %.3f s\n', name{1 + (tg(q+1) > (target_wet + target_dry)/2)}, tt(q+1));
    end
    tk    = (0.2:Ts:1.5)';
    s_tr  = interp1(t, y, tk)/100;
    true_grip = interp1(slip_bp, mu_road, s_tr);
    if patch_on
        w_now = tk >= t_wet & tk < t_dry;
        true_grip(w_now) = interp1(slip_bp, mu_wet, s_tr(w_now));
    end
    [T, u] = unique(out.grip.Time);  D = out.grip.Data(:);
    est    = interp1(T, D(u), tk + Ts/2, 'previous');
    fprintf('  Grip estimate: typical error %.3f\n', rms(est - true_grip));
    grip_log{k} = [tk est true_grip]; %#ok<SAGROW>
end
save('phase4_tests.mat', 'runs', 'tests', 'ctrl', 'grip_log')
evalc('gt3_params');                % puts every setting back to normal

%% Plots
fig = figure('Position', [50 50 1200 800]);
theme(fig, 'light')
for k = 1:4
    subplot(3,4,k), hold on
    for c = [1 2 5], plot(runs{k,c}.slip_pct.Time, runs{k,c}.slip_pct.Data(:), 'LineWidth', 1.3), end
    grid on, xlim([0 2]), ylim([0 30]), title(tests{k})
    if k == 1, ylabel('Slip (%)'), legend(ctrl([1 2 5])), end
    subplot(3,4,k+4)
    plot(grip_log{k}(:,1), grip_log{k}(:,2), grip_log{k}(:,1), grip_log{k}(:,3), 'LineWidth', 1.2)
    grid on, xlim([0 2]), ylim([0.7 1.5])
    if k == 1, ylabel('Grip'), legend('Estimate', 'True'), end
    subplot(3,4,k+8)
    stairs(runs{k,5}.target.Time, 100*runs{k,5}.target.Data(:), 'LineWidth', 1.5)
    grid on, xlim([0 2]), ylim([5 11]), xlabel('Time (s)')
    if k == 1, ylabel('Auto slip target (%)'), end
end
exportgraphics(fig, 'figures/phase4_tests.png', 'Resolution', 200)
print('-stc_vehicle', '-dpng', '-r200', 'figures/phase4_model.png')
