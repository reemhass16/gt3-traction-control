%% robustness_results.m
% Phase 5, Step 2: how often each controller meets the goals, and why the misses happen.
% Reads robustness.mat, so it takes a few seconds and does not run the model.
D  = load('robustness.mat');
ok = ~any(any(isnan(D.score), 3), 2);           % cars that finished
road = D.road(ok);  S = D.score(ok,:,:);  X = D.cars(ok,:);
fprintf('%d cars\n', nnz(ok));

% Goals (chosen)
max_past = 0.25;                                % seconds past peak grip
min_side = 40;                                  % lowest sideways grip (%)
max_loss = 0.20;                                % seconds slower than no control, dry and wet patch
                                                % (wet: must not be slower at all)
allowed = max_loss*(road ~= 2);
goal1 = S(:,:,2) <= max_past;
goal2 = S(:,:,3) >= min_side;
goal3 = S(:,:,1) <= S(:,1,1) + allowed;
met   = goal1 & goal2 & goal3;

fprintf('\n%-14s %10s %10s %10s %10s\n', 'Goals met', 'Dry', 'Wet', 'Patch', 'All');
pct = zeros(3,4);
for c = 1:3
    for q = 1:3, pct(c,q) = 100*mean(met(road == q, c)); end
    pct(c,4) = 100*mean(met(:,c));
    fprintf('%-14s %9.0f%% %9.0f%% %9.0f%% %9.0f%%\n', D.ctrl{c}, pct(c,:));
end
% With a limited number of random cars, the success rate is only known within a range
n = nnz(ok);  p = mean(met(:,3));  zz = 1.96;   % 1.96 = 95% confidence
mid  = (p + zz^2/(2*n))/(1 + zz^2/n);
half = zz*sqrt(p*(1-p)/n + zz^2/(4*n^2))/(1 + zz^2/n);
fprintf('Auto: %d of %d (%.1f%%), 95%% confidence range %.0f%% to %.0f%%\n', nnz(met(:,3)), n, 100*p, 100*(mid-half), 100*(mid+half));

fprintf('\n%-14s %14s %14s %14s\n', 'Each goal', 'Past peak', 'Sideways', 'Time');
for c = 1:3
    fprintf('%-14s %13.0f%% %13.0f%% %13.0f%%\n', D.ctrl{c}, 100*mean(goal1(:,c)), 100*mean(goal2(:,c)), 100*mean(goal3(:,c)));
end

fprintf('\nAuto compared with no control\n');
for q = 1:3
    w  = road == q;
    dt = S(w,3,1) - S(w,1,1);  dt = dt(isfinite(dt));
    fprintf('  %-16s middle time difference %+.2f s (from %+.2f to %+.2f), worst peak slip %.1f%%, worst sideways grip %.0f%%\n', ...
            D.roads{q}, median(dt), min(dt), max(dt), max(S(w,3,4)), min(S(w,3,3)));
end

% Which differences matter most for Auto (1 or -1 = strong link, 0 = none)
fprintf('\nStrongest links for Auto\n');
what = {'time past peak grip', 'lowest sideways grip'};
for e = 1:2
    for q = 1:3
        w  = road == q;  y = S(w,3,e+1);
        if max(y) == min(y), continue, end
        a  = X(w,:) - mean(X(w,:));  b = y - mean(y);
        cc = sum(a.*b)./sqrt(sum(a.^2)*sum(b.^2));
        [~, order] = sort(-abs(cc));
        fprintf('  %-16s %-21s', D.roads{q}, what{e});
        for n = order(1:3), fprintf('  %s %+.2f', D.names{n}, cc(n)); end
        fprintf('\n');
    end
end

% Every Auto run that missed a goal
bad = find(~met(:,3))';
fprintf('\nAuto missed a goal in %d of %d runs\n', numel(bad), nnz(ok));
z = (X - (D.lowest + D.highest)/2)./((D.highest - D.lowest)/2);     % -1 = lowest, 1 = highest
for n = bad
    fprintf('  Car %3d %-16s %.2f s past peak, %.0f%% sideways, %+.2f s |', n, D.roads{road(n)}, S(n,3,2), S(n,3,3), S(n,3,1) - S(n,1,1));
    [~, order] = sort(-abs(z(n,1:12)));
    for j = order(1:3), fprintf(' %s %.3g;', D.names{j}, X(n,j)); end
    fprintf('\n');
end

%% Plots
fig = figure('Position', [50 80 1300 420]);
if exist('theme', 'file'), theme(fig, 'light'), end
subplot(1,3,1)
bar(pct'), grid on, ylim([0 100])
set(gca, 'XTickLabel', {'Dry', 'Wet', 'Patch', 'All'})
ylabel('Runs that met every goal (%)'), title('How often each one works')
legend(D.ctrl, 'Location', 'southoutside', 'Orientation', 'horizontal')
w = road == 2;
subplot(1,3,2), hold on
plot(1000*X(w & goal2(:,3), 6), S(w & goal2(:,3), 3, 3), 'o', 'LineWidth', 1.3)
plot(1000*X(w & ~goal2(:,3), 6), S(w & ~goal2(:,3), 3, 3), 'rx', 'LineWidth', 2, 'MarkerSize', 9)
plot([30 80], min_side*[1 1], 'k--'), grid on
xlabel('Engine lag (ms)'), ylabel('Lowest sideways grip (%)'), title('Auto, wet: slow engine')
subplot(1,3,3), hold on
plot(100*X(w & goal1(:,3), 12), S(w & goal1(:,3), 3, 2), 'o', 'LineWidth', 1.3)
plot(100*X(w & ~goal1(:,3), 12), S(w & ~goal1(:,3), 3, 2), 'rx', 'LineWidth', 2, 'MarkerSize', 9)
plot([-8 8], max_past*[1 1], 'k--'), grid on
xlabel('Rear load error in the grip estimate (%)'), ylabel('Time past peak grip (s)')
title('Auto, wet: wrong grip estimate')
if exist('exportgraphics', 'file'), exportgraphics(fig, 'figures/robustness.png', 'Resolution', 200), end
