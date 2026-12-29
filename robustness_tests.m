%% robustness_tests.m
% Phase 5, Step 1: many cars with random differences from the model the controller was
% designed for. The controller is never told about them.
% It saves after every car. To stop early press Ctrl+C. Run it again to continue.
% Delete robustness.mat first if you want to start over.
n_sets = 4;                         % sets of 120 cars: 40 on each road, 3 runs per car
n_cars = 120*n_sets;

evalc('gt3_params');                % runs the parameters without printing them
mdl    = 'tc_vehicle';  load_system(mdl)
roads  = {'Dry corner exit', 'Wet corner exit', 'Wet patch'};
ctrl   = {'No control', 'Phase 3 (6%)', 'Auto'};
noise_block = find_system(mdl, 'BlockType', 'RandomNumber');
assert(numel(noise_block) == 1, 'Expected one Random Number block, found %d.', numel(noise_block))

% What changes, and by how much
names  = {'Dry grip', 'Wet grip', 'Tire stiffness', 'Mass', 'CG height', 'Engine lag (s)', ...
          'Load transfer lag (s)', 'Cornering share', 'Start speed (km/h)', 'Sensor noise', ...
          'Accel bias (m/s^2)', 'Grip estimate error', 'Wet patch start (s)'};
lowest  = [0.90 0.80 0.80 0.95 0.90 0.03 0.03 0.80 60 0.5 -0.6 -0.08 0.4];
highest = [1.10 1.10 1.20 1.05 1.10 0.08 0.08 0.95 90 2.0  0.6  0.08 1.2];
normal  = [1 1 1 1 1 t_engine t_load corner_use 70 1 accel_bias 0 t_wet];
cars   = [];  seeds = [];
for n = 1:n_sets
    rng(n)                          % same random cars every time. Set 1 is the first 120 cars.
    cars  = [cars; lowest + (highest - lowest).*rand(120, numel(names))]; %#ok<AGROW>
    seeds = [seeds; randi(1e6, 120, 1)]; %#ok<AGROW>
end
road   = mod((0:n_cars-1)', 3) + 1; % dry, wet, wet patch, dry, ...
base   = struct('m', m, 'h', h, 'sd', sensor_sd, 'cfg', mode_cfg, 'dry', tire_dry, 'wet', tire_wet);

% Check that the model uses every value this script changes
need   = {'m','h','Fz_static','t_engine','t_load','drive_share','v0','sensor_sd','accel_bias', ...
          'mode_cfg','mu_road','mu_wet','patch_on','t_wet','t_dry','tc_on'};
used   = Simulink.findVars(mdl);
absent = setdiff(need, {used.Name});
assert(isempty(absent), 'The model does not use: %s. Send this message to Claude.', strjoin(absent, ', '))

% Continue an earlier run if there is one
score = nan(n_cars, 3, 4);          % time to 150 km/h, time past peak grip, sideways grip, peak slip
if isfile('robustness.mat')
    old = load('robustness.mat');
    n   = min(size(old.cars, 1), n_cars);
    if isequal(old.cars(1:n,:), cars(1:n,:)), score(1:n,:,:) = old.score(1:n,:,:); end
    fprintf('%d cars already done\n', nnz(~isnan(score(:,3,1))));
end

todo = find(isnan(score(:,3,1)))';
clock0 = tic;  done = 0;
for car = [0 todo]                  % car 0 = normal values, to check against Phase 4
    if car == 0, x = normal;  rd = 2;  sd = '[1 2 3 4]';
    else,        x = cars(car,:);  rd = road(car);  sd = mat2str(seeds(car) + (0:3));
    end

    % Change the car. The controller keeps its normal settings.
    tire_d = base.dry.*[x(3) 1 x(1) 1];
    tire_w = base.wet.*[x(3) 1 x(2) 1];
    mu_dry = mf(tire_d, slip_bp);  mu_wet = mf(tire_w, slip_bp);
    m = base.m*x(4);  h = base.h*x(5);  Fz_static = m*g*(1-wf);
    t_engine = x(6);  t_load = x(7);
    corner_share = x(8)*(1 - t_corner/t_exit);  drive_share = sqrt(1 - corner_share.^2);
    v0 = x(9)/3.6;
    sensor_sd = base.sd*x(10);  accel_bias = x(11);
    mode_cfg  = base.cfg;
    mode_cfg(12:14) = base.cfg(12:14)*(1 + x(12));      % wrong load makes the grip estimate wrong
    t_wet = x(13);  t_dry = t_wet + 0.5;  patch_on = double(rd == 3);
    if rd == 2, mu_road = mu_wet; else, mu_road = mu_dry; end
    [~, i1] = max(mu_road);  [~, i2] = max(mu_wet);

    for c = 1:3
        if car == 0 && c < 3, continue, end
        tc_on = double(c > 1);
        mode_cfg(1) = 3*(c == 3);                       % 0 = fixed 6%, 3 = Auto
        in  = Simulink.SimulationInput(mdl);
        in  = in.setModelParameter('StopTime', '6');
        in  = in.setBlockParameter(noise_block{1}, 'Seed', sd);
        out = sim(in);
        tt  = out.slip_pct.Time;  y = out.slip_pct.Data(:);
        limit = 100*slip_bp(i1)*ones(size(tt));         % slip with the most grip (%)
        if patch_on, limit(tt >= t_wet & tt < t_dry) = 100*slip_bp(i2); end
        past = sum(diff(tt).*(y(1:end-1) > limit(1:end-1)));
        t150 = out.speed.Time(find(out.speed.Data(:) >= 150, 1));
        if isempty(t150), t150 = Inf; end
        one  = [t150, past, min(out.side_pct.Data(:)), max(y)];
        if car > 0, score(car,c,:) = one; end
    end
    if car == 0
        fprintf('Check with normal values, wet, Auto: %.2f s, peak slip %.1f%% (Phase 4: 4.21 s, 18.3%%)\n', one(1), one(4));
        clock0 = tic;
        continue
    end
    save('robustness.mat', 'cars', 'road', 'score', 'names', 'lowest', 'highest', 'normal', 'roads', 'ctrl')
    done = done + 1;
    if done == 1 || mod(done, 10) == 0
        fprintf('%d of %d cars done, about %.0f minutes left\n', nnz(~isnan(score(:,3,1))), n_cars, toc(clock0)/done*(numel(todo) - done)/60);
    end
end
evalc('gt3_params');                % puts every setting back to normal
fprintf('Finished. Now run robustness_results.\n')
