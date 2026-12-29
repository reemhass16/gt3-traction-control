%% animate_wet_exit.m
% Makes a video of the wet corner exit, with and without traction control.
% It only plays back saved results from phase4_tests.mat. It does not run the model.
% Drawn to scale: car positions, speeds, slip. Not to scale: the wheels turn slower than real
% (both cars by the same amount). The spray only shows when slip is past peak grip.
% The rain, reflections and car details are only for looks. The TC light is on while the
% throttle is below 95%, from the saved throttle data.
clearvars                           % old variables could clash. Saved .mat files are not touched.
slow_1    = 5;                      % start of the run at 1/5 speed
slow_2    = 2;                      % the rest at 1/2 speed
t_switch  = 0.6;                    % when it changes (s)
fps       = 30;                     % frames per second of the video
wheel_vis = [0.25 0.10];            % share of the real wheel speed that is drawn, in each part
hold_end  = 1;                      % seconds to hold the finish
hold_card = 4;                      % seconds to show the results
peak      = 8.8;                    % slip with the most grip on the wet tire (%)
r_tire    = 0.345;                  % tire radius (m)

%% Read the saved runs: 1 = no control, 2 = Auto
P4   = load('phase4_tests.mat');
sims = {P4.runs{2,1}, P4.runs{2,5}};
col  = {[0.80 0.27 0.16], [0.05 0.40 0.75]};
name = {'No traction control', 'Traction control'};
t150 = zeros(1,2);
for q = 1:2
    ts = sims{q}.speed;     [tq, iq] = unique(ts.Time);  vq = ts.Data(iq);  vq = vq(:);
    t150(q) = tq(find(vq >= 150, 1));
    S{q}.t = tq;  S{q}.v = vq;                                                  %#ok<*SAGROW>
    S{q}.x = cumtrapz(tq, vq/3.6);                                              % distance (m)
    ts = sims{q}.slip_pct;  [ta, ia] = unique(ts.Time);  da = ts.Data(ia);  S{q}.s = interp1(ta, da(:), tq);
    ts = sims{q}.side_pct;  [ta, ia] = unique(ts.Time);  da = ts.Data(ia);  S{q}.g = interp1(ta, da(:), tq);
    if q == 1
        S{q}.u = ones(size(tq));                                                % full throttle
    else
        try, ts = sims{q}.throttle_act; catch, ts = sims{q}.throttle; end       % after the engine lag
        [ta, ia] = unique(ts.Time);  da = ts.Data(ia);  S{q}.u = interp1(ta, da(:), tq);
    end
    vis = wheel_vis(1 + (tq > t_switch));  vis = vis(:);
    S{q}.front = cumtrapz(tq, vis.*vq/3.6)/r_tire;                              % front wheel angle (rad)
    S{q}.rear  = cumtrapz(tq, vis.*vq/3.6.*(1 + S{q}.s/100))/r_tire;            % rear wheel angle (rad)
end
t_end  = max(t150);
frames = [0:1/(fps*slow_1):t_switch, t_switch+1/(fps*slow_2):1/(fps*slow_2):t_end, t_end + 0.01];
at     = @(q, f, tt) interp1(S{q}.t, S{q}.(f), tt);

%% Car shape, side view (m). x = 0 is the rear axle.
body = [-.95 .16; -1.00 .50; -.96 .78; -.55 .86; .00 .92; .45 1.04; .95 1.15; 1.35 1.15; 1.70 1.04; ...
        2.15 .84; 2.70 .78; 3.15 .68; 3.50 .50; 3.68 .28; 3.70 .10; 3.20 .08; -.55 .08];
glass = [.62 .98; .98 1.09; 1.33 1.09; 1.60 1.02; 1.95 .86; .80 .84];
wing  = [-1.15 1.24; -.62 1.20; -.62 1.25; -1.15 1.31];
post  = [-.88 1.24; -.80 1.24; -.66 .84; -.76 .84];
stripe = [-.98 .56; 3.42 .56; 3.33 .62; -.97 .64];
skirt  = [.42 .08; 2.28 .08; 2.28 .17; .42 .17];
split  = [3.05 .03; 3.86 .03; 3.86 .08; 3.05 .10];          % front splitter
diffu  = [-1.06 .10; -.60 .05; -.60 .16; -.97 .26];         % rear diffuser
vent_1 = [.50 .70; .84 .74; .76 .88; .54 .84];              % side intake
vent_2 = [2.42 .66; 2.66 .66; 2.58 .78; 2.36 .80];          % behind the front wheel
light  = [3.22 .60; 3.45 .50; 3.36 .47; 3.12 .55];          % headlight
tail   = [-1.00 .66; -.88 .68; -.88 .75; -.97 .74];
door   = [.98 .22; 1.00 .22; .98 .84; .96 .84];
dark = [.13 .14 .16];  white = [.97 .97 .97];
parts = {post, dark; wing, dark; diffu, dark; body, []; stripe, white; skirt, dark; split, dark; ...
         vent_1, dark; vent_2, dark; door, dark; glass, [.16 .21 .27]; light, [1 .96 .72]; tail, [.95 .10 .08]};
mirror = [body(:,1), -.55*body(:,2)];                       % reflection on the wet road
wheel_x = [0 2.722];
dash_y = [-.30 -.30 -.24 -.24];         % road markings and roadside posts
pole_y = [.42 .42 1.05 1.05];
a = linspace(0, 2*pi, 40);

%% Picture
W = 18;                             % width of road shown (m)
fig = figure('Visible', 'off', 'Units', 'pixels', 'Position', [50 50 1280 720], 'Color', 'w', ...
             'PaperUnits', 'inches', 'PaperPosition', [0 0 12.8 7.2], 'InvertHardcopy', 'off');
if exist('theme', 'file'), theme(fig, 'light'), end
top = axes('Position', [0 0.92 1 0.08], 'XLim', [0 1], 'YLim', [0 1], 'Visible', 'off');
text(0.02, 0.45, 'GT3 traction control: wet corner exit', 'FontSize', 19, 'FontWeight', 'bold', 'Parent', top)
clock_txt = text(0.98, 0.45, '', 'FontSize', 15, 'HorizontalAlignment', 'right', 'Parent', top);

for q = 1:2
    ax(q) = axes('Position', [0 0.92-0.265*q 1 0.255], 'XLim', [0 W], 'YLim', [-.45 2.13], 'Visible', 'off'); %#ok<*SAGROW>
    hold(ax(q), 'on')
    patch([0 W W 0], [-.45 -.45 2.13 2.13], [.84 .87 .90], 'EdgeColor', 'none', 'Parent', ax(q))
    patch([0 W W 0], [-.45 -.45 .30 .30], [.27 .30 .34], 'EdgeColor', 'none', 'Parent', ax(q))      % road
    patch([0 W W 0], [.30 .30 .42 .42], [.68 .71 .74], 'EdgeColor', 'none', 'Parent', ax(q))        % curb
    for n = 1:8
        dash(q,n) = patch([0 0 0 0], dash_y, [1 1 1], 'EdgeColor', 'none', 'Parent', ax(q));
        pole(q,n) = patch([0 0 0 0], pole_y, [.60 .64 .68], 'EdgeColor', 'none', 'Parent', ax(q));
    end
    for n = 1:6
        spray(q,n) = patch(zeros(1,40), zeros(1,40), [.95 .97 1.0], 'EdgeColor', 'none', 'FaceAlpha', .75, 'Parent', ax(q));
    end
    h_mir(q) = patch(mirror(:,1)', mirror(:,2)', col{q}, 'EdgeColor', 'none', 'FaceAlpha', .30, 'Parent', ax(q));
    for n = 1:size(parts,1)
        c = parts{n,2};  if isempty(c), c = col{q}; end
        h_part(q,n) = patch(parts{n,1}(:,1)', parts{n,1}(:,2)', c, 'EdgeColor', 'none', 'Parent', ax(q));
    end
    for n = 1:2
        h_arch(q,n) = patch(a, a, [.10 .10 .12], 'EdgeColor', 'none', 'Parent', ax(q));
        h_tire(q,n) = patch(a, a, [.20 .20 .22], 'EdgeColor', [.05 .05 .06], 'Parent', ax(q));
        h_rim(q,n)  = patch(a, a, [.86 .87 .89], 'EdgeColor', 'none', 'Parent', ax(q));
        h_spk(q,n)  = plot(ax(q), [0 0], [0 0], 'Color', [.25 .26 .30], 'LineWidth', 2.5);
        h_mark(q,n) = plot(ax(q), [0 0], [0 0], 'Color', [1 .75 0], 'LineWidth', 4);             % shows the rotation
    end
    h_rain(q) = plot(ax(q), 0, 0, 'Color', [.97 .98 1], 'LineWidth', 1);
    text(.35, 1.80, name{q}, 'FontSize', 18, 'FontWeight', 'bold', 'Color', col{q}, 'Parent', ax(q))
    speed_txt(q) = text(W-.35, 1.80, '', 'FontSize', 17, 'FontWeight', 'bold', 'HorizontalAlignment', 'right', 'Parent', ax(q));
    tc_box(q) = patch([5.05 6.15 6.15 5.05], [1.62 1.62 1.98 1.98], [.72 .75 .78], 'EdgeColor', 'none', 'Parent', ax(q));
    tc_txt(q) = text(5.60, 1.80, 'TC', 'FontSize', 14, 'FontWeight', 'bold', 'Color', 'w', 'HorizontalAlignment', 'center', 'Parent', ax(q));
    warn_txt(q)  = text(10.6, 1.80, '', 'FontSize', 18, 'FontWeight', 'bold', 'HorizontalAlignment', 'center', 'Parent', ax(q));
end
set(tc_txt(1), 'String', 'TC OFF', 'FontSize', 11)

% Results, shown at the end over the two roads
card = axes('Position', [0 0.39 1 0.53], 'XLim', [0 1], 'YLim', [0 1], 'Visible', 'off');
card_h = patch([0 1 1 0], [0 0 1 1], [.10 .13 .18], 'EdgeColor', 'none', 'Parent', card);
big   = {sprintf('%.2f s faster', round(100*t150(1))/100 - round(100*t150(2))/100), ...
         sprintf('%.1f m ahead', at(2,'x',frames(end)) - at(1,'x',frames(end))), ...
         sprintf('%.0f%% peak slip', max(S{2}.s))};
small = {'70 to 150 km/h', 'when the other car hits 150 km/h', sprintf('instead of %.0f%%', max(S{1}.s))};
card_h = [card_h, text(.5, .86, 'With traction control', 'FontSize', 22, 'FontWeight', 'bold', 'Color', 'w', 'HorizontalAlignment', 'center', 'Parent', card)];
for n = 1:3
    card_h = [card_h, text((2*n-1)/6, .54, big{n}, 'FontSize', 28, 'FontWeight', 'bold', 'Color', [.45 .75 1], 'HorizontalAlignment', 'center', 'Parent', card)];
    card_h = [card_h, text((2*n-1)/6, .36, small{n}, 'FontSize', 15, 'Color', [.88 .90 .93], 'HorizontalAlignment', 'center', 'Parent', card)];
end
card_h = [card_h, text(.5, .10, 'Simulated in MATLAB and Simulink with public GT3 car data and estimates', 'FontSize', 12, 'Color', [.70 .74 .79], 'HorizontalAlignment', 'center', 'Parent', card)];
set(card_h, 'Visible', 'off')

field = {'s', 'u', 'g'};  scale = [1 100 1];  ymax = [90 105 105];
label = {'Rear wheel slip (%)', 'Throttle after engine lag (%)', 'Sideways grip left (%)'};
for n = 1:3
    pl(n) = axes('Position', [0.045+0.325*(n-1) 0.085 0.285 0.235], 'FontSize', 11, 'XLim', [0 t_end], 'YLim', [0 ymax(n)]);
    hold(pl(n), 'on'), grid(pl(n), 'on')
    title(pl(n), label{n}, 'FontSize', 13), xlabel(pl(n), 'Time (s)')
    if n == 1
        plot(pl(n), [0 t_end], peak*[1 1], 'k--')
        text(t_end*.98, peak+6, 'most grip', 'FontSize', 10, 'HorizontalAlignment', 'right', 'Parent', pl(n))
    end
    for q = 1:2
        trace(n,q) = plot(pl(n), 0, 0, 'Color', col{q}, 'LineWidth', 2.4);
        tip(n,q)   = plot(pl(n), 0, 0, 'o', 'Color', col{q}, 'MarkerFaceColor', col{q}, 'MarkerSize', 7);
    end
end

%% Draw every frame
if ~exist('figures', 'dir'), mkdir('figures'), end
vid = VideoWriter('figures/wet_exit.mp4', 'MPEG-4');
vid.FrameRate = fps;  vid.Quality = 95;
open(vid)
gif  = 'figures/wet_exit.gif';
rain = [mod((1:70)*.618, 1); mod((1:70)*.755 + .13, 1)];      % spread out start points
move = @(h, xy, x0) set(h, 'XData', xy(:,1)' + x0, 'YData', xy(:,2)');
half = @(p) uint8((double(p(1:2:end,1:2:end,:)) + double(p(2:2:end,1:2:end,:)) + double(p(1:2:end,2:2:end,:)) + double(p(2:2:end,2:2:end,:)))/4);
started = tic;
for f = 1:numel(frames)
    tt   = frames(f);
    lead = max(at(1,'x',tt), at(2,'x',tt));
    cam  = lead - (W - 5.4);                            % keeps the leading car near the right side
    for q = 1:2
        x0 = at(q,'x',tt) - cam;                        % rear axle on the screen
        s  = at(q,'s',tt);  v = at(q,'v',tt);
        for n = 1:8
            d = mod((n-1)*3 - cam, 24) - 3;
            set(dash(q,n), 'XData', d + [0 1.4 1.4 0], 'YData', dash_y)
            set(pole(q,n), 'XData', d + [0 .08 .08 0], 'YData', pole_y)
        end
        move(h_mir(q), mirror, x0);
        for n = 1:size(parts,1), move(h_part(q,n), parts{n,1}, x0); end
        rx = W*mod(rain(1,:) - .012*f, 1);  ry = -.45 + 2.58*mod(rain(2,:) - .055*f, 1);
        set(h_rain(q), 'XData', reshape([rx; rx+.07; nan(1,70)], 1, []), 'YData', reshape([ry; ry+.17; nan(1,70)], 1, []))
        ang = [at(q,'rear',tt), at(q,'front',tt)];
        for n = 1:2
            cx = x0 + wheel_x(n);
            set(h_arch(q,n), 'XData', cx + .41*cos(a),  'YData', r_tire + .41*sin(a))
            set(h_tire(q,n), 'XData', cx + r_tire*cos(a), 'YData', r_tire + r_tire*sin(a))
            set(h_rim(q,n),  'XData', cx + .23*cos(a),  'YData', r_tire + .23*sin(a))
            sp = -ang(n) + (0:4)*2*pi/5;
            set(h_spk(q,n), 'XData', reshape([cx+0*sp; cx+.22*cos(sp); nan(1,5)], 1, []), ...
                            'YData', reshape([r_tire+0*sp; r_tire+.22*sin(sp); nan(1,5)], 1, []))
            set(h_mark(q,n), 'XData', cx + [.10 .22]*cos(sp(1)), 'YData', r_tire + [.10 .22]*sin(sp(1)))
        end
        wild = max(0, min(1, (s - peak)/50));           % 0 = holding, 1 = spinning hard
        for n = 1:6
            ph  = mod(n/6 + 1.7*tt, 1);                 % each puff moves back and fades out
            rad = wild^.5*(.10 + .38*ph)*(ph < .97);
            set(spray(q,n), 'XData', x0 - .25 - 2.6*ph + rad*cos(a), 'YData', .16 + .50*ph + rad*sin(a), 'FaceAlpha', .8*(1-ph))
        end
        set(speed_txt(q), 'String', sprintf('%.0f km/h', v))
        u = at(q,'u',tt);                               % throttle after the engine lag, 0 to 1
        if q == 2 && u < .95, set(tc_box(2), 'FaceColor', [1 .62 0]), elseif q == 2, set(tc_box(2), 'FaceColor', [.72 .75 .78]), end
        red = [.75 .12 .08];  blue = [.03 .30 .60];  grey = [.25 .28 .32];
        if tt >= t150(q),        msg = sprintf('150 km/h in %.2f s', t150(q));            c = [.05 .40 .15];
        elseif q == 2 && u < .6, msg = sprintf('Controller cut throttle to %.0f%%', 100*u); c = blue;
        elseif s > peak,         msg = sprintf('Rear wheels spinning: %.0f%% slip', s);   c = red;
        elseif q == 2 && u < .95, msg = sprintf('Holding %.0f%% slip', s);                c = blue;
        else,                    msg = sprintf('%.0f%% slip', s);                         c = grey;
        end
        set(warn_txt(q), 'String', msg, 'Color', c)
        for n = 1:3
            w = S{q}.t <= tt;
            set(trace(n,q), 'XData', S{q}.t(w), 'YData', scale(n)*S{q}.(field{n})(w))
            set(tip(n,q), 'XData', min(tt, t_end), 'YData', scale(n)*at(q, field{n}, tt))
        end
    end
    if tt <= t_switch, rate = slow_1; else, rate = slow_2; end
    gap = at(2,'x',tt) - at(1,'x',tt);
    set(clock_txt, 'String', sprintf('%.2f s   |   gap %.1f m   |   shown at 1/%d speed', tt, max(gap, 0), rate))

    im = print(fig, '-RGBImage', '-r100');
    im = im(1:2*floor(end/2), 1:2*floor(end/2), :);     % video needs even sizes
    if f == numel(frames), copies = hold_end*fps; else, copies = 1; end
    for n = 1:copies, writeVideo(vid, im); end

    if mod(f, 3) == 1 || f == numel(frames)             % smaller GIF for the GitHub page
        [ix, map] = rgb2ind(half(im), 64);
        wait = 3/fps;  if f == numel(frames), wait = hold_end; end
        if f == 1, imwrite(ix, map, gif, 'gif', 'LoopCount', Inf, 'DelayTime', wait)
        else,      imwrite(ix, map, gif, 'gif', 'WriteMode', 'append', 'DelayTime', wait), end
    end
    if f == 10, fprintf('Making the video, about %.0f minutes\n', ceil(toc(started)/10*numel(frames)/60)); end
end

%% Results screen
set(card_h, 'Visible', 'on')
im = print(fig, '-RGBImage', '-r100');
im = im(1:2*floor(end/2), 1:2*floor(end/2), :);
for n = 1:hold_card*fps, writeVideo(vid, im); end
[ix, map] = rgb2ind(half(im), 64);
imwrite(ix, map, gif, 'gif', 'WriteMode', 'append', 'DelayTime', hold_card)
close(vid), close(fig)
fprintf('Saved figures/wet_exit.mp4 and figures/wet_exit.gif. Final gap: %.1f m\n', gap)
