%% tire_curve.m
% Phase 1: grip against slip for the dry and wet tires (Magic Formula).
% Works on its own. It does not need the Simulink model to be open.
gt3_params;
if ~exist('figures','dir'), mkdir('figures'); end

s = 0:0.001:0.6;                                    % slip from 0 to 60%
[top_dry, i_dry] = max(mf(tire_dry, s));            % most grip and where it is
[top_wet, i_wet] = max(mf(tire_wet, s));

fig = figure('Color', 'w', 'Position', [100 100 800 480]);
if exist('theme', 'file'), theme(fig, 'light'), end
plot(100*s, mf(tire_dry, s), 'LineWidth', 2), hold on, grid on
plot(100*s, mf(tire_wet, s), 'LineWidth', 2)
plot(100*s([i_dry i_wet]), [top_dry top_wet], 'ko', 'MarkerFaceColor', 'k', 'MarkerSize', 6)
text(100*s(i_dry), top_dry + 0.07, sprintf('%.0f%% slip', 100*s(i_dry)), 'HorizontalAlignment', 'center')
text(100*s(i_wet), top_wet + 0.07, sprintf('%.0f%% slip', 100*s(i_wet)), 'HorizontalAlignment', 'center')
ylim([0 1.6]), xlabel('Rear wheel slip (%)'), ylabel('Grip (force / load)')
title('Tire grip peaks at a different slip on each road')
legend('Dry', 'Wet', 'Location', 'southeast')
print(fig, fullfile('figures', 'tire_curve.png'), '-dpng', '-r200');
fprintf('Dry: most grip %.2f at %.1f%% slip\nWet: most grip %.2f at %.1f%% slip\n', top_dry, 100*s(i_dry), top_wet, 100*s(i_wet));
