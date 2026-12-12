function figura_plano(H_a, H_b, tbl_a, tbl_b, t_exit_arr, nombres, dt, out_fig)
if ~isfolder(out_fig), mkdir(out_fig); end
%% GENERAR FIGURA (300 DPI)
%% =========================================================================
set(0, 'DefaultAxesFontName', 'Times New Roman');
set(0, 'DefaultAxesFontSize', 10);
set(0, 'DefaultLineLineWidth', 1.9);

fig = figure('Position', [60 60 1120 740], 'Color', 'w', 'Visible', 'off');
tlo = tiledlayout(2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

cols = {[0.82 0.14 0.14], [0.05 0.40 0.78], [0.06 0.56 0.22]};
stys = {':', '-.', '-'};

% (a) Test A: Lateral Error
nexttile; hold on; grid on; box on;
fill([0 14 14 0], [-0.5 -0.5 0.5 0.5], [0.88 0.88 0.88], ...
    'EdgeColor', 'none', 'DisplayName', '\pm2% Settling Band (\pm0.5 cm)');
yline(0, 'k-', 'LineWidth', 0.8, 'HandleVisibility', 'off');
for i = 1:3
    n = H_a{i}.n_steps; t = (0:n-1)*dt;
    plot(t, 100*H_a{i}.e_d(1:n), stys{i}, 'Color', cols{i}, 'LineWidth', 2.0, ...
        'DisplayName', sprintf('%s (t_s=%.2fs, M_p=%.1f%%)', nombres{i}, tbl_a(i).ts, tbl_a(i).mp));
end
xlim([0 14]); ylim([-4 27]);
xlabel('Time [s]'); ylabel('Lateral Error e_d(t) [cm]');
title('(a) Test A: Lateral Position Step Response (e_d(0) = +25 cm)', 'FontWeight', 'bold');
legend('Location', 'northeast', 'FontSize', 8.5);

% (b) Test A: Transient Heading Response
nexttile; hold on; grid on; box on;
yline(0, 'k-', 'LineWidth', 0.8, 'HandleVisibility', 'off');
for i = 1:3
    n = H_a{i}.n_steps; t = (0:n-1)*dt;
    plot(t, rad2deg(H_a{i}.e_th(1:n)), stys{i}, 'Color', cols{i}, 'LineWidth', 2.0, ...
        'DisplayName', nombres{i});
end
xlim([0 14]); ylim([-35 5]);
xlabel('Time [s]'); ylabel('Heading Error e_\theta(t) [deg]');
title('(b) Test A: Transient Heading Response', 'FontWeight', 'bold');
legend('Location', 'southeast', 'FontSize', 8.5);

% (c) Test B: Post-Curve Heading Recovery
nexttile; hold on; grid on; box on;
fill([-4 0 0 -4], [-10 -10 8 8], [0.95 0.95 0.95], 'EdgeColor', 'none', ...
    'DisplayName', '90^\circ Curve Phase (t < t_{exit})');
xline(0, 'k--', 'LineWidth', 1.1, 'DisplayName', 'Curve-to-Straight Transition');
yline(0, 'k-', 'LineWidth', 0.8, 'HandleVisibility', 'off');
for i = 1:3
    n = H_b{i}.n_steps; t_rel = (0:n-1)*dt - t_exit_arr(i);
    plot(t_rel, rad2deg(H_b{i}.e_th(1:n)), stys{i}, 'Color', cols{i}, 'LineWidth', 2.0, ...
        'DisplayName', sprintf('%s (|e_\\theta|_{max,post}=%.2f^\\circ)', nombres{i}, tbl_b(i).eth_max_post_deg));
end
xlim([-4 10]); ylim([-10 8]);
xlabel('Time Relative to Curve Exit (t - t_{exit}) [s]');
ylabel('Heading Error e_\theta(t) [deg]');
title('(c) Test B: Curve-to-Straight Heading Recovery (t \geq t_{exit})', 'FontWeight', 'bold');
legend('Location', 'northeast', 'FontSize', 8.0);

% (d) Test B: Post-Curve Lateral Error Recovery
nexttile; hold on; grid on; box on;
fill([-4 0 0 -4], [-8.5 -8.5 2.2 2.2], [0.95 0.95 0.95], 'EdgeColor', 'none', ...
    'DisplayName', '90^\circ Curve Phase (t < t_{exit})');
xline(0, 'k--', 'LineWidth', 1.1, 'DisplayName', 'Curve-to-Straight Transition');
yline(0, 'k-', 'LineWidth', 0.8, 'HandleVisibility', 'off');
for i = 1:3
    n = H_b{i}.n_steps; t_rel = (0:n-1)*dt - t_exit_arr(i);
    plot(t_rel, 100*H_b{i}.e_d(1:n), stys{i}, 'Color', cols{i}, 'LineWidth', 2.0, ...
        'DisplayName', sprintf('%s (|e_d|_{max,post}=%.2f cm, E=%.1f J)', nombres{i}, tbl_b(i).ed_max_post_cm, tbl_b(i).E));
end
xlim([-4 10]); ylim([-8.5 2.2]);
xlabel('Time Relative to Curve Exit (t - t_{exit}) [s]');
ylabel('Lateral Error e_d(t) [cm]');
title('(d) Test B: Curve-to-Straight Lateral Error Recovery (t \geq t_{exit})', 'FontWeight', 'bold');
legend('Location', 'southeast', 'FontSize', 8.0);

title(tlo, 'Ideal Flat-Terrain Transient Analysis (No Relief, No Slip): Step & Curve-to-Straight Tests', ...
    'FontWeight', 'bold', 'FontSize', 12);
exportgraphics(fig, fullfile(out_fig, 'fig_step_response_flat.png'), 'Resolution', 300);
close(fig);

end
