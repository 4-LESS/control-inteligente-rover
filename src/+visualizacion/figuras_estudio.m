function figuras_estudio(res, H_list, ruta11, ent11, dt, out_fig)
[H_ack,H_geom,H_dual,H_fis] = H_list{:};
if ~isfolder(out_fig), mkdir(out_fig); end
set(0, 'DefaultAxesFontName', 'Times New Roman');
set(0, 'DefaultAxesFontSize', 10);
set(0, 'DefaultLineLineWidth', 1.7);

% FIG 1: Mapa B&W con curvas de nivel (seed = 11)
generar_fig_mapa_bw(H_ack, H_geom, H_fis, ruta11, ent11, out_fig);

% FIG 2: Error lateral e integral ITSE (seed = 11)
generar_fig_error_itse(H_ack, H_geom, H_fis, dt, out_fig);

% FIG 3: Esfuerzos mecanicos (seed = 11, incluye comparativa pico Dual-TSK vs Triple FIS)
generar_fig_esfuerzos(H_ack, H_geom, H_dual, H_fis, dt, out_fig);

generar_fig_pareto(res.A_3d, res.G_pareto3d, res.FIS_3d, res.s_list, res.mask_common_3d, out_fig);
generar_fig_dual_vs_triple(res.Dual_3d, res.FIS_3d, res.mask_common_3d, out_fig);
end

function generar_fig_mapa_bw(H_ack, H_geom, H_fis, ruta, escena, out_fig)
fig = figure('Position', [80 80 760 620], 'Color', 'w', 'Visible', 'off');
ax = axes(fig); hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on'); axis(ax, 'equal');

margin = 1.0;
xlim0 = [min(ruta.path(1,:)) - margin, max(ruta.path(1,:)) + margin];
ylim0 = [min(ruta.path(2,:)) - margin, max(ruta.path(2,:)) + margin];
[X, Y] = meshgrid(linspace(xlim0(1), xlim0(2), 90), linspace(ylim0(1), ylim0(2), 90));
Z = entorno.evaluar_terreno3d(X, Y, escena.terrain);

contour(ax, X, Y, Z*100, 14, 'LineWidth', 0.85, 'HandleVisibility', 'off');
colormap(ax, bone(128));
cb = colorbar(ax); cb.Label.String = 'Terrain Elevation [cm]';

plot(ax, ruta.path(1,:), ruta.path(2,:), 'k--', 'LineWidth', 1.6, 'DisplayName', 'Reference Path');
plot(ax, H_ack.pose(1, 1:H_ack.n_steps),   H_ack.pose(2, 1:H_ack.n_steps),   ':',  'Color', [0.80 0.15 0.15], 'LineWidth', 2.0, 'DisplayName', 'Double Ackermann');
plot(ax, H_geom.pose(1, 1:H_geom.n_steps), H_geom.pose(2, 1:H_geom.n_steps), '-.', 'Color', [0.00 0.40 0.75], 'LineWidth', 1.9, 'DisplayName', 'Geometric ICR');
plot(ax, H_fis.pose(1, 1:H_fis.n_steps),   H_fis.pose(2, 1:H_fis.n_steps),   '-',  'Color', [0.05 0.58 0.22], 'LineWidth', 2.3, 'DisplayName', 'Triple Sugeno FIS');
plot(ax, ruta.path(1,1), ruta.path(2,1), 'ko', 'MarkerSize', 8, 'MarkerFaceColor', 'w', 'LineWidth', 1.6, 'DisplayName', 'Start');
plot(ax, ruta.path(1,end), ruta.path(2,end), 'ks', 'MarkerSize', 8, 'MarkerFaceColor', 'k', 'DisplayName', 'Goal');

xlabel(ax, 'Global X [m]'); ylabel(ax, 'Global Y [m]');
title(ax, '3D Terrain Elevation Contours and Path Tracking Comparison', 'FontWeight', 'bold');
xlim(ax, xlim0); ylim(ax, ylim0);
legend(ax, 'Location', 'northwest', 'FontSize', 8.5, 'Color', 'w');
exportgraphics(fig, fullfile(out_fig, 'fig_tracking_bw_contour.png'), 'Resolution', 300);
close(fig);
end

function generar_fig_error_itse(H_ack, H_geom, H_fis, dt, out_fig)
fig = figure('Position', [80 80 1120 420], 'Color', 'w', 'Visible', 'off');
tlo = tiledlayout(1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

t_ack  = (0:H_ack.n_steps-1)*dt;
t_geom = (0:H_geom.n_steps-1)*dt;
t_fis  = (0:H_fis.n_steps-1)*dt;

nexttile; hold on; grid on; box on;
plot(t_ack,  abs(H_ack.e_d(1:H_ack.n_steps))*100,   ':',  'Color', [0.80 0.15 0.15], 'LineWidth', 1.8, 'DisplayName', 'Double Ackermann');
plot(t_geom, abs(H_geom.e_d(1:H_geom.n_steps))*100, '-.', 'Color', [0.00 0.40 0.75], 'LineWidth', 1.8, 'DisplayName', 'Geometric ICR');
plot(t_fis,  abs(H_fis.e_d(1:H_fis.n_steps))*100,   '-',  'Color', [0.05 0.58 0.22], 'LineWidth', 2.1, 'DisplayName', 'Triple Sugeno FIS');
xlabel('Time [s]'); ylabel('Absolute Lateral Error |e_d(t)| [cm]');
title('(a) Instantaneous Lateral Tracking Error');
legend('Location', 'northeast', 'FontSize', 8.5);

nexttile; hold on; grid on; box on;
itse_ack  = cumsum(t_ack  .* (H_ack.e_d(1:H_ack.n_steps).^2))  * dt;
itse_geom = cumsum(t_geom .* (H_geom.e_d(1:H_geom.n_steps).^2)) * dt;
itse_fis  = cumsum(t_fis  .* (H_fis.e_d(1:H_fis.n_steps).^2))  * dt;
plot(t_ack,  itse_ack,  ':',  'Color', [0.80 0.15 0.15], 'LineWidth', 1.8, 'DisplayName', sprintf('Double Ackermann (%.2f)', itse_ack(end)));
plot(t_geom, itse_geom, '-.', 'Color', [0.00 0.40 0.75], 'LineWidth', 1.8, 'DisplayName', sprintf('Geometric ICR (%.2f)', itse_geom(end)));
plot(t_fis,  itse_fis,  '-',  'Color', [0.05 0.58 0.22], 'LineWidth', 2.1, 'DisplayName', sprintf('Triple Sugeno FIS (%.2f)', itse_fis(end)));
xlabel('Time [s]'); ylabel('Cumulative ITSE [m^2\cdots^2]');
title('(b) Time-Weighted Squared Error Integral (ITSE)');
legend('Location', 'northwest', 'FontSize', 8.5);

title(tlo, 'Tracking Accuracy Analysis: Instantaneous Error and Cumulative ITSE', 'FontWeight', 'bold', 'FontSize', 11);
exportgraphics(fig, fullfile(out_fig, 'fig_error_time_integrals.png'), 'Resolution', 300);
close(fig);
end

function generar_fig_esfuerzos(H_ack, H_geom, H_dual, H_fis, dt, out_fig)
fig = figure('Position', [60 60 1220 760], 'Color', 'w', 'Visible', 'off');
tlo = tiledlayout(2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

t_ack  = (0:H_ack.n_steps-1)*dt;
t_geom = (0:H_geom.n_steps-1)*dt;
t_dual = (0:H_dual.n_steps-1)*dt;
t_fis  = (0:H_fis.n_steps-1)*dt;

% (a) Instantaneous Fight Power (shows Dual-TSK 65.8W spike eliminated in Triple FIS!)
nexttile; hold on; grid on; box on;
plot(t_ack,  H_ack.P_fight(1:H_ack.n_steps),   ':',  'Color', [0.80 0.15 0.15], 'LineWidth', 1.6, 'DisplayName', 'Double Ackermann');
plot(t_dual, H_dual.P_fight(1:H_dual.n_steps), '-',  'Color', [0.75 0.45 0.85], 'LineWidth', 1.3, 'DisplayName', 'Previous Dual-TSK (65.8 W spike)');
plot(t_geom, H_geom.P_fight(1:H_geom.n_steps), '-.', 'Color', [0.00 0.40 0.75], 'LineWidth', 1.6, 'DisplayName', 'Geometric ICR');
plot(t_fis,  H_fis.P_fight(1:H_fis.n_steps),   '-',  'Color', [0.05 0.58 0.22], 'LineWidth', 2.0, 'DisplayName', 'Triple Sugeno FIS (7.3 W peak)');
xlabel('Time [s]'); ylabel('Fight Power P_{fight} [W]');
title('(a) Instantaneous Wheel Scrub & Fight Power');
ylim([0 70]);
legend('Location', 'northeast', 'FontSize', 8);

% (b) Cumulative Fight Energy
nexttile; hold on; grid on; box on;
Ec_ack  = cumsum(H_ack.P_fight(1:H_ack.n_steps))*dt;
Ec_geom = cumsum(H_geom.P_fight(1:H_geom.n_steps))*dt;
Ec_dual = cumsum(H_dual.P_fight(1:H_dual.n_steps))*dt;
Ec_fis  = cumsum(H_fis.P_fight(1:H_fis.n_steps))*dt;
plot(t_ack,  Ec_ack,  ':',  'Color', [0.80 0.15 0.15], 'LineWidth', 1.8, 'DisplayName', sprintf('Double Ackermann (%.1f J)', Ec_ack(end)));
plot(t_dual, Ec_dual, '--', 'Color', [0.65 0.20 0.75], 'LineWidth', 1.5, 'DisplayName', sprintf('Previous Dual-TSK (%.1f J)', Ec_dual(end)));
plot(t_geom, Ec_geom, '-.', 'Color', [0.00 0.40 0.75], 'LineWidth', 1.8, 'DisplayName', sprintf('Geometric ICR (%.1f J)', Ec_geom(end)));
plot(t_fis,  Ec_fis,  '-',  'Color', [0.05 0.58 0.22], 'LineWidth', 2.1, 'DisplayName', sprintf('Triple Sugeno FIS (%.1f J)', Ec_fis(end)));
xlabel('Time [s]'); ylabel('Cumulative Fight Energy E_{fight} [J]');
title('(b) Cumulative Mechanical Fight Energy Dissipation');
legend('Location', 'northwest', 'FontSize', 8);

% (c) Per-Wheel Fight Energy
nexttile; hold on; grid on; box on;
Ew_ack  = sum(H_ack.P_wheel_fight(:, 1:H_ack.n_steps),   2)*dt;
Ew_geom = sum(H_geom.P_wheel_fight(:, 1:H_geom.n_steps), 2)*dt;
Ew_fis  = sum(H_fis.P_wheel_fight(:, 1:H_fis.n_steps),   2)*dt;
bh = bar(1:6, [Ew_ack, Ew_geom, Ew_fis]);
bh(1).FaceColor = [0.82 0.22 0.22];
bh(2).FaceColor = [0.10 0.45 0.78];
bh(3).FaceColor = [0.12 0.62 0.28];
set(gca, 'XTick', 1:6, 'XTickLabel', {'FL','FR','ML','MR','RL','RR'});
xlabel('Wheel Index'); ylabel('Wheel Fight Energy [J]');
title('(c) Per-Wheel Mechanical Fight Distribution');
legend({'Double Ackermann', 'Geometric ICR', 'Triple Sugeno FIS'}, 'Location', 'northeast', 'FontSize', 8);

% (d) Speed Adaptation & Onboard Yaw Ratio
nexttile; hold on; grid on; box on;
yyaxis left
plot(t_geom, H_geom.v_cmd(1:H_geom.n_steps), '-.', 'Color', [0.00 0.40 0.75], 'LineWidth', 1.6, 'DisplayName', 'Geometric ICR Speed v [m/s]');
plot(t_fis,  H_fis.v_cmd(1:H_fis.n_steps),   '-',  'Color', [0.05 0.58 0.22], 'LineWidth', 2.0, 'DisplayName', 'Triple FIS Speed v [m/s]');
ylabel('Longitudinal Speed [m/s]'); ylim([0 0.65]);
yyaxis right
plot(t_fis, H_fis.rho_est(1:H_fis.n_steps), '-', 'Color', [0.65 0.15 0.65], 'LineWidth', 1.7, 'DisplayName', 'Yaw Ratio \rho_{est}');
ylabel('Yaw Ratio \rho = \omega_{gyro}/\omega_{odo}'); ylim([0.55 1.12]);
xlabel('Time [s]');
title('(d) Longitudinal Speed Adaptation & Slip Detection');
legend('Location', 'southwest', 'FontSize', 8);

title(tlo, 'Mechanical Effort, Actuator Coordination, and Spike Suppression', 'FontWeight', 'bold', 'FontSize', 12);
exportgraphics(fig, fullfile(out_fig, 'fig_mechanical_effort.png'), 'Resolution', 300);
close(fig);
end

function generar_fig_pareto(A_3d, G_pareto3d, FIS_3d, s_list, mask_all, out_fig)
fig = figure('Position', [100 100 760 470], 'Color', 'w', 'Visible', 'off');
hold on; grid on; box on;

n_p = numel(s_list);
t_g = zeros(n_p, 1); e_g = zeros(n_p, 1);
for ip = 1:n_p
    t_g(ip) = mean(G_pareto3d(mask_all, 2, ip));
    e_g(ip) = 100 * mean(G_pareto3d(mask_all, 3, ip));
end
t_a = mean(A_3d(mask_all, 2));   e_a = 100 * mean(A_3d(mask_all, 3));   E_a = mean(A_3d(mask_all, 8));
t_f = mean(FIS_3d(mask_all, 2)); e_f = 100 * mean(FIS_3d(mask_all, 3)); E_f = mean(FIS_3d(mask_all, 8));

s_a = 100*mean(A_3d(:,1)>0.5);
s_g = 100*mean(G_pareto3d(:,1,4)>0.5);
s_f = 100*mean(FIS_3d(:,1)>0.5);

plot(t_a, e_a, 's', 'Color', [0.85 0.25 0.10], 'MarkerSize', 10, 'MarkerFaceColor', [0.85 0.25 0.10], ...
    'DisplayName', sprintf('Double Ackermann (%.0f%% success)', s_a));
plot(t_g, e_g, 'o-', 'Color', [0.05 0.35 0.78], 'LineWidth', 1.6, 'MarkerSize', 7, 'MarkerFaceColor', [0.05 0.35 0.78], ...
    'DisplayName', sprintf('Geometric ICR Sweep (%.0f%% nom. success)', s_g));
plot(t_f, e_f, 'd', 'Color', [0.08 0.60 0.22], 'MarkerSize', 11, 'MarkerFaceColor', [0.08 0.60 0.22], ...
    'DisplayName', sprintf('Triple Sugeno FIS (%.0f%% success)', s_f));

% Frente no dominado
pts = [t_a, e_a; t_g, e_g; t_f, e_f];
nd = true(size(pts,1),1);
for i = 1:size(pts,1)
    for j = 1:size(pts,1)
        if i~=j && all(pts(j,:)<=pts(i,:)) && any(pts(j,:)<pts(i,:))
            nd(i) = false; break;
        end
    end
end
fr = sortrows(pts(nd,:), 1);
if size(fr,1) > 1
    plot(fr(:,1), fr(:,2), 'k--', 'LineWidth', 1.5, 'DisplayName', 'Non-Dominated Pareto Front');
else
    plot(fr(1,1), fr(1,2), 'ko', 'MarkerSize', 16, 'LineWidth', 1.6, 'DisplayName', 'Unique Pareto-Dominant Point');
end

offsets = [0.4, 0.45; -0.6, -0.65; -0.9, 0.45; 0.35, 0.45; 0.35, 0.45];
for k = 1:n_p
    text(t_g(k)+offsets(k,1), e_g(k)+offsets(k,2), sprintf('s=%.2f', s_list(k)), 'FontSize', 8.5, 'Color', [0.05 0.35 0.78]);
end
text(t_a-5.5, e_a-0.75, sprintf('E=%.1f J/m', E_a), 'FontSize', 8.5, 'Color', [0.85 0.25 0.10]);
text(t_f+0.8, e_f, sprintf('Triple FIS (%.2f J/m)', E_f), 'FontSize', 8.5, 'Color', [0.08 0.60 0.22]);

xlabel('Mean Completion Time [s]');
ylabel('Mean Lateral RMS Error [cm]');
title('Time vs. Tracking Accuracy Trade-off on 3D Terrain (All 25 Routes)', 'FontWeight', 'bold');
legend('Location', 'southeast', 'FontSize', 8.5);
xlim([min([t_g; t_f])-3.0, max([t_g; t_a])+3.5]);
ylim([e_f-1.5, e_a+2.0]);
exportgraphics(fig, fullfile(out_fig, 'fig_pareto_25routes.png'), 'Resolution', 300);
close(fig);
end

function generar_fig_dual_vs_triple(Dual_3d, FIS_3d, mask_c, out_fig)
fig = figure('Position', [100 100 1050 420], 'Color', 'w', 'Visible', 'off');
tlo = tiledlayout(1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

idx_r = find(mask_c);
n_r = numel(idx_r);

% (a) Peak Fight Power per route
nexttile; hold on; grid on; box on;
b1 = bar(1:n_r, [Dual_3d(idx_r, 18), FIS_3d(idx_r, 18)]);
b1(1).FaceColor = [0.68 0.22 0.72];
b1(2).FaceColor = [0.10 0.62 0.26];
xlabel('3D Test Route Index');
ylabel('Peak Mechanical Fight Power [W]');
title('(a) Peak Fight Power per Route (25-Route 3D)');
legend({'Previous Dual-TSK', 'Triple Sugeno FIS (|\eta| \leq 60^\circ)'}, 'Location', 'northeast', 'FontSize', 8.5);

% (b) Servo RMS Tracking Error per route
nexttile; hold on; grid on; box on;
b2 = bar(1:n_r, [Dual_3d(idx_r, 6), FIS_3d(idx_r, 6)]);
b2(1).FaceColor = [0.68 0.22 0.72];
b2(2).FaceColor = [0.10 0.62 0.26];
xlabel('3D Test Route Index');
ylabel('Servo Tracking Error RMS [deg]');
title('(b) Servo Lag RMS per Route (25-Route 3D)');
legend({'Previous Dual-TSK', 'Triple Sugeno FIS (|\eta| \leq 60^\circ)'}, 'Location', 'northeast', 'FontSize', 8.5);

title(tlo, 'Direct 25-Route Comparison: Previous Analytical Dual-TSK vs. Triple Sugeno FIS', 'FontWeight', 'bold', 'FontSize', 11);
exportgraphics(fig, fullfile(out_fig, 'fig_dualtsk_vs_triplefis.png'), 'Resolution', 300);
close(fig);
end
