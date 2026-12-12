function figuras_fis(fis_bundle, cfg, H_ack, H_geom, H_fis, ruta, escena, dir_fig)
if ~isfolder(dir_fig), mkdir(dir_fig); end
set(0, 'DefaultAxesFontName', 'Arial');
set(0, 'DefaultAxesFontSize', 10);
set(0, 'DefaultLineLineWidth', 1.8);

graficar_mfs_fis1(fis_bundle.fis_steering, dir_fig);
graficar_mfs_fis2(fis_bundle.fis_regularization, dir_fig);
graficar_mfs_fis3(fis_bundle.fis_speed, dir_fig);

graficar_superficies_fis1(fis_bundle.fis_steering, cfg.controlador.fc, dir_fig);
graficar_superficies_fis2(fis_bundle.fis_regularization, dir_fig);
graficar_superficies_fis3(fis_bundle.fis_speed, dir_fig);

graficar_comparacion_simulacion(H_ack, H_geom, H_fis, ruta, escena, cfg, dir_fig);

end

%% =========================================================================
%% FIGURAS DE FUNCIONES DE MEMBRESIA (EN INGLES, CON PARES COMPLEMENTARIOS)
%% =========================================================================
function graficar_mfs_fis1(fis, out_dir)
fig = figure('Name', 'FIS1_MFs', 'Position', [80 80 1250 390], 'Color', 'w', 'Visible', 'off');

xlabels = { ...
    'Heading Error Magnitude |e_\theta| [rad]', ...
    'Normalized Lateral Error |e_{lat}| [rad]', ...
    'Yaw Slip Loss Index (1 - \rho_{est}) [-]' ...
};
subtitles = { ...
    '(a) Input 1: Heading Error', ...
    '(b) Input 2: Lateral Error', ...
    '(c) Input 3: Yaw Slip Index' ...
};

for i = 1:3
    subplot(1, 3, i); hold on; grid on; box on;
    rng_i = fis.Inputs(i).Range;
    x = linspace(rng_i(1), rng_i(2), 400);
    mf1 = fis.Inputs(i).MembershipFunctions(1);
    mf2 = fis.Inputs(i).MembershipFunctions(2);
    y1 = evalmf(mf1, x);
    y2 = evalmf(mf2, x);
    plot(x, y1, 'Color', [0.00 0.45 0.74], 'LineWidth', 2.2, 'DisplayName', sprintf('%s (zmf)', mf1.Name));
    plot(x, y2, 'Color', [0.85 0.33 0.10], 'LineWidth', 2.2, 'DisplayName', sprintf('%s (smf)', mf2.Name));
    plot(x, y1 + y2, 'k:', 'LineWidth', 1.2, 'DisplayName', '\Sigma\mu = 1');
    xlabel(xlabels{i});
    ylabel('Membership Degree \mu');
    title(subtitles{i});
    legend('Location', 'east', 'FontSize', 8.5);
    ylim([-0.05 1.08]);
    xlim(rng_i);
end
sgtitle('FIS-1 (Steering Gain-Scheduling): Complementary Membership Functions', 'FontWeight', 'bold');
exportgraphics(fig, fullfile(out_dir, 'fis1_steering_mfs.png'), 'Resolution', 300);
close(fig);
end

function graficar_mfs_fis2(fis, out_dir)
fig = figure('Name', 'FIS2_MFs', 'Position', [100 100 1250 390], 'Color', 'w', 'Visible', 'off');

xlabels = { ...
    'ICR Angle Step |\Delta\eta| [rad]', ...
    'Predicted Servo Lag e_{servo} [rad]', ...
    'Tracking Error Urgency [-]' ...
};
subtitles = { ...
    '(a) Input 1: ICR Angle Change', ...
    '(b) Input 2: Predicted Servo Lag', ...
    '(c) Input 3: Error Urgency' ...
};

for i = 1:3
    subplot(1, 3, i); hold on; grid on; box on;
    rng_i = fis.Inputs(i).Range;
    x = linspace(rng_i(1), rng_i(2), 400);
    mf1 = fis.Inputs(i).MembershipFunctions(1);
    mf2 = fis.Inputs(i).MembershipFunctions(2);
    y1 = evalmf(mf1, x);
    y2 = evalmf(mf2, x);
    plot(x, y1, 'Color', [0.00 0.45 0.74], 'LineWidth', 2.2, 'DisplayName', sprintf('%s (zmf)', mf1.Name));
    plot(x, y2, 'Color', [0.85 0.33 0.10], 'LineWidth', 2.2, 'DisplayName', sprintf('%s (smf)', mf2.Name));
    plot(x, y1 + y2, 'k:', 'LineWidth', 1.2, 'DisplayName', '\Sigma\mu = 1');
    xlabel(xlabels{i});
    ylabel('Membership Degree \mu');
    title(subtitles{i});
    legend('Location', 'east', 'FontSize', 8.5);
    ylim([-0.05 1.08]);
    xlim(rng_i);
end
sgtitle('FIS-2 (ICR Dynamic Regularization): Complementary Membership Functions', 'FontWeight', 'bold');
exportgraphics(fig, fullfile(out_dir, 'fis2_regularization_mfs.png'), 'Resolution', 300);
close(fig);
end

function graficar_mfs_fis3(fis, out_dir)
fig = figure('Name', 'FIS3_MFs', 'Position', [120 120 1250 390], 'Color', 'w', 'Visible', 'off');

xlabels = { ...
    'Curvature Demand |\eta_{peak}| [rad]', ...
    'Combined Actuator Stress \mu_{stress} [-]', ...
    'Yaw Slip Loss Index (1 - \rho_{est}) [-]' ...
};
subtitles = { ...
    '(a) Input 1: Path Curvature Demand', ...
    '(b) Input 2: Actuator & Error Stress', ...
    '(c) Input 3: Yaw Slip Index' ...
};

for i = 1:3
    subplot(1, 3, i); hold on; grid on; box on;
    rng_i = fis.Inputs(i).Range;
    x = linspace(rng_i(1), rng_i(2), 400);
    mf1 = fis.Inputs(i).MembershipFunctions(1);
    mf2 = fis.Inputs(i).MembershipFunctions(2);
    y1 = evalmf(mf1, x);
    y2 = evalmf(mf2, x);
    plot(x, y1, 'Color', [0.00 0.45 0.74], 'LineWidth', 2.2, 'DisplayName', sprintf('%s (zmf)', mf1.Name));
    plot(x, y2, 'Color', [0.85 0.33 0.10], 'LineWidth', 2.2, 'DisplayName', sprintf('%s (smf)', mf2.Name));
    plot(x, y1 + y2, 'k:', 'LineWidth', 1.2, 'DisplayName', '\Sigma\mu = 1');
    xlabel(xlabels{i});
    ylabel('Membership Degree \mu');
    title(subtitles{i});
    legend('Location', 'east', 'FontSize', 8.5);
    ylim([-0.05 1.08]);
    xlim(rng_i);
end
sgtitle('FIS-3 (Longitudinal Speed Supervisor): Complementary Membership Functions', 'FontWeight', 'bold');
exportgraphics(fig, fullfile(out_dir, 'fis3_speed_mfs.png'), 'Resolution', 300);
close(fig);
end

%% =========================================================================
%% FIGURAS DE SUPERFICIES DE CONTROL 3D (EN INGLES, EVALUADAS VIA EVALFIS)
%% =========================================================================
function graficar_superficies_fis1(fis1, fc, out_dir)
fig = figure('Name', 'FIS1_Surfaces', 'Position', [40 60 1550 470], 'Color', 'w', 'Visible', 'off');
tlo = tiledlayout(1, 3, 'TileSpacing', 'loose', 'Padding', 'compact');

% (a) Lateral Gain g_lateral vs |e_lat| and SlipIndex
[EL, SL] = meshgrid(linspace(0, 0.35, 45), linspace(0, 0.35, 45));
pts = [zeros(numel(EL), 1), EL(:), SL(:)];
out = evalfis(fis1, pts);
GL  = reshape(out(:, 2), size(EL));

nexttile;
surf(rad2deg(EL), SL, GL, 'EdgeColor', 'none');
colormap(gca, 'parula'); colorbar; view(-42, 28); grid on;
xlabel('|e_{lat}| [deg]'); ylabel('Slip Index (1 - \rho)'); zlabel('Lateral Gain g_d [-]');
title('(a) FIS-1 Output: Adaptive Lateral Gain');

% (b) Resulting ICR Angle eta_raw (Zoomed active region, Low Slip = 0)
eta_max_rad = deg2rad(60);
[ED, ETH] = meshgrid(linspace(-0.20, 0.20, 45), linspace(-deg2rad(15), deg2rad(15), 45));
ELAT = atan(ED / fc.L_la);
pts_nom = [abs(ETH(:)), abs(ELAT(:)), zeros(numel(ED), 1)];
out_nom = evalfis(fis1, pts_nom);
eta_nom = reshape(util.limitar(-out_nom(:,1).*ETH(:) - out_nom(:,2).*ELAT(:), -eta_max_rad, eta_max_rad), size(ED));

nexttile;
surf(ED*100, rad2deg(ETH), rad2deg(eta_nom), 'EdgeColor', 'none');
colormap(gca, 'turbo'); colorbar; view(-42, 28); grid on;
xlabel('Lateral Error e_d [cm]'); ylabel('Heading Error e_\theta [deg]'); zlabel('ICR Angle \eta_{raw} [deg]');
title('(b) Steering Command \eta_{raw} (Nominal Grip)');
zlim([-65 65]);

% (c) Resulting ICR Angle eta_raw (Zoomed active region, High Slip = 0.25)
pts_slp = [abs(ETH(:)), abs(ELAT(:)), 0.25 * ones(numel(ED), 1)];
out_slp = evalfis(fis1, pts_slp);
eta_slp = reshape(util.limitar(-out_slp(:,1).*ETH(:) - out_slp(:,2).*ELAT(:), -eta_max_rad, eta_max_rad), size(ED));

nexttile;
surf(ED*100, rad2deg(ETH), rad2deg(eta_slp), 'EdgeColor', 'none');
colormap(gca, 'turbo'); colorbar; view(-42, 28); grid on;
xlabel('Lateral Error e_d [cm]'); ylabel('Heading Error e_\theta [deg]'); zlabel('ICR Angle \eta_{raw} [deg]');
title('(c) Steering Command \eta_{raw} (High Slip: 1-\rho = 0.25)');
zlim([-65 65]);

title(tlo, 'FIS-1: Control Surfaces Evaluated Directly via MATLAB Sugeno FIS', 'FontWeight', 'bold', 'FontSize', 12);
exportgraphics(fig, fullfile(out_dir, 'fis1_steering_surfaces.png'), 'Resolution', 300);
close(fig);
end

function graficar_superficies_fis2(fis2, out_dir)
fig = figure('Name', 'FIS2_Surfaces', 'Position', [60 80 1250 480], 'Color', 'w', 'Visible', 'off');
tlo = tiledlayout(1, 2, 'TileSpacing', 'loose', 'Padding', 'loose');

% (a) Damping lambda vs ICRChange and ErrorUrgency (at ServoLag = 0.02 rad)
[DE, UR] = meshgrid(linspace(0, 0.20, 45), linspace(0, 1.0, 45));
pts1 = [DE(:), 0.02 * ones(numel(DE), 1), UR(:)];
L1 = reshape(evalfis(fis2, pts1), size(DE));

nexttile;
surf(rad2deg(DE), UR, L1, 'EdgeColor', 'none');
colormap(gca, 'parula'); colorbar; view(-42, 28); grid on;
xlabel('|\Delta\eta| [deg]');
ylabel('Urgency [-]');
zlabel('Damping \lambda_{total} [-]');
title('(a) Damping vs. ICR Step & Urgency (High Servo Lag)');

% (b) Damping lambda vs ServoLag and ErrorUrgency (at ICRChange = 0.10 rad)
[SL, UR2] = meshgrid(linspace(0, 0.06, 45), linspace(0, 1.0, 45));
pts2 = [0.10 * ones(numel(SL), 1), SL(:), UR2(:)];
L2 = reshape(evalfis(fis2, pts2), size(SL));

nexttile;
surf(rad2deg(SL), UR2, L2, 'EdgeColor', 'none');
colormap(gca, 'parula'); colorbar; view(-42, 28); grid on;
xlabel('Servo Lag e_{servo} [deg]');
ylabel('Urgency [-]');
zlabel('Damping \lambda_{total} [-]');
title('(b) Damping vs. Servo Lag & Urgency (High ICR Step)');

title(tlo, 'FIS-2: ICR Dynamic Regularization Control Surfaces', 'FontWeight', 'bold', 'FontSize', 12);
exportgraphics(fig, fullfile(out_dir, 'fis2_regularization_surface.png'), 'Resolution', 300);
close(fig);
end

function graficar_superficies_fis3(fis3, out_dir)
fig = figure('Name', 'FIS3_Surfaces', 'Position', [80 100 1250 480], 'Color', 'w', 'Visible', 'off');
tlo = tiledlayout(1, 2, 'TileSpacing', 'loose', 'Padding', 'loose');

[CRV, STR] = meshgrid(linspace(0, 0.80, 45), linspace(0, 1.0, 45));

% (a) Nominal Grip (SlipIndex = 0)
pts0 = [CRV(:), STR(:), zeros(numel(CRV), 1)];
S0 = reshape(evalfis(fis3, pts0), size(CRV));

nexttile;
surf(rad2deg(CRV), STR, S0, 'EdgeColor', 'none');
colormap(gca, 'parula'); colorbar; view(-42, 28); grid on;
xlabel('Curvature |\eta_{peak}| [deg]');
ylabel('Stress \mu_{stress} [-]');
zlabel('Speed s_{fuzzy} [m/s]');
title('(a) Speed Supervisor (Nominal Grip: Slip = 0)');
zlim([0.35 0.60]);

% (b) High Slip (SlipIndex = 0.25)
pts1 = [CRV(:), STR(:), 0.25 * ones(numel(CRV), 1)];
S1 = reshape(evalfis(fis3, pts1), size(CRV));

nexttile;
surf(rad2deg(CRV), STR, S1, 'EdgeColor', 'none');
colormap(gca, 'parula'); colorbar; view(-42, 28); grid on;
xlabel('Curvature |\eta_{peak}| [deg]');
ylabel('Stress \mu_{stress} [-]');
zlabel('Speed s_{fuzzy} [m/s]');
title('(b) Speed Supervisor (High Slip: 1-\rho = 0.25)');
zlim([0.35 0.60]);

title(tlo, 'FIS-3: Longitudinal Speed Supervisor Control Surfaces', 'FontWeight', 'bold', 'FontSize', 12);
exportgraphics(fig, fullfile(out_dir, 'fis3_speed_surfaces.png'), 'Resolution', 300);
close(fig);
end

%% =========================================================================
%% FIGURA DE COMPARACION DE LA SIMULACION UNICA EN TERRENO 3D (EN INGLES)
%% =========================================================================
function graficar_comparacion_simulacion(H_ack, H_geom, H_fis, ruta, escena, cfg, out_dir)
fig = figure('Name', 'Single_Run_3D_Comparison', 'Position', [50 50 1300 820], 'Color', 'w', 'Visible', 'off');
dt = cfg.simulacion.dt;

t_ack  = (0:H_ack.n_steps-1)  * dt;
t_geom = (0:H_geom.n_steps-1) * dt;
t_fis  = (0:H_fis.n_steps-1)  * dt;

% (a) XY Trajectory over 3D Terrain Contours
subplot(2, 2, 1); hold on; grid on; box on; axis equal;
xmin = min(ruta.path(1,:)) - 0.8; xmax = max(ruta.path(1,:)) + 0.8;
ymin = min(ruta.path(2,:)) - 0.8; ymax = max(ruta.path(2,:)) + 0.8;
[Xg, Yg] = meshgrid(linspace(xmin, xmax, 70), linspace(ymin, ymax, 70));
Zg = entorno.evaluar_terreno3d(Xg, Yg, escena.terrain);
contourf(Xg, Yg, Zg*100, 12, 'LineColor', 'none', 'HandleVisibility', 'off');
colormap(gca, 'copper'); alpha(0.28);
cb = colorbar; cb.Label.String = 'Terrain Elevation [cm]';

plot(ruta.path(1,:), ruta.path(2,:), 'k--', 'LineWidth', 1.6, 'DisplayName', 'Reference Path');
plot(H_ack.pose(1, 1:H_ack.n_steps),   H_ack.pose(2, 1:H_ack.n_steps),   'Color', [0.85 0.20 0.20], 'LineWidth', 1.5, 'DisplayName', 'Double Ackermann');
plot(H_geom.pose(1, 1:H_geom.n_steps), H_geom.pose(2, 1:H_geom.n_steps), 'Color', [0.00 0.45 0.74], 'LineWidth', 1.8, 'DisplayName', 'Geometric ICR');
plot(H_fis.pose(1, 1:H_fis.n_steps),   H_fis.pose(2, 1:H_fis.n_steps),   'Color', [0.13 0.65 0.25], 'LineWidth', 2.2, 'DisplayName', 'Standard Sugeno FIS');
xlabel('World X [m]'); ylabel('World Y [m]');
title('(a) 3D Terrain Trajectory Tracking');
legend('Location', 'best', 'FontSize', 8);

% (b) Lateral Tracking Error |e_d|
subplot(2, 2, 2); hold on; grid on; box on;
plot(t_ack,  abs(H_ack.e_d(1:H_ack.n_steps))*100,   'Color', [0.85 0.20 0.20], 'LineWidth', 1.4, 'DisplayName', 'Double Ackermann');
plot(t_geom, abs(H_geom.e_d(1:H_geom.n_steps))*100, 'Color', [0.00 0.45 0.74], 'LineWidth', 1.6, 'DisplayName', 'Geometric ICR');
plot(t_fis,  abs(H_fis.e_d(1:H_fis.n_steps))*100,   'Color', [0.13 0.65 0.25], 'LineWidth', 2.0, 'DisplayName', 'Standard Sugeno FIS');
xlabel('Time [s]'); ylabel('Absolute Lateral Error |e_d| [cm]');
title('(b) Lateral Tracking Error Comparison');
legend('Location', 'northeast', 'FontSize', 8);

% (c) Mechanical Fight Power P_fight
subplot(2, 2, 3); hold on; grid on; box on;
plot(t_ack,  H_ack.P_fight(1:H_ack.n_steps),   'Color', [0.85 0.20 0.20], 'LineWidth', 1.4, 'DisplayName', 'Double Ackermann');
plot(t_geom, H_geom.P_fight(1:H_geom.n_steps), 'Color', [0.00 0.45 0.74], 'LineWidth', 1.6, 'DisplayName', 'Geometric ICR');
plot(t_fis,  H_fis.P_fight(1:H_fis.n_steps),   'Color', [0.13 0.65 0.25], 'LineWidth', 2.0, 'DisplayName', 'Standard Sugeno FIS');
xlabel('Time [s]'); ylabel('Mechanical Fight Power P_{fight} [W]');
title('(c) Wheel Scrub & Fight Power Dissipation');
legend('Location', 'northeast', 'FontSize', 8);

% (d) Longitudinal Speed & Estimated Yaw Transmission Ratio (FIS)
subplot(2, 2, 4); hold on; grid on; box on;
yyaxis left
plot(t_geom, H_geom.v_cmd(1:H_geom.n_steps), 'b--', 'LineWidth', 1.4, 'DisplayName', 'Geometric ICR Speed v [m/s]');
plot(t_fis,  H_fis.v_cmd(1:H_fis.n_steps),   'g-',  'LineWidth', 2.0, 'DisplayName', 'Standard FIS Speed v [m/s]');
ylabel('Commanded Longitudinal Speed [m/s]');
ylim([0 0.70]);

yyaxis right
plot(t_fis, H_fis.rho_est(1:H_fis.n_steps), 'm-', 'LineWidth', 1.6, 'DisplayName', 'Estimated Yaw Ratio \rho_{est}');
ylabel('Yaw Transmission Ratio \rho = \omega_{gyro}/\omega_{odo}');
ylim([0.5 1.15]);

xlabel('Time [s]');
title('(d) Speed Adaptation & Onboard Slip Detection');
legend('Location', 'southwest', 'FontSize', 8);

sgtitle('Single-Run 3D Terrain Evaluation: Double Ackermann vs. Geometric ICR vs. Standard Sugeno FIS', 'FontWeight', 'bold');
exportgraphics(fig, fullfile(out_dir, 'single_run_3d_comparison.png'), 'Resolution', 300);
close(fig);
end
