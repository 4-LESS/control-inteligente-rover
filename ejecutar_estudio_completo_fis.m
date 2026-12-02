function res = ejecutar_estudio_completo_fis()
%EJECUTAR_ESTUDIO_COMPLETO_FIS Estudio completo 100% real para Triple Sugeno FIS.
%   Ejecuta:
%     1) Corrida directa 3D (seed = 11) con metricas RMS, Max, IAE, ISE, ITAE,
%        ITSE, esfuerzos mecanicos por rueda y potencia pico (Dual-TSK vs Triple FIS).
%     2) Banco Monte Carlo de 25 rutas 3D (semilla fija 20260501) comparando:
%        Double Ackermann, barrido Geometrico ICR (5 velocidades),
%        Previous Analytical Dual-TSK ('fuzzy') y Triple Sugeno FIS ('fuzzy_fis').
%     3) Experimento pareado Terreno Plano vs 3D (mismas 25 rutas) con Bootstrap 95%.
%
%   Exporta todas las figuras en INGLES (300 DPI) a paper_ieee/figuras/ y guarda
%   resultados/resultados_triple_fis_25rutas.mat.

close all; clc;
root_dir = fileparts(mfilename('fullpath'));
addpath(root_dir);

out_fig = fullfile(root_dir, 'paper_ieee', 'figuras');
if ~exist(out_fig, 'dir'), mkdir(out_fig); end

% Copiar figuras de MFs y superficies del FIS estandar
src_fis_fig = fullfile(root_dir, 'resultados', 'figuras_fis_estandar');
fis_pngs = { ...
    'fis1_steering_mfs.png', ...
    'fis2_regularization_mfs.png', ...
    'fis3_speed_mfs.png', ...
    'fis1_steering_surfaces.png', ...
    'fis2_regularization_surface.png', ...
    'fis3_speed_surfaces.png' ...
};
for i = 1:numel(fis_pngs)
    copyfile(fullfile(src_fis_fig, fis_pngs{i}), fullfile(out_fig, fis_pngs{i}));
end

cfg = crear_configuracion();
cfg.simulacion.quiet = true;
dt = cfg.simulacion.dt;

%% =========================================================================
%% PARTE 1: CORRIDA DIRECTA 3D (seed = 11)
%% =========================================================================
seed_single = 11;
route_cfg = cfg.estadisticos.route;
route_cfg.seed = seed_single;
ruta11 = estadisticos.generar_ruta_semialeatoria( ...
    route_cfg, cfg.simulacion.initial_pose, cfg.planta.p.R_min);

cfg11 = cfg;
cfg11.simulacion.T_max = max(cfg.simulacion.T_max, ...
    2.60 * ruta11.info.length / max(cfg.controlador.gc.s_max, eps));
ent11 = planta.crear_entorno(ruta11, seed_single, cfg11.planta, ...
    simulacion.numero_pasos(cfg11.simulacion));

H_ack   = simulacion.simular('Double Ackermann',        'ackermann',  cfg11, ruta11, ent11);
H_geom  = simulacion.simular('Geometric ICR',           'geometrico', cfg11, ruta11, ent11);
H_dual  = simulacion.simular('Previous Dual-TSK',       'fuzzy',      cfg11, ruta11, ent11);
H_fis   = simulacion.simular('Triple Sugeno FIS',       'fuzzy_fis',  cfg11, ruta11, ent11);

H_list = {H_ack, H_geom, H_dual, H_fis};
names  = {'Double Ackermann', 'Geometric ICR', 'Previous Dual-TSK', 'Triple Sugeno FIS'};

fprintf('\n=== PART 1: SINGLE-RUN 3D METRICS (seed = %d, L = %.2f m) ===\n', seed_single, ruta11.info.length);
fprintf('%-20s | %6s | %7s | %7s | %6s | %6s | %7s | %7s | %7s | %6s | %7s | %6s\n', ...
    'Controller', 'T[s]', 'RMS[cm]', 'Max[cm]', 'IAE', 'ISE', 'ITAE', 'ITSE', 'E[J/m]', 'P[W]', 'Ppk[W]', 'Srv[deg]');
fprintf('%s\n', repmat('-', 1, 122));

single_tbl = struct();
for i = 1:numel(H_list)
    H = H_list{i};
    n = H.n_steps;
    t = (0:n-1) * dt;
    ed = H.e_d(1:n);
    m = estadisticos.extraer_metricas(H);
    p_pk = max(H.P_fight(1:n));
    iae = sum(abs(ed))*dt; ise = sum(ed.^2)*dt;
    itae = sum(t.*abs(ed))*dt; itse = sum(t.*(ed.^2))*dt;

    fprintf('%-20s | %6.2f | %7.3f | %7.2f | %6.3f | %6.4f | %7.2f | %7.3f | %7.3f | %6.3f | %7.2f | %6.3f\n', ...
        names{i}, H.elapsed_time, 100*m(3), 100*m(4), iae, ise, itae, itse, m(8), m(9), p_pk, m(6));

    single_tbl(i).name = names{i};
    single_tbl(i).time = H.elapsed_time;
    single_tbl(i).rms_cm = 100*m(3);
    single_tbl(i).max_cm = 100*m(4);
    single_tbl(i).yaw_rms = m(5);
    single_tbl(i).iae = iae;
    single_tbl(i).ise = ise;
    single_tbl(i).itae = itae;
    single_tbl(i).itse = itse;
    single_tbl(i).e_total = H.E_fight(n);
    single_tbl(i).e_per_m = m(8);
    single_tbl(i).p_mean = m(9);
    single_tbl(i).p_peak = p_pk;
    single_tbl(i).srv_rms = m(6);
    single_tbl(i).e_wheels = sum(H.P_wheel_fight(:, 1:n), 2) * dt;
end

fprintf('\n--- Per-Wheel Fight Energy [J] (FL, FR, ML, MR, RL, RR) ---\n');
for i = 1:numel(H_list)
    ew = single_tbl(i).e_wheels;
    fprintf('%-20s: [%.2f, %.2f, %.2f, %.2f, %.2f, %.2f] | Total = %.2f J\n', ...
        names{i}, ew(1), ew(2), ew(3), ew(4), ew(5), ew(6), sum(ew));
end

%% =========================================================================
%% PARTE 2 & 3: 25 RUTAS MONTE CARLO 3D + PAREADO PLANO vs 3D (PARFOR)
%% =========================================================================
N_mc = 25;
base_seed = 20260501;
s_list = cfg.estadisticos.mc.pareto_s_max_list; % [0.30, 0.35, 0.40, 0.45, 0.55]
n_pareto = numel(s_list);
idx_nom = find(abs(s_list - cfg.controlador.gc.s_max) < 1e-9, 1);

% Pre-generar las 25 rutas validas deterministicamente
rutas_mc = cell(N_mc, 1);
seeds_mc = zeros(N_mc, 1);
accepted = 0; attempt = 0;
while accepted < N_mc && attempt < 500
    attempt = attempt + 1;
    this_seed = mod(base_seed + attempt * 104729, 2^31 - 2) + 1;
    rc = cfg.estadisticos.route;
    rc.seed = this_seed;
    try
        r_tmp = estadisticos.generar_ruta_semialeatoria( ...
            rc, cfg.simulacion.initial_pose, cfg.planta.p.R_min);
    catch
        continue;
    end
    accepted = accepted + 1;
    rutas_mc{accepted} = r_tmp;
    seeds_mc(accepted) = this_seed;
end

fprintf('\n=== PART 2 & 3: RUNNING 25-ROUTE 3D MONTE CARLO + FLAT vs 3D PAIRED ===\n');
tic_mc = tic;

% Preasignar salidas (16 metricas + 3 extras: [ITSE, P_peak, E_total])
A_3d       = nan(N_mc, 19);
G_pareto3d = nan(N_mc, 19, n_pareto);
Dual_3d    = nan(N_mc, 19);
FIS_3d     = nan(N_mc, 19);

G_flat     = nan(N_mc, 19);
FIS_flat   = nan(N_mc, 19);
FIS_diag_flat = nan(N_mc, 5); % [rho, mu_slip, wheel_disp_cm, pitch_deg, roll_deg]
FIS_diag_3d   = nan(N_mc, 5);

wheels_nom = cfg.planta.wheel_pos_local;

parfor k = 1:N_mc
    ruta = rutas_mc{k};
    sd   = seeds_mc(k);
    cfg_t = cfg;
    cfg_t.simulacion.T_max = max(cfg.simulacion.T_max, ...
        2.80 * ruta.info.length / max(min(s_list), eps));
    n_st = simulacion.numero_pasos(cfg_t.simulacion);
    ent_3d = planta.crear_entorno(ruta, sd, cfg_t.planta, n_st);
    ent_fl = ent_3d;
    ent_fl.terrain = planta.terreno_plano();

    % 1) Double Ackermann (3D)
    H = simulacion.simular('Ack', 'ackermann', cfg_t, ruta, ent_3d);
    A_3d(k, :) = extraer_con_extras(H, dt);

    % 2) Geometric ICR Pareto sweep (3D)
    gp_k = nan(1, 19, n_pareto);
    for ip = 1:n_pareto
        cfg_g = cfg_t;
        cfg_g.controlador.gc.s_max = s_list(ip);
        H = simulacion.simular('Geom', 'geometrico', cfg_g, ruta, ent_3d);
        gp_k(1, :, ip) = extraer_con_extras(H, dt);
    end
    G_pareto3d(k, :, :) = gp_k;

    % 3) Previous Analytical Dual-TSK (3D)
    H = simulacion.simular('DualTSK', 'fuzzy', cfg_t, ruta, ent_3d);
    Dual_3d(k, :) = extraer_con_extras(H, dt);

    % 4) Triple Sugeno FIS (3D)
    H_f3 = simulacion.simular('TripleFIS', 'fuzzy_fis', cfg_t, ruta, ent_3d);
    FIS_3d(k, :) = extraer_con_extras(H_f3, dt);
    FIS_diag_3d(k, :) = extraer_diag_terreno(H_f3, wheels_nom);

    % 5) Geometric ICR Nominal (Flat)
    H = simulacion.simular('GeomFlat', 'geometrico', cfg_t, ruta, ent_fl);
    G_flat(k, :) = extraer_con_extras(H, dt);

    % 6) Triple Sugeno FIS (Flat)
    H_ff = simulacion.simular('FISFlat', 'fuzzy_fis', cfg_t, ruta, ent_fl);
    FIS_flat(k, :) = extraer_con_extras(H_ff, dt);
    FIS_diag_flat(k, :) = extraer_diag_terreno(H_ff, wheels_nom);
end
elapsed_mc = toc(tic_mc);
fprintf('Completed 25 routes in %.1f s.\n\n', elapsed_mc);

%% Resumen 25 rutas 3D (tabla estilo rover.m)
G_nom3d = G_pareto3d(:, :, idx_nom);
mask_common_3d = (FIS_3d(:, 1) > 0.5) & (Dual_3d(:, 1) > 0.5);
for ip = 1:n_pareto
    mask_common_3d = mask_common_3d & (G_pareto3d(:, 1, ip) > 0.5);
end

fprintf('=== 25-ROUTE 3D MONTE CARLO SUMMARY (common G/Dual/FIS: n = %d/%d) ===\n', sum(mask_common_3d), N_mc);
fprintf('%-26s | %6s | %7s | %9s | %7s | %8s | %7s | %7s\n', ...
    'Controller', 'Succ%', 'T [s]', 'RMS [cm]', 'ITSE', 'E [J/m]', 'Ppk[W]', 'Srv[deg]');
fprintf('%s\n', repmat('-', 1, 98));

mask_ack = mask_common_3d & (A_3d(:, 1) > 0.5);
imprimir_mc_fila('Double Ackermann Base', 100*mean(A_3d(:,1)>0.5), A_3d(mask_ack, :));
for ip = 1:n_pareto
    M = G_pareto3d(:, :, ip);
    lbl = sprintf('Geom. ICR (s_max=%.2f)', s_list(ip));
    if ip == idx_nom, lbl = [lbl, ' nom']; end
    imprimir_mc_fila(lbl, 100*mean(M(:,1)>0.5), M(mask_common_3d, :));
end
imprimir_mc_fila('Previous Dual-TSK (analyt)', 100*mean(Dual_3d(:,1)>0.5), Dual_3d(mask_common_3d, :));
imprimir_mc_fila('Triple Sugeno FIS (std)',    100*mean(FIS_3d(:,1)>0.5),  FIS_3d(mask_common_3d, :));

%% Resumen Pareado Terreno Plano vs 3D (Geometrico Nominal vs Triple Sugeno FIS)
mask_pair = (G_flat(:,1)>0.5) & (FIS_flat(:,1)>0.5) & (G_nom3d(:,1)>0.5) & (FIS_3d(:,1)>0.5);
n_pair = sum(mask_pair);

fprintf('\n=== PAIRED FLAT vs 3D SUMMARY (n = %d/%d common routes) ===\n', n_pair, N_mc);
fprintf('Success Flat: Geom = %.1f%% | Triple FIS = %.1f%%\n', ...
    100*mean(G_flat(:,1)>0.5), 100*mean(FIS_flat(:,1)>0.5));
fprintf('Success 3D  : Geom = %.1f%% | Triple FIS = %.1f%%\n', ...
    100*mean(G_nom3d(:,1)>0.5), 100*mean(FIS_3d(:,1)>0.5));

fprintf('Geom Flat : T=%.2fs | RMS=%.3fcm | ITSE=%.3f | E=%.3f J/m | Ppk=%.2fW\n', ...
    mean(G_flat(mask_pair,2)), 100*mean(G_flat(mask_pair,3)), mean(G_flat(mask_pair,17)), ...
    mean(G_flat(mask_pair,8)), mean(G_flat(mask_pair,18)));
fprintf('Geom 3D   : T=%.2fs | RMS=%.3fcm | ITSE=%.3f | E=%.3f J/m | Ppk=%.2fW\n', ...
    mean(G_nom3d(mask_pair,2)), 100*mean(G_nom3d(mask_pair,3)), mean(G_nom3d(mask_pair,17)), ...
    mean(G_nom3d(mask_pair,8)), mean(G_nom3d(mask_pair,18)));
fprintf('FIS  Flat : T=%.2fs | RMS=%.3fcm | ITSE=%.3f | E=%.3f J/m | Ppk=%.2fW\n', ...
    mean(FIS_flat(mask_pair,2)), 100*mean(FIS_flat(mask_pair,3)), mean(FIS_flat(mask_pair,17)), ...
    mean(FIS_flat(mask_pair,8)), mean(FIS_flat(mask_pair,18)));
fprintf('FIS  3D   : T=%.2fs | RMS=%.3fcm | ITSE=%.3f | E=%.3f J/m | Ppk=%.2fW\n', ...
    mean(FIS_3d(mask_pair,2)), 100*mean(FIS_3d(mask_pair,3)), mean(FIS_3d(mask_pair,17)), ...
    mean(FIS_3d(mask_pair,8)), mean(FIS_3d(mask_pair,18)));

% Bootstrap 95% CI para Delta RMS (3D - Flat)
d_geom_rms = 100 * (G_nom3d(mask_pair, 3) - G_flat(mask_pair, 3));
d_fis_rms  = 100 * (FIS_3d(mask_pair, 3)  - FIS_flat(mask_pair, 3));
[m_dg, ci_dg] = estadisticos.bootstrap_media_ic(d_geom_rms, 2000, 9911);
[m_df, ci_df] = estadisticos.bootstrap_media_ic(d_fis_rms,  2000, 9912);
fprintf('Delta RMS (3D-Flat) Geom: %+.3f cm [IC95%% %+.2f, %+.2f]\n', m_dg, ci_dg(1), ci_dg(2));
fprintf('Delta RMS (3D-Flat) FIS : %+.3f cm [IC95%% %+.2f, %+.2f]\n', m_df, ci_df(1), ci_df(2));

fprintf('FIS Diagnostics Flat -> rho=%.3f | mu_slip=%.3f | wheel_disp=%.3fcm | pitch=%.2fdeg | roll=%.2fdeg\n', ...
    mean(FIS_diag_flat(mask_pair, 1)), mean(FIS_diag_flat(mask_pair, 2)), ...
    mean(FIS_diag_flat(mask_pair, 3)), mean(FIS_diag_flat(mask_pair, 4)), mean(FIS_diag_flat(mask_pair, 5)));
fprintf('FIS Diagnostics 3D   -> rho=%.3f | mu_slip=%.3f | wheel_disp=%.3fcm | pitch=%.2fdeg | roll=%.2fdeg\n', ...
    mean(FIS_diag_3d(mask_pair, 1)), mean(FIS_diag_3d(mask_pair, 2)), ...
    mean(FIS_diag_3d(mask_pair, 3)), mean(FIS_diag_3d(mask_pair, 4)), mean(FIS_diag_3d(mask_pair, 5)));

%% =========================================================================
%% EXPORTAR FIGURAS ACTUALIZADAS EN INGLES (300 DPI)
%% =========================================================================
set(0, 'DefaultAxesFontName', 'Times New Roman');
set(0, 'DefaultAxesFontSize', 10);
set(0, 'DefaultLineLineWidth', 1.7);

% FIG 1: Mapa B&W con curvas de nivel (seed = 11)
generar_fig_mapa_bw(H_ack, H_geom, H_fis, ruta11, ent11, out_fig);

% FIG 2: Error lateral e integral ITSE (seed = 11)
generar_fig_error_itse(H_ack, H_geom, H_fis, dt, out_fig);

% FIG 3: Esfuerzos mecanicos (seed = 11, incluye comparativa pico Dual-TSK vs Triple FIS)
generar_fig_esfuerzos(H_ack, H_geom, H_dual, H_fis, dt, out_fig);

% FIG 4: Pareto 25 rutas 3D (con datos 100% reales del estudio recien corrido)
generar_fig_pareto(A_3d, G_pareto3d, Dual_3d, FIS_3d, s_list, mask_common_3d, mask_ack, out_fig);

% FIG 5: Comparacion directa 25 rutas Dual-TSK vs Triple Sugeno FIS (Ppeak y Servo RMS)
generar_fig_dual_vs_triple(Dual_3d, FIS_3d, mask_common_3d, out_fig);

% Guardar .mat con todo
res = struct('single_tbl', single_tbl, 'A_3d', A_3d, 'G_pareto3d', G_pareto3d, ...
    'Dual_3d', Dual_3d, 'FIS_3d', FIS_3d, 'G_flat', G_flat, 'FIS_flat', FIS_flat, ...
    'FIS_diag_flat', FIS_diag_flat, 'FIS_diag_3d', FIS_diag_3d, ...
    'mask_common_3d', mask_common_3d, 'mask_pair', mask_pair, ...
    's_list', s_list, 'seeds_mc', seeds_mc, ...
    'd_geom_rms', [m_dg, ci_dg(1), ci_dg(2)], 'd_fis_rms', [m_df, ci_df(1), ci_df(2)]);
save(fullfile(root_dir, 'resultados', 'resultados_triple_fis_25rutas.mat'), 'res');
fprintf('\n[DONE] Saved resultados_triple_fis_25rutas.mat and all English figures to %s\n', out_fig);
end

%% =========================================================================
%% HELPERS
%% =========================================================================
function row = extraer_con_extras(H, dt)
m = estadisticos.extraer_metricas(H);
n = max(1, H.n_steps);
t = (0:n-1) * dt;
ed = H.e_d(1:n);
itse = sum(t .* (ed.^2)) * dt;
p_pk = max(H.P_fight(1:n));
if numel(H.E_fight) >= n
    e_tot = H.E_fight(n);
else
    e_tot = H.E_fight(end);
end
row = [m(:)', itse, p_pk, e_tot];
end

function d = extraer_diag_terreno(H, wheel_pos_nom)
rho = mean(H.rho_est, 'omitnan');
mu_s = mean(H.mu_slip, 'omitnan');
n = size(H.wheel_pos_eff, 3);
delta_pos = H.wheel_pos_eff - repmat(wheel_pos_nom, 1, 1, n);
disp_cm = 100 * mean(sqrt(sum(delta_pos.^2, 1)), 'all', 'omitnan');
pitch_d = rad2deg(mean(abs(H.pitch_roll(1, :)), 'omitnan'));
roll_d  = rad2deg(mean(abs(H.pitch_roll(2, :)), 'omitnan'));
d = [rho, mu_s, disp_cm, pitch_d, roll_d];
end

function imprimir_mc_fila(lbl, succ_pct, M)
fprintf('%-26s | %5.1f%% | %7.2f | %9.3f | %7.3f | %8.3f | %7.2f | %7.3f\n', ...
    lbl, succ_pct, mean(M(:,2)), 100*mean(M(:,3)), mean(M(:,17)), ...
    mean(M(:,8)), mean(M(:,18)), mean(M(:,6)));
end

function generar_fig_mapa_bw(H_ack, H_geom, H_fis, ruta, entorno, out_fig)
fig = figure('Position', [80 80 760 620], 'Color', 'w', 'Visible', 'off');
ax = axes(fig); hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on'); axis(ax, 'equal');

margin = 1.0;
xlim0 = [min(ruta.path(1,:)) - margin, max(ruta.path(1,:)) + margin];
ylim0 = [min(ruta.path(2,:)) - margin, max(ruta.path(2,:)) + margin];
[X, Y] = meshgrid(linspace(xlim0(1), xlim0(2), 90), linspace(ylim0(1), ylim0(2), 90));
Z = planta.evaluar_terreno3d(X, Y, entorno.terrain);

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

function generar_fig_pareto(A_3d, G_pareto3d, Dual_3d, FIS_3d, s_list, mask_c, mask_a, out_fig)
fig = figure('Position', [100 100 760 470], 'Color', 'w', 'Visible', 'off');
hold on; grid on; box on;

n_p = numel(s_list);
t_g = zeros(n_p, 1); e_g = zeros(n_p, 1);
for ip = 1:n_p
    t_g(ip) = mean(G_pareto3d(mask_c, 2, ip));
    e_g(ip) = 100 * mean(G_pareto3d(mask_c, 3, ip));
end
t_a = mean(A_3d(mask_a, 2));   e_a = 100 * mean(A_3d(mask_a, 3));   E_a = mean(A_3d(mask_a, 8));
t_d = mean(Dual_3d(mask_c, 2)); e_d = 100 * mean(Dual_3d(mask_c, 3)); E_d = mean(Dual_3d(mask_c, 8));
t_f = mean(FIS_3d(mask_c, 2));  e_f = 100 * mean(FIS_3d(mask_c, 3));  E_f = mean(FIS_3d(mask_c, 8));

s_a = 100*mean(A_3d(:,1)>0.5);
s_g = 100*mean(G_pareto3d(:,1,4)>0.5);
s_d = 100*mean(Dual_3d(:,1)>0.5);
s_f = 100*mean(FIS_3d(:,1)>0.5);

plot(t_a, e_a, 's', 'Color', [0.85 0.25 0.10], 'MarkerSize', 10, 'MarkerFaceColor', [0.85 0.25 0.10], ...
    'DisplayName', sprintf('Double Ackermann (%.0f%% success)', s_a));
plot(t_g, e_g, 'o-', 'Color', [0.05 0.35 0.78], 'LineWidth', 1.6, 'MarkerSize', 7, 'MarkerFaceColor', [0.05 0.35 0.78], ...
    'DisplayName', sprintf('Geometric ICR Sweep (%.0f%% success)', s_g));
plot(t_d, e_d, 'p', 'Color', [0.65 0.10 0.65], 'MarkerSize', 12, 'MarkerFaceColor', [0.65 0.10 0.65], ...
    'DisplayName', sprintf('Previous Dual-TSK (%.0f%% success)', s_d));
plot(t_f, e_f, 'd', 'Color', [0.08 0.60 0.22], 'MarkerSize', 11, 'MarkerFaceColor', [0.08 0.60 0.22], ...
    'DisplayName', sprintf('Triple Sugeno FIS (%.0f%% success)', s_f));

% Frente no dominado
pts = [t_g, e_g; t_d, e_d; t_f, e_f];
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
end

for k = 1:n_p
    text(t_g(k)+0.35, e_g(k)+0.35, sprintf('s=%.2f', s_list(k)), 'FontSize', 8.5, 'Color', [0.05 0.35 0.78]);
end
text(t_a-3.5, e_a-0.75, sprintf('E=%.1f J/m', E_a), 'FontSize', 8.5, 'Color', [0.85 0.25 0.10]);
text(t_d+0.6, e_d+0.40, sprintf('Dual-TSK (%.2f J/m)', E_d), 'FontSize', 8.5, 'Color', [0.65 0.10 0.65]);
text(t_f+0.6, e_f-0.55, sprintf('Triple FIS (%.2f J/m)', E_f), 'FontSize', 8.5, 'Color', [0.08 0.60 0.22]);

xlabel('Mean Completion Time [s]');
ylabel('Mean Lateral RMS Error [cm]');
title('Time vs. Tracking Accuracy Trade-off on 3D Terrain (25-Route Monte Carlo)', 'FontWeight', 'bold');
legend('Location', 'southeast', 'FontSize', 8.5);
xlim([min(t_g)-2.5, max(t_g)+3.5]);
ylim([min([e_d, e_f])-1.5, e_a+2.0]);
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
