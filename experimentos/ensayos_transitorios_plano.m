function res = ensayos_transitorios_plano()
%ENSAYOS_TRANSITORIOS_PLANO Etapa 1: Ensayos transitorios ideales en plano.
%   Ejecuta en terreno plano ideal (sin relieve 3D, sin deslizamiento y sin
%   ruido de giroscopio) para Double Ackermann, Geometric ICR y Triple Sugeno FIS:
%     - Prueba A: Escalon lateral e_d(0) = +25 cm sobre recta de L = 7.0 m.
%     - Prueba B: Curva de 90 deg (R = 0.85 m) a recta de 5.0 m, con todas las
%       metricas transitorias estandarizadas en la ventana post-curva (t >= t_exit):
%       |e_d|_max,post, |e_theta|_max,post y t_s,post (|e_d|<=1 cm y |e_theta|<=1 deg).
%
%   Exporta paper_ieee/figuras/fig_step_response_flat.png (300 DPI).

close all;
root_dir = fileparts(fileparts(mfilename('fullpath')));
addpath(root_dir);
out_fig = fullfile(root_dir, 'paper_ieee', 'figuras');
if ~exist(out_fig, 'dir'), mkdir(out_fig); end

cfg = crear_configuracion();
cfg.simulacion.quiet = true;
cfg.planta.terrain3d.enable = false;
cfg.planta.slip.enable = false;
cfg.planta.sensores.gyro_noise_std = 0;
dt = cfg.simulacion.dt;

tipos   = {'ackermann', 'geometrico', 'fuzzy_fis'};
nombres = {'Double Ackermann', 'Geometric ICR', 'Triple Sugeno FIS'};

%% =========================================================================
%% PRUEBA A: ESCALON LATERAL (+25 cm) EN RECTA DE 7.0 m
%% =========================================================================
ds = 0.02;
L_a = 7.0;
s_a = 0:ds:L_a;
n_a = numel(s_a);
ruta_a.path   = [s_a; zeros(1, n_a)];
ruta_a.theta  = zeros(1, n_a);
ruta_a.kappa  = zeros(1, n_a);
ruta_a.d_vert = L_a - s_a;
ruta_a.ds     = ds;

cfg_a = cfg;
cfg_a.simulacion.initial_pose = [0; 0.25; 0];
cfg_a.simulacion.T_max = 30.0;
N_a = simulacion.numero_pasos(cfg_a.simulacion);
ent_a = crear_entorno_ideal(n_a, N_a);

H_a = cell(1, 3);
tbl_a = struct();
fprintf('\n=== STAGE 1 - TEST A: LATERAL STEP (+25 cm, FLAT IDEAL) ===\n');
fprintf('%-20s | %6s | %6s | %6s | %8s | %7s | %8s\n', ...
    'Controller', 'tr[s]', 'ts[s]', 'Mp[%]', 'ITSE', 'E[J]', 'min_th[deg]');
fprintf('%s\n', repmat('-', 1, 78));

for i = 1:3
    H = simulacion.simular(nombres{i}, tipos{i}, cfg_a, ruta_a, ent_a);
    H_a{i} = H;
    n = H.n_steps;
    t = (0:n-1) * dt;
    ed = H.e_d(1:n);
    eth_deg = rad2deg(H.e_th(1:n));

    % Tiempo de bajada 90% -> 10% (22.5 cm -> 2.5 cm)
    i90 = find(ed <= 0.90 * 0.25, 1, 'first');
    i10 = find(ed <= 0.10 * 0.25, 1, 'first');
    if isempty(i90) || isempty(i10)
        tr = NaN;
    else
        tr = t(i10) - t(i90);
    end

    % Sobreimpulso lateral Mp (%)
    mp = max(0, -min(ed)) / 0.25 * 100;

    % Tiempo de establecimiento banda +/-2% (+/-0.5 cm)
    out_band = find(abs(ed) > 0.005, 1, 'last');
    if isempty(out_band)
        ts = 0;
    elseif out_band < n
        ts = t(out_band + 1);
    else
        ts = t(end);
    end

    itse = sum(t .* (ed.^2)) * dt;
    e_tot = H.E_fight(n);
    min_th = min(eth_deg);

    tbl_a(i).name = nombres{i};
    tbl_a(i).tr = tr; tbl_a(i).ts = ts; tbl_a(i).mp = mp;
    tbl_a(i).itse = itse; tbl_a(i).E = e_tot; tbl_a(i).min_th_deg = min_th;

    fprintf('%-20s | %6.2f | %6.2f | %6.1f | %8.4f | %7.2f | %8.2f\n', ...
        nombres{i}, tr, ts, mp, itse, e_tot, min_th);
end

%% =========================================================================
%% PRUEBA B: CURVA DE 90 DEG (R = 0.85 m) A RECTA DE 5.0 m
%% =========================================================================
R_b = 0.85;
L_arc = 0.5 * pi * R_b;
L_str = 5.0;
n_arc = round(L_arc / ds);
n_str = round(L_str / ds);

phi = linspace(0, pi/2, n_arc + 1);
x_arc = R_b * sin(phi);
y_arc = R_b * (1 - cos(phi));
th_arc = phi;
k_arc  = ones(size(phi)) / R_b;
dv_arc = L_arc - phi * R_b; % distancia al fin de la curva

s_str = linspace(ds, L_str, n_str);
x_str = R_b * ones(size(s_str));
y_str = R_b + s_str;
th_str = (pi/2) * ones(size(s_str));
k_str  = zeros(size(s_str));
dv_str = L_str - s_str; % distancia a la meta

ruta_b.path   = [x_arc, x_str; y_arc, y_str];
ruta_b.theta  = [th_arc, th_str];
ruta_b.kappa  = [k_arc, k_str];
ruta_b.d_vert = [dv_arc, dv_str];
ruta_b.ds     = ds;
n_b = size(ruta_b.path, 2);

cfg_b = cfg;
cfg_b.simulacion.initial_pose = [0; 0; 0];
cfg_b.simulacion.T_max = 35.0;
N_b = simulacion.numero_pasos(cfg_b.simulacion);
ent_b = crear_entorno_ideal(n_b, N_b);

H_b = cell(1, 3);
tbl_b = struct();
t_exit_arr = zeros(1, 3);

fprintf('\n=== STAGE 1 - TEST B: 90-DEG CURVE TO STRAIGHT (POST-CURVE STANDARDIZED) ===\n');
fprintf('%-20s | %6s | %10s | %10s | %9s | %7s\n', ...
    'Controller', 'T[s]', '|ed|max[cm]', '|eth|max[deg]', 'ts_post[s]', 'E[J]');
fprintf('%s\n', repmat('-', 1, 78));

for i = 1:3
    H = simulacion.simular(nombres{i}, tipos{i}, cfg_b, ruta_b, ent_b);
    H_b{i} = H;
    n = H.n_steps;
    t = (0:n-1) * dt;
    ed = H.e_d(1:n);
    eth_deg = rad2deg(H.e_th(1:n));

    % Instante de salida de la curva (y >= R_b, donde comienza la recta vertical)
    idx_exit = find(H.pose(2, 1:n) >= R_b, 1, 'first');
    if isempty(idx_exit), idx_exit = n; end
    t_exit = t(idx_exit);
    t_exit_arr(i) = t_exit;

    % Metricas estandarizadas en fase post-curva (t >= t_exit)
    ed_post  = ed(idx_exit:n);
    eth_post = eth_deg(idx_exit:n);
    t_rel    = t(idx_exit:n) - t_exit;

    ed_max_post_cm   = 100 * max(abs(ed_post));
    eth_max_post_deg = max(abs(eth_post));

    % Asentamiento post-curva: |e_d| <= 1 cm y |e_theta| <= 1 deg permanente
    out_post = find(abs(ed_post) > 0.01 | abs(eth_post) > 1.0, 1, 'last');
    if isempty(out_post)
        ts_post = 0;
    elseif out_post < numel(t_rel)
        ts_post = t_rel(out_post + 1);
    else
        ts_post = t_rel(end);
    end

    e_tot = H.E_fight(n);
    tbl_b(i).name = nombres{i};
    tbl_b(i).T = H.elapsed_time;
    tbl_b(i).ed_max_post_cm = ed_max_post_cm;
    tbl_b(i).eth_max_post_deg = eth_max_post_deg;
    tbl_b(i).ts_post = ts_post;
    tbl_b(i).E = e_tot;

    fprintf('%-20s | %6.2f | %10.2f | %10.2f | %9.2f | %7.2f\n', ...
        nombres{i}, H.elapsed_time, ed_max_post_cm, eth_max_post_deg, ts_post, e_tot);
end

%% =========================================================================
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

res = struct('tbl_a', tbl_a, 'tbl_b', tbl_b);
fprintf('\n[DONE] Saved standardized fig_step_response_flat.png to %s\n', out_fig);
end

function ent = crear_entorno_ideal(n_path, n_steps)
ent.seed = 0;
ent.mu_path = 0.80 * ones(1, n_path);
ent.terrain = planta.terreno_plano();
ent.gyro_noise = zeros(1, n_steps);
end
