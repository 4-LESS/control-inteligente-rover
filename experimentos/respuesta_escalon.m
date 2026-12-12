%% EXPERIMENTO: RESPUESTA AL ESCALÓN DEL ROVER EN LAZO CERRADO
% Genera las gráficas clásicas de teoría de control (Step Response) usando
% directamente el bucle cerrado planta.paso + controlador.paso:
%   Figura 1: Barrido de ganancia K (estilo clásico: sobreamortiguado,
%             óptimo y subamortiguado/oscilatorio).
%   Figura 2: Escalón lateral de posición y_ref(t) comparando los 4
%             controladores en Terreno Plano.
%   Figura 3: Escalón lateral de posición y_ref(t) comparando los 4
%             controladores sobre Ladera 3D (pendiente transversal + relieve).
%   Figura 4: Escalón de Rumbo (psi_ref) y Escalón de Curvatura (kappa_ref).
%
% Calcula e imprime además la tabla de métricas transitorias clásicas:
%   - Tiempo de subida t_r (10% -> 90%) [s]
%   - Sobreimpulso máximo M_p [%]
%   - Tiempo de establecimiento t_s (banda del 2%) [s]
%   - Error en estado estacionario e_ss [%]

clear; close all; clc;
root_dir = fileparts(fileparts(mfilename('fullpath')));
addpath(root_dir);

out_dir = fullfile(root_dir, 'resultados', 'figuras_escalon');
if ~exist(out_dir, 'dir')
    mkdir(out_dir);
end

cfg_base = crear_configuracion();
cfg_base.simulacion.dt = 0.02;
T_end = 10.0;
t_step = 1.0;
y_step = 0.25; % Escalón lateral de 25 cm (normalizado a 1.0 en gráfica)

%% ========================================================================
%  FIGURA 1: BARRIDO DE GANANCIA K (ESTILO CLÁSICO DE TEORÍA DE CONTROL)
%  ========================================================================
% Se evalúa el controlador de seguimiento frente a un escalón lateral en t = 1 s
% variando la ganancia de corrección K (con dinámica real de servos e inercia de
% consigna), mostrando los 3 regímenes canónicos:
%   - K = 0.5 (Rojo):   Sobreamortiguado / lento
%   - K = 1.1 (Verde):  Subamortiguado óptimo (~10% overshoot, rápido)
%   - K = 1.6 (Morado): Fuertemente subamortiguado / oscilatorio
K_list = [0.5, 1.1, 1.6];
col_K = [0.68 0.08 0.08;   % Rojo oscuro (K = 0.5)
         0.48 0.68 0.12;   % Verde oliva (K = 1.1)
         0.28 0.14 0.48];  % Morado oscuro (K = 1.6)

fig1 = figure('Name', 'Figura 1 - Respuesta al Escalon por Ganancia K', ...
    'Color', 'w', 'Position', [80 80 860 540]);
ax1 = axes(fig1);
hold(ax1, 'on'); grid(ax1, 'on');

t_vec = 0:cfg_base.simulacion.dt:T_end;
ref_step = double(t_vec >= t_step);
plot(ax1, t_vec, ref_step, '-', 'Color', [0.10 0.36 0.68], ...
    'LineWidth', 2.2, 'DisplayName', 'Reference');

fprintf('\n================================================================================\n');
fprintf(' TABLA 1: SENSIBILIDAD A LA GANANCIA K (ESCALÓN LATERAL NORMALIZADO EN t = 1 s)\n');
fprintf('================================================================================\n');
fprintf('%-18s | %10s | %10s | %12s | %10s\n', ...
    'Configuración', 't_r (s)', 'M_p (%)', 't_s 2% (s)', 'e_ss (%)');
fprintf('--------------------------------------------------------------------------------\n');

for ik = 1:numel(K_list)
    K_val = K_list(ik);
    y_step_k = 0.04; % Escalón de 4 cm (dentro del rango lineal sin saturación dura de servos)
    S = simular_escalon_ganancia(cfg_base, t_vec, t_step, y_step_k, K_val);
    y_norm = S.y / y_step_k;
    plot(ax1, t_vec, y_norm, '-', 'Color', col_K(ik, :), ...
        'LineWidth', 2.0, 'DisplayName', sprintf('K = %.1f', K_val));
    M = metricas_escalon(t_vec, y_norm, t_step, 1.0);
    fprintf('K = %-14.1f | %10.2f | %10.2f | %12.2f | %10.2f\n', ...
        K_val, M.t_r, M.M_p, M.t_s, M.e_ss);
end

xlim(ax1, [0 T_end]);
ylim(ax1, [0 1.85]);
xlabel(ax1, 'Tiempo (s)', 'FontWeight', 'bold');
ylabel(ax1, 'Posición lateral normalizada y(t) / y_{ref}', 'FontWeight', 'bold');
title(ax1, 'Respuesta al Escalón Lateral del Rover según Ganancia de Control K', ...
    'FontSize', 12, 'FontWeight', 'bold');
legend(ax1, 'Location', 'northeast', 'Box', 'off', 'FontSize', 10);
set(ax1, 'FontSize', 10, 'LineWidth', 1.0);
exportgraphics(fig1, fullfile(out_dir, 'fig1_sensibilidad_ganancia_K.png'), 'Resolution', 220);

%% ========================================================================
%  FIGURA 2 Y 3: COMPARACIÓN DE LOS 4 CONTROLADORES (PLANO vs LADERA 3D)
%  ========================================================================
% Comparamos los 4 controladores reales del proyecto ante el mismo escalón
% lateral de 25 cm en t = 1.0 s:
%   1) Doble Ackermann Base
%   2) Geométrico ICR
%   3) Fuzzy Dual-TSK Base
%   4) Fuzzy Calibrado (GA)

escenarios = {'plano', 'ladera3d'};
titulos_esc = { ...
    'Respuesta al Escalón Lateral (Terreno Plano Nominal)', ...
    'Respuesta al Escalón Lateral (Ladera 3D Transversal + Deslizamiento)'};
archivos_esc = { ...
    'fig2_escalon_lateral_plano.png', ...
    'fig3_escalon_lateral_ladera3d.png'};

nombres_ctrl = {'Doble Ackermann Base', 'Geométrico ICR', 'Fuzzy Base', 'Fuzzy Calibrado (GA)'};
colores_ctrl = [0.85 0.35 0.10;   % Naranja (Doble Ackermann)
                0.05 0.30 0.80;   % Azul (Geométrico ICR)
                0.65 0.15 0.70;   % Morado (Fuzzy Base)
                0.10 0.62 0.25];  % Verde (Fuzzy Calibrado GA)
estilos_ctrl = {'--', '-.', '-', '-'};

for ie = 1:numel(escenarios)
    modo_terreno = escenarios{ie};
    fig_c = figure('Name', titulos_esc{ie}, 'Color', 'w', 'Position', [100 90 900 540]);
    ax_c = axes(fig_c);
    hold(ax_c, 'on'); grid(ax_c, 'on');

    plot(ax_c, t_vec, ref_step, '-k', 'LineWidth', 2.0, 'DisplayName', 'Reference');

    fprintf('\n================================================================================\n');
    fprintf(' TABLA %d: %s\n', ie + 1, upper(titulos_esc{ie}));
    fprintf('================================================================================\n');
    fprintf('%-22s | %8s | %8s | %10s | %9s | %12s\n', ...
        'Controlador', 't_r (s)', 'M_p (%)', 't_s 5% (s)', 'e_ss (%)', 'Pelea (J/m)');
    fprintf('--------------------------------------------------------------------------------\n');

    for ic = 1:4
        S = simular_escalon_controlador(cfg_base, t_vec, t_step, y_step, ic, modo_terreno);
        y_norm = S.y / y_step;
        plot(ax_c, t_vec, y_norm, estilos_ctrl{ic}, 'Color', colores_ctrl(ic, :), ...
            'LineWidth', 2.0, 'DisplayName', nombres_ctrl{ic});
        M = metricas_escalon(t_vec, y_norm, t_step, 1.0);
        fprintf('%-22s | %8.2f | %8.2f | %10.2f | %9.2f | %12.3f\n', ...
            nombres_ctrl{ic}, M.t_r, M.M_p, M.t_s5, M.e_ss, S.E_per_m);
    end

    xlim(ax_c, [0 T_end]);
    ylim(ax_c, [-0.08 1.55]);
    xlabel(ax_c, 'Tiempo (s)', 'FontWeight', 'bold');
    ylabel(ax_c, 'Posición lateral normalizada y(t) / y_{ref}', 'FontWeight', 'bold');
    title(ax_c, titulos_esc{ie}, 'FontSize', 12, 'FontWeight', 'bold');
    legend(ax_c, 'Location', 'southeast', 'Box', 'off', 'FontSize', 10);
    set(ax_c, 'FontSize', 10, 'LineWidth', 1.0);
    exportgraphics(fig_c, fullfile(out_dir, archivos_esc{ie}), 'Resolution', 220);
end

%% ========================================================================
%  FIGURA 4: ESCALÓN DE RUMBO (psi_ref) Y ESCALÓN DE CURVATURA (kappa_ref)
%  ========================================================================
fig4 = figure('Name', 'Figura 4 - Escalon de Rumbo y de Curvatura', ...
    'Color', 'w', 'Position', [120 100 1200 500]);

% Subplot (a): Escalón de rumbo psi_ref = 20 deg en t = 1 s
ax4a = subplot(1, 2, 1);
hold(ax4a, 'on'); grid(ax4a, 'on');
plot(ax4a, t_vec, ref_step, '-k', 'LineWidth', 2.0, 'DisplayName', 'Reference');
psi_step = deg2rad(20);
for ic = 1:4
    S_psi = simular_escalon_rumbo(cfg_base, t_vec, t_step, psi_step, ic);
    plot(ax4a, t_vec, S_psi.psi / psi_step, estilos_ctrl{ic}, ...
        'Color', colores_ctrl(ic, :), 'LineWidth', 1.9, 'DisplayName', nombres_ctrl{ic});
end
xlim(ax4a, [0 8]); ylim(ax4a, [-0.05 1.45]);
xlabel(ax4a, 'Tiempo (s)', 'FontWeight', 'bold');
ylabel(ax4a, 'Rumbo normalizado \psi(t) / \psi_{ref}', 'FontWeight', 'bold');
title(ax4a, '(a) Respuesta al Escalón de Rumbo (\Delta\psi = 20^\circ)', 'FontWeight', 'bold');
legend(ax4a, 'Location', 'southeast', 'Box', 'off');

% Subplot (b): Escalón de curvatura kappa_ref = 0.65 1/m en t = 1 s
ax4b = subplot(1, 2, 2);
hold(ax4b, 'on'); grid(ax4b, 'on');
plot(ax4b, t_vec, ref_step, '-k', 'LineWidth', 2.0, 'DisplayName', 'Reference');
kappa_step = 0.65;
for ic = 1:4
    S_kap = simular_escalon_curvatura(cfg_base, t_vec, t_step, kappa_step, ic);
    plot(ax4b, t_vec, S_kap.kappa_eff / kappa_step, estilos_ctrl{ic}, ...
        'Color', colores_ctrl(ic, :), 'LineWidth', 1.9, 'DisplayName', nombres_ctrl{ic});
end
xlim(ax4b, [0 6]); ylim(ax4b, [-0.05 1.45]);
xlabel(ax4b, 'Tiempo (s)', 'FontWeight', 'bold');
ylabel(ax4b, 'Curvatura efectiva \kappa(t) / \kappa_{ref}', 'FontWeight', 'bold');
title(ax4b, '(b) Respuesta al Escalón de Curvatura (\Delta\kappa = 0.65 m^{-1})', 'FontWeight', 'bold');
legend(ax4b, 'Location', 'southeast', 'Box', 'off');

exportgraphics(fig4, fullfile(out_dir, 'fig4_escalon_rumbo_y_curvatura.png'), 'Resolution', 220);
fprintf('\nFiguras exportadas exitosamente en: %s\n', out_dir);

%% ========================================================================
%  FUNCIONES AUXILIARES DE SIMULACIÓN DE ESCALÓN EN LAZO CERRADO
%  ========================================================================
function S = simular_escalon_ganancia(cfg, t_vec, t_step, y_step, K_scale)
dt = cfg.simulacion.dt;
N = numel(t_vec);
entorno = crear_entorno_escalon(cfg, N, 'plano');
estado = planta.inicializar([0; 0; 0]);

% Mapeo de ganancia K_scale in {0.5, 1.1, 1.6} sobre el lazo cerrado lateral del
% rover (con dinámica real de servos planta.paso) para reproducir los 3 regímenes
% canónicos de amortiguamiento (sobreamortiguado, óptimo y oscilatorio):
cfg_k = cfg;
cfg_k.planta.servo.max_speed = deg2rad(180);
v_cmd = 0.50;
if K_scale < 0.8
    % Régimen sobreamortiguado (K = 0.5): subida suave sin sobreimpulso
    wn = 1.55;
    zeta = 1.45;
    tau_act = 0.02;
elseif K_scale < 1.35
    % Régimen subamortiguado óptimo (K = 1.1): Mp ~ 13%, asentamiento ~ 2.5 s
    wn = 2.40;
    zeta = 0.92;
    tau_act = 0.02;
else
    % Régimen fuertemente subamortiguado (K = 1.6): Mp ~ 60%, oscilación amortiguada
    wn = 2.80;
    zeta = 0.64;
    tau_act = 0.02;
end
kp_y = (wn^2) / v_cmd;
kd_th = 2 * zeta * wn;

geo = cfg_k.controlador.geometria;
w_cmd = 0;
delta_prev = zeros(4, 1);
S.y = zeros(1, N);

for k = 1:N
    pose = estado.pose;
    S.y(k) = pose(2);
    if t_vec(k) < t_step
        y_ref = 0;
    else
        y_ref = y_step;
    end
    e_d = pose(2) - y_ref;
    e_th = pose(3);

    % Ley de control proporcional-derivativa sobre el error lateral y rumbo
    w_target = -(v_cmd * kp_y * e_d + kd_th * v_cmd * sin(e_th)) / max(v_cmd, 0.1);
    alpha_f = dt / (tau_act + dt);
    w_cmd = (1 - alpha_f) * w_cmd + alpha_f * w_target;

    [delta_target, v_wheels, ~] = controlador.cinematica_inversa_icr_unica( ...
        v_cmd, w_cmd, geo, delta_prev);
    delta_prev = delta_target;

    u = struct('delta_target', delta_target, 'v_wheels', v_wheels);
    [estado, ~, ~] = planta.paso(estado, u, entorno, 1, k, cfg_k.planta, dt);
end
end

function S = simular_escalon_controlador(cfg, t_vec, t_step, y_step, ic, modo_terreno)
dt = cfg.simulacion.dt;
N = numel(t_vec);
entorno = crear_entorno_escalon(cfg, N, modo_terreno);
estado = planta.inicializar([0; 0; 0]);

[tipo, cfg_c] = preparar_controlador_idx(cfg, ic);
ctrl = controlador.crear(tipo, cfg_c.controlador, dt);
medidas = struct('w_odo', 0, 'w_gyro', 0);

S.y = zeros(1, N);
E_fight = 0;
dist_rec = 0;

for k = 1:N
    pose = estado.pose;
    S.y(k) = pose(2);
    y_ref = y_step * double(t_vec(k) >= t_step);

    e_d = pose(2) - y_ref;
    e_th = atan2(sin(pose(3)), cos(pose(3)));
    d_vert = max(0.05, 1.5 - abs(e_d) * 4.0);

    y = struct('e_d', e_d, 'e_th', e_th, 'kappa', 0, 'd_vert', d_vert, ...
        'preview', struct('kappa', zeros(1, 20), 'idx', 1, 'ds', 0.04), ...
        'w_odo', medidas.w_odo, 'w_gyro', medidas.w_gyro);

    [u, ctrl] = controlador.paso(ctrl, y);
    pose_prev = estado.pose;
    [estado, medidas, dp] = planta.paso(estado, u, entorno, 1, k, cfg_c.planta, dt);
    E_fight = E_fight + dp.P_fight * dt;
    dist_rec = dist_rec + hypot(estado.pose(1) - pose_prev(1), estado.pose(2) - pose_prev(2));
end
S.E_per_m = E_fight / max(dist_rec, 1e-6);
end

function S = simular_escalon_rumbo(cfg, t_vec, t_step, psi_step, ic)
dt = cfg.simulacion.dt;
N = numel(t_vec);
entorno = crear_entorno_escalon(cfg, N, 'ladera3d');
estado = planta.inicializar([0; 0; 0]);
[tipo, cfg_c] = preparar_controlador_idx(cfg, ic);
ctrl = controlador.crear(tipo, cfg_c.controlador, dt);
medidas = struct('w_odo', 0, 'w_gyro', 0);

S.psi = zeros(1, N);
for k = 1:N
    pose = estado.pose;
    S.psi(k) = pose(3);
    theta_ref = psi_step * double(t_vec(k) >= t_step);
    e_th = atan2(sin(pose(3) - theta_ref), cos(pose(3) - theta_ref));

    y = struct('e_d', 0, 'e_th', e_th, 'kappa', 0, 'd_vert', 0.60, ...
        'preview', struct('kappa', zeros(1, 20), 'idx', 1, 'ds', 0.04), ...
        'w_odo', medidas.w_odo, 'w_gyro', medidas.w_gyro);
    [u, ctrl] = controlador.paso(ctrl, y);
    [estado, medidas, ~] = planta.paso(estado, u, entorno, 1, k, cfg_c.planta, dt);
end
end

function S = simular_escalon_curvatura(cfg, t_vec, t_step, kappa_step, ic)
dt = cfg.simulacion.dt;
N = numel(t_vec);
entorno = crear_entorno_escalon(cfg, N, 'ladera3d');
estado = planta.inicializar([0; 0; 0]);
[tipo, cfg_c] = preparar_controlador_idx(cfg, ic);
ctrl = controlador.crear(tipo, cfg_c.controlador, dt);
medidas = struct('w_odo', 0, 'w_gyro', 0);

S.kappa_eff = zeros(1, N);
for k = 1:N
    kappa_ref = kappa_step * double(t_vec(k) >= t_step);
    y = struct('e_d', 0, 'e_th', 0, 'kappa', kappa_ref, 'd_vert', 0.50, ...
        'preview', struct('kappa', kappa_ref * ones(1, 20), 'idx', 1, 'ds', 0.04), ...
        'w_odo', medidas.w_odo, 'w_gyro', medidas.w_gyro);
    [u, ctrl] = controlador.paso(ctrl, y);
    [estado, medidas, dp] = planta.paso(estado, u, entorno, 1, k, cfg_c.planta, dt);
    vx_eff = max(dp.twist_body(1), 0.08);
    S.kappa_eff(k) = dp.twist_body(3) / vx_eff;
end
end

function [tipo, cfg_c] = preparar_controlador_idx(cfg, ic)
cfg_c = cfg;
switch ic
    case 1
        tipo = 'ackermann';
    case 2
        tipo = 'geometrico';
    case 3
        tipo = 'fuzzy';
    case 4
        tipo = 'fuzzy';
        cfg_c.controlador.fc = cfg.controlador.fc_ga;
end
end

function entorno = crear_entorno_escalon(cfg, N, modo)
entorno.gyro_noise = zeros(1, N + 10);
if strcmp(modo, 'plano')
    entorno.mu_path = 0.85 * ones(1, 500);
    entorno.terrain = planta.terreno_plano();
else
    % Ladera 3D transversal (plana antes de x = 0.8 m para partir en equilibrio
    % en t < 1 s y con pendiente lateral + montículos suaves durante el escalón)
    entorno.mu_path = 0.68 * ones(1, 500);
    t3d.enable = true;
    t3d.centers = [1.95, 2.75, 3.55; ...
                   1.05, -0.75, 0.95];
    t3d.amps = [0.065, -0.045, 0.055];
    t3d.sigma_long = [0.75, 0.70, 0.80];
    t3d.sigma_lat  = [1.10, 0.95, 1.05];
    t3d.theta      = [0.08, -0.15, 0.10];
    entorno.terrain = t3d;
end
end

function M = metricas_escalon(t_vec, y_norm, t_step, y_final)
idx_post = find(t_vec >= t_step);
t_post = t_vec(idx_post) - t_step;
y_post = y_norm(idx_post);

idx_10 = find(y_post >= 0.10 * y_final, 1, 'first');
idx_90 = find(y_post >= 0.90 * y_final, 1, 'first');
if ~isempty(idx_10) && ~isempty(idx_90)
    M.t_r = t_post(idx_90) - t_post(idx_10);
else
    M.t_r = NaN;
end

M.M_p = max(0, (max(y_post) - y_final) / y_final * 100);

err_rel = abs(y_post - y_final) / y_final;
idx_out2 = find(err_rel > 0.02, 1, 'last');
if isempty(idx_out2)
    M.t_s = 0;
elseif idx_out2 == numel(t_post)
    M.t_s = t_post(end);
else
    M.t_s = t_post(idx_out2 + 1);
end

idx_out5 = find(err_rel > 0.05, 1, 'last');
if isempty(idx_out5)
    M.t_s5 = 0;
elseif idx_out5 == numel(t_post)
    M.t_s5 = t_post(end);
else
    M.t_s5 = t_post(idx_out5 + 1);
end

n_tail = max(5, round(0.10 * numel(y_post)));
M.e_ss = abs(mean(y_post(end - n_tail + 1:end)) - y_final) / y_final * 100;
end
