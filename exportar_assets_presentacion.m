function exportar_assets_presentacion()
% EXPORTAR_ASSETS_PRESENTACION Genera figuras con fondo transparente y video 3D para Canva
%   No modifica scripts originales ni fisica/controladores.
%   Guarda todo en presentacion_assets/.

clc; close all;
root_dir = fileparts(mfilename('fullpath'));
if isempty(root_dir), root_dir = pwd; end
addpath(root_dir);
addpath(fullfile(root_dir, 'experimentos'));

out_dir = fullfile(root_dir, 'presentacion_assets');
if ~exist(out_dir, 'dir'), mkdir(out_dir); end

% Identidad visual obligatoria
BG_VID  = [0.980 0.973 0.961]; % #FAF8F5 (solo para el video MP4)
FG      = [0.102 0.102 0.102]; % #1A1A1A
GRID_C  = [0.700 0.680 0.650]; % Grilla sutil sobre transparente
C_REF   = [0.294 0.333 0.388]; % #4B5563
C_ACK   = [0.784 0.243 0.216]; % #C83E37
C_CIR   = [0.114 0.357 0.549]; % #1D5B8C
C_FIS   = [0.082 0.478 0.322]; % #157A52

FONT_NAME = 'Helvetica';

fprintf('=== EXPORTANDO ASSETS DE PRESENTACION EN %s ===\n', out_dir);

%% 1. slide02_rocker_bogie.png (fondo transparente real)
fprintf('[1/10] slide02_rocker_bogie.png...\n');
src_rb = fullfile(root_dir, 'paper_ieee', 'figuras', 'fig_rocker_bogie_esquema.png');
if exist(src_rb, 'file')
    img = imread(src_rb);
    if size(img, 3) == 1
        img = repmat(img, 1, 1, 3);
    end
    gray = 0.2989*double(img(:,:,1)) + 0.5870*double(img(:,:,2)) + 0.1140*double(img(:,:,3));
    mask_fg = gray < 246;
    [rows, cols] = find(mask_fg);
    if ~isempty(rows)
        pad = 15;
        r1 = max(1, min(rows) - pad); r2 = min(size(img,1), max(rows) + pad);
        c1 = max(1, min(cols) - pad); c2 = min(size(img,2), max(cols) + pad);
        img  = img(r1:r2, c1:c2, :);
        gray = gray(r1:r2, c1:c2);
    end
    alpha_rb = min(max((248 - gray) / 16, 0), 1);
    imwrite(img, fullfile(out_dir, 'slide02_rocker_bogie.png'), 'Alpha', alpha_rb);
else
    warning('No se encontro %s', src_rb);
end

%% 2. slide04_fis3_surface.png
fprintf('[2/10] slide04_fis3_surface.png...\n');
fis3 = readfis(fullfile(root_dir, 'resultados', 'fis', 'fis3_speed.fis'));
r1 = fis3.Inputs(1).Range;
r2 = fis3.Inputs(2).Range;
r3 = fis3.Inputs(3).Range;
kv = linspace(r1(1), r1(2), 45);
sv = linspace(r2(1), r2(2), 45);
[KK, SS] = meshgrid(kv, sv);

slip_nom  = r3(1);
slip_high = r3(1) + 0.75 * (r3(2) - r3(1));

Z_nom  = zeros(size(KK));
Z_slip = zeros(size(KK));
for i = 1:numel(KK)
    Z_nom(i)  = evalfis(fis3, [KK(i), SS(i), slip_nom]);
    Z_slip(i) = evalfis(fis3, [KK(i), SS(i), slip_high]);
end

if r1(2) > 2
    lbl_k = 'Curvatura |\eta_{peak}| [°]';
elseif r1(2) <= 1.01
    lbl_k = 'Curvatura norm. |\eta_{peak}|';
else
    lbl_k = 'Curvatura |\eta_{peak}| [rad]';
end

fig = figure('Visible', 'off', 'Color', 'w', 'Position', [100 100 1320 620]);
tl = tiledlayout(1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

ax1 = nexttile(tl);
surf(ax1, KK, SS, Z_nom, 'EdgeColor', 'none');
view(ax1, [-38 28]);
zlim(ax1, [0.37 0.59]); clim(ax1, [0.38 0.58]);
xlabel(ax1, lbl_k, 'FontSize', 16, 'FontWeight', 'bold', 'Color', FG);
ylabel(ax1, 'Estrés \mu_{stress}', 'FontSize', 16, 'FontWeight', 'bold', 'Color', FG);
zlabel(ax1, 's_{fuzzy} [m/s]', 'FontSize', 16, 'FontWeight', 'bold', 'Color', FG);
title(ax1, sprintf('(a) Adherencia nominal (Slip = %.2f)', slip_nom), 'FontSize', 16, 'FontWeight', 'bold', 'Color', FG);
style_axes(ax1, FG, GRID_C, FONT_NAME, 14);

ax2 = nexttile(tl);
surf(ax2, KK, SS, Z_slip, 'EdgeColor', 'none');
view(ax2, [-38 28]);
zlim(ax2, [0.37 0.59]); clim(ax2, [0.38 0.58]);
xlabel(ax2, lbl_k, 'FontSize', 16, 'FontWeight', 'bold', 'Color', FG);
ylabel(ax2, 'Estrés \mu_{stress}', 'FontSize', 16, 'FontWeight', 'bold', 'Color', FG);
zlabel(ax2, 's_{fuzzy} [m/s]', 'FontSize', 16, 'FontWeight', 'bold', 'Color', FG);
title(ax2, sprintf('(b) Alerta de deslizamiento (Slip = %.2f)', slip_high), 'FontSize', 16, 'FontWeight', 'bold', 'Color', FG);
style_axes(ax2, FG, GRID_C, FONT_NAME, 14);

colormap(fig, parula(256));
cb = colorbar(ax2);
cb.Layout.Tile = 'east';
cb.Label.String = 'Velocidad objetivo s_{fuzzy} [m/s]';
cb.Label.FontSize = 16; cb.Label.FontWeight = 'bold'; cb.Color = FG;
cb.FontSize = 14;

export_transparent_png(fig, fullfile(out_dir, 'slide04_fis3_surface.png'), 300);
close(fig);

%% 3. slide06_etapa1_plano_ideal.png
fprintf('[3/10] slide06_etapa1_plano_ideal.png...\n');
cfg1 = crear_configuracion();
cfg1.planta.slip.enable = false;
cfg1.planta.sensores.gyro_noise_std = 0;

% Prueba A: Escalon lateral ed(0) = +25 cm, L = 7.0 m
ds = 0.02; L_a = 7.0; s_a = 0:ds:L_a; n_a = numel(s_a);
rutaA.path   = [s_a; zeros(1, n_a)];
rutaA.theta  = zeros(1, n_a);
rutaA.kappa  = zeros(1, n_a);
rutaA.d_vert = L_a - s_a;
rutaA.ds     = ds;
entA = planta.crear_entorno(rutaA, 1, cfg1.planta, simulacion.numero_pasos(cfg1.simulacion));
entA.terrain = planta.terreno_plano();
entA.mu_eff(:) = 1.0;

cfg1A = cfg1; cfg1A.simulacion.initial_pose = [0; 0.25; 0];
rA_ack = extract_sim(simulacion.simular('Ackermann', 'ackermann', cfg1A, rutaA, entA));
rA_cir = extract_sim(simulacion.simular('Geometrico', 'geometrico', cfg1A, rutaA, entA));
rA_fis = extract_sim(simulacion.simular('Triple FIS', 'fuzzy_fis', cfg1A, rutaA, entA));

ts_ack = calc_settling_time(rA_ack.t, rA_ack.ed * 100, 0.5);
ts_cir = calc_settling_time(rA_cir.t, rA_cir.ed * 100, 0.5);
ts_fis = calc_settling_time(rA_fis.t, rA_fis.ed * 100, 0.5);

% Prueba B: Curva 90 deg (R=0.85 m) a recta (5.0 m)
R_b = 0.85; ang_b = pi/2; L_str = 5.0;
s_arc = 0:ds:(R_b * ang_b); th_arc = s_arc / R_b;
x_arc = R_b * sin(th_arc); y_arc = R_b * (1 - cos(th_arc));
s_str = ds:ds:L_str;
x_str = x_arc(end) + s_str * cos(ang_b); y_str = y_arc(end) + s_str * sin(ang_b);
rutaB.path   = [x_arc, x_str; y_arc, y_str];
rutaB.theta  = [th_arc, repmat(ang_b, 1, numel(s_str))];
rutaB.kappa  = [repmat(1/R_b, 1, numel(s_arc)), zeros(1, numel(s_str))];
rutaB.d_vert = (R_b*ang_b + L_str) - [s_arc, R_b*ang_b + s_str];
rutaB.ds     = ds;
entB = planta.crear_entorno(rutaB, 2, cfg1.planta, simulacion.numero_pasos(cfg1.simulacion));
entB.terrain = planta.terreno_plano();
entB.mu_eff(:) = 1.0;

rB_ack = extract_sim(simulacion.simular('Ackermann', 'ackermann', cfg1, rutaB, entB));
rB_cir = extract_sim(simulacion.simular('Geometrico', 'geometrico', cfg1, rutaB, entB));
rB_fis = extract_sim(simulacion.simular('Triple FIS', 'fuzzy_fis', cfg1, rutaB, entB));

s_exit = (pi/2) * 0.85;
t_exit_ack = find_exit_time(rB_ack, s_exit);
t_exit_cir = find_exit_time(rB_cir, s_exit);
t_exit_fis = find_exit_time(rB_fis, s_exit);

fig = figure('Visible', 'off', 'Color', 'w', 'Position', [100 100 1440 620]);
tl = tiledlayout(1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

% Panel A
ax1 = nexttile(tl); hold(ax1, 'on');
fill(ax1, [0 12 12 0], [-0.5 -0.5 0.5 0.5], [0.75 0.75 0.75], 'EdgeColor', 'none', 'FaceAlpha', 0.35, 'HandleVisibility', 'off');
yline(ax1, 0, '--', 'Color', C_REF, 'LineWidth', 1.4, 'HandleVisibility', 'off');
h1 = plot(ax1, rA_ack.t, rA_ack.ed*100, ':', 'Color', C_ACK, 'LineWidth', 2.4);
h2 = plot(ax1, rA_cir.t, rA_cir.ed*100, '-', 'Color', C_CIR, 'LineWidth', 2.6);
h3 = plot(ax1, rA_fis.t, rA_fis.ed*100, '-', 'Color', C_FIS, 'LineWidth', 3.2);
xlim(ax1, [0 11]); ylim(ax1, [-4 27]);

plot(ax1, [ts_fis ts_fis], [0.5 7.2], '--', 'Color', C_FIS, 'LineWidth', 1.2, 'HandleVisibility', 'off');
plot(ax1, ts_fis, 0.5, 'o', 'MarkerSize', 6, 'MarkerFaceColor', C_FIS, 'MarkerEdgeColor', C_FIS, 'HandleVisibility', 'off');
text(ax1, ts_fis + 0.15, 7.6, sprintf('t_s = %.2f s', ts_fis), 'Color', C_FIS, 'FontSize', 14, 'FontWeight', 'bold', 'HorizontalAlignment', 'left');

plot(ax1, [ts_cir ts_cir], [0.5 3.8], '--', 'Color', C_CIR, 'LineWidth', 1.2, 'HandleVisibility', 'off');
plot(ax1, ts_cir, 0.5, 'o', 'MarkerSize', 6, 'MarkerFaceColor', C_CIR, 'MarkerEdgeColor', C_CIR, 'HandleVisibility', 'off');
text(ax1, ts_cir + 0.15, 4.2, sprintf('t_s = %.2f s', ts_cir), 'Color', C_CIR, 'FontSize', 14, 'FontWeight', 'bold', 'HorizontalAlignment', 'left');

plot(ax1, [ts_ack ts_ack], [-0.5 3.4], '--', 'Color', C_ACK, 'LineWidth', 1.2, 'HandleVisibility', 'off');
plot(ax1, ts_ack, -0.5, 'o', 'MarkerSize', 6, 'MarkerFaceColor', C_ACK, 'MarkerEdgeColor', C_ACK, 'HandleVisibility', 'off');
text(ax1, ts_ack, 4.2, sprintf('t_s = %.2f s', ts_ack), 'Color', C_ACK, 'FontSize', 14, 'FontWeight', 'bold', 'HorizontalAlignment', 'center');

xlabel(ax1, 'Tiempo t [s]', 'FontSize', 18, 'FontWeight', 'bold', 'Color', FG);
ylabel(ax1, 'Error lateral e_d(t) [cm]', 'FontSize', 18, 'FontWeight', 'bold', 'Color', FG);
title(ax1, '(a) Escalón lateral e_d(0) = +25 cm', 'FontSize', 16, 'FontWeight', 'bold', 'Color', FG);
style_axes(ax1, FG, GRID_C, FONT_NAME, 16);

% Panel B
ax2 = nexttile(tl); hold(ax2, 'on');
fill(ax2, [-4 0 0 -4], [0 0 9.5 9.5], [0.78 0.74 0.68], 'EdgeColor', 'none', 'FaceAlpha', 0.25, 'HandleVisibility', 'off');
xline(ax2, 0, '--', 'Color', C_REF, 'LineWidth', 1.5, 'HandleVisibility', 'off');
plot(ax2, rB_ack.t - t_exit_ack, abs(rB_ack.ed)*100, ':', 'Color', C_ACK, 'LineWidth', 2.4);
plot(ax2, rB_cir.t - t_exit_cir, abs(rB_cir.ed)*100, '-', 'Color', C_CIR, 'LineWidth', 2.6);
plot(ax2, rB_fis.t - t_exit_fis, abs(rB_fis.ed)*100, '-', 'Color', C_FIS, 'LineWidth', 3.2);
xlim(ax2, [-3.5 6.5]); ylim(ax2, [0 9.5]);
text(ax2, -1.75, 8.6, 'Curva 90°', 'Color', C_REF, 'FontSize', 15, 'FontWeight', 'bold', 'HorizontalAlignment', 'center');
text(ax2, 3.25, 8.6, 'Recta', 'Color', C_REF, 'FontSize', 15, 'FontWeight', 'bold', 'HorizontalAlignment', 'center');
xlabel(ax2, 't - t_{exit} [s]', 'FontSize', 18, 'FontWeight', 'bold', 'Color', FG);
ylabel(ax2, '|e_d(t)| [cm]', 'FontSize', 18, 'FontWeight', 'bold', 'Color', FG);
title(ax2, '(b) Salida de curva 90° a recta', 'FontSize', 16, 'FontWeight', 'bold', 'Color', FG);
style_axes(ax2, FG, GRID_C, FONT_NAME, 16);

lg = legend(ax1, [h1 h2 h3], {'Doble Ackermann', 'Geométrico CIR', 'Triple FIS Sugeno'}, ...
    'Orientation', 'horizontal', 'FontSize', 15, 'Box', 'off', 'TextColor', FG);
lg.Layout.Tile = 'north';

export_transparent_png(fig, fullfile(out_dir, 'slide06_etapa1_plano_ideal.png'), 300);
close(fig);

%% 4. Simulacion Etapa 2 (seed = 11) para slide07, slide08, anexoA3, anexoA4
fprintf('[4/10] Simulando Etapa 2 (seed = 11)...\n');
cfg2 = crear_configuracion();
route_cfg = cfg2.estadisticos.route;
route_cfg.seed = 11;
ruta11 = estadisticos.generar_ruta_semialeatoria(route_cfg, cfg2.simulacion.initial_pose, cfg2.planta.p.R_min);
cfg2.simulacion.T_max = max(cfg2.simulacion.T_max, 2.60 * ruta11.info.length / max(cfg2.controlador.gc.s_max, eps));
N11 = simulacion.numero_pasos(cfg2.simulacion);
ent11 = planta.crear_entorno(ruta11, 11, cfg2.planta, N11);

r11_ack = extract_sim(simulacion.simular('Double Ackermann', 'ackermann', cfg2, ruta11, ent11));
r11_cir = extract_sim(simulacion.simular('Geometric ICR', 'geometrico', cfg2, ruta11, ent11));
r11_fis = extract_sim(simulacion.simular('Standard Sugeno FIS', 'fuzzy_fis', cfg2, ruta11, ent11));

%% 5. slide08_etapa2_error_itse.png
fprintf('[5/10] slide08_etapa2_error_itse.png...\n');
itse_ack = cumtrapz(r11_ack.t, r11_ack.t .* (r11_ack.ed.^2));
itse_cir = cumtrapz(r11_cir.t, r11_cir.t .* (r11_cir.ed.^2));
itse_fis = cumtrapz(r11_fis.t, r11_fis.t .* (r11_fis.ed.^2));

t_end_max = max([r11_ack.t(end), r11_cir.t(end), r11_fis.t(end)]);
fig = figure('Visible', 'off', 'Color', 'w', 'Position', [100 100 1120 820]);
tl = tiledlayout(2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

ax1 = nexttile(tl); hold(ax1, 'on');
h1 = plot(ax1, r11_ack.t, abs(r11_ack.ed)*100, ':', 'Color', C_ACK, 'LineWidth', 2.2);
h2 = plot(ax1, r11_cir.t, abs(r11_cir.ed)*100, '-', 'Color', C_CIR, 'LineWidth', 2.6);
h3 = plot(ax1, r11_fis.t, abs(r11_fis.ed)*100, '-', 'Color', C_FIS, 'LineWidth', 3.2);
ylabel(ax1, '|e_d(t)| [cm]', 'FontSize', 18, 'FontWeight', 'bold', 'Color', FG);
xlim(ax1, [0 t_end_max + 4.0]);
style_axes(ax1, FG, GRID_C, FONT_NAME, 16);
set(ax1, 'XTickLabel', []);

ax2 = nexttile(tl); hold(ax2, 'on');
plot(ax2, r11_ack.t, itse_ack, ':', 'Color', C_ACK, 'LineWidth', 2.2);
plot(ax2, r11_cir.t, itse_cir, '-', 'Color', C_CIR, 'LineWidth', 2.6);
plot(ax2, r11_fis.t, itse_fis, '-', 'Color', C_FIS, 'LineWidth', 3.2);
text(ax2, r11_ack.t(end)+0.5, itse_ack(end), sprintf('%.1f', itse_ack(end)), ...
    'Color', C_ACK, 'FontSize', 16, 'FontWeight', 'bold', 'VerticalAlignment', 'middle');
text(ax2, r11_cir.t(end)+0.5, itse_cir(end), sprintf('%.1f', itse_cir(end)), ...
    'Color', C_CIR, 'FontSize', 16, 'FontWeight', 'bold', 'VerticalAlignment', 'middle');
text(ax2, r11_fis.t(end)+0.5, itse_fis(end), sprintf('%.1f', itse_fis(end)), ...
    'Color', C_FIS, 'FontSize', 16, 'FontWeight', 'bold', 'VerticalAlignment', 'middle');
xlabel(ax2, 'Tiempo t [s]', 'FontSize', 18, 'FontWeight', 'bold', 'Color', FG);
ylabel(ax2, 'ITSE acumulada [m^2s^2]', 'FontSize', 18, 'FontWeight', 'bold', 'Color', FG);
xlim(ax2, [0 t_end_max + 4.0]);
style_axes(ax2, FG, GRID_C, FONT_NAME, 16);

lg = legend(ax1, [h1 h2 h3], {'Doble Ackermann', 'Geométrico CIR', 'Triple FIS Sugeno'}, ...
    'Orientation', 'horizontal', 'FontSize', 15, 'Box', 'off', 'TextColor', FG);
lg.Layout.Tile = 'north';

export_transparent_png(fig, fullfile(out_dir, 'slide08_etapa2_error_itse.png'), 300);
close(fig);

%% 6. Mapa topografico complementario 3D + 2D (anexoA4)
fprintf('[6/10] anexoA4_mapa_topografico_respaldo.png (3D + 2D con colores igualados)...\n');
xg = linspace(min(ruta11.path(1,:))-0.85, max(ruta11.path(1,:))+0.85, 68);
yg = linspace(min(ruta11.path(2,:))-0.85, max(ruta11.path(2,:))+0.85, 68);
[XX, YY] = meshgrid(xg, yg);
ZZ = eval_terrain_grid(ent11.terrain, XX, YY);
fprintf('   Rango elevacion terreno 3D (seed=11): [%.3f, %.3f] m\n', min(ZZ(:)), max(ZZ(:)));

z_min  = min(ZZ(:));
z_max  = max(ZZ(:));
z_span = max(z_max - z_min, 0.05);
z_lift = 0.026 * z_span;

% Paleta topografica clara y luminosa (sin verde, armoniza con #FAF8F5)
stops_z = [0.00, 0.28, 0.52, 0.74, 0.90, 1.00];
stops_c = [ ...
    0.42 0.50 0.62;  % depresion profunda (azul pizarra suave)
    0.66 0.72 0.78;  % valle claro
    0.93 0.90 0.84;  % cota media z = 0 (arena caliza clara)
    0.88 0.73 0.52;  % ladera alta (ocre claro)
    0.78 0.52 0.32;  % cresta (terracota)
    0.62 0.36 0.22]; % cima (siena calido)
topo_cmap = interp1(stops_z, stops_c, linspace(0, 1, 256));

z_ref = eval_terrain_grid(ent11.terrain, ruta11.path(1,:), ruta11.path(2,:));
z_ack = eval_terrain_grid(ent11.terrain, r11_ack.x, r11_ack.y);
z_cir = eval_terrain_grid(ent11.terrain, r11_cir.x, r11_cir.y);
z_fis = eval_terrain_grid(ent11.terrain, r11_fis.x, r11_fis.y);

HALO_COL = [0.985 0.985 0.980];
Z_EXAG   = 0.27;

fig = figure('Visible', 'off', 'Color', 'w', 'Position', [60 60 1560 760]);
tl = tiledlayout(1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

% --- Subpanel (a): Vista 3D Isometrica ---
ax3 = nexttile(tl); hold(ax3, 'on');
surf(ax3, XX, YY, ZZ, 'FaceColor', 'interp', ...
    'EdgeColor', [0.18 0.17 0.16], 'EdgeAlpha', 0.20, 'LineWidth', 0.45, ...
    'HandleVisibility', 'off');
colormap(ax3, topo_cmap);
clim(ax3, [z_min, z_max]);
light(ax3, 'Style', 'infinite', 'Position', [-0.4 0.5 3.0]);
lighting(ax3, 'gouraud');
material(ax3, [0.78 0.30 0.0]);

plot3(ax3, ruta11.path(1,:), ruta11.path(2,:), z_ref + 0.70*z_lift, '-', ...
    'Color', HALO_COL, 'LineWidth', 4.0, 'HandleVisibility', 'off');
h_ref = plot3(ax3, ruta11.path(1,:), ruta11.path(2,:), z_ref + 1.00*z_lift, '--', ...
    'Color', [0.18 0.20 0.24], 'LineWidth', 2.0);
h_ack = plot3_with_halo(ax3, r11_ack.x, r11_ack.y, z_ack + 1.15*z_lift, ':', C_ACK, 2.6, HALO_COL, 0.25*z_lift);
h_cir = plot3_with_halo(ax3, r11_cir.x, r11_cir.y, z_cir + 1.25*z_lift, '-', C_CIR, 2.8, HALO_COL, 0.25*z_lift);
h_fis = plot3_with_halo(ax3, r11_fis.x, r11_fis.y, z_fis + 1.40*z_lift, '-', C_FIS, 3.4, HALO_COL, 0.25*z_lift);

plot3(ax3, ruta11.path(1,1), ruta11.path(2,1), z_ref(1) + 1.5*z_lift, 'o', ...
    'MarkerSize', 9, 'MarkerFaceColor', FG, 'MarkerEdgeColor', 'w', 'LineWidth', 1.5, 'HandleVisibility', 'off');
plot3(ax3, ruta11.path(1,end), ruta11.path(2,end), z_ref(end) + 1.5*z_lift, 's', ...
    'MarkerSize', 10, 'MarkerFaceColor', C_FIS, 'MarkerEdgeColor', 'w', 'LineWidth', 1.5, 'HandleVisibility', 'off');
text(ax3, ruta11.path(1,1), ruta11.path(2,1), z_ref(1) + 4.4*z_lift, 'Inicio', ...
    'FontSize', 14, 'FontWeight', 'bold', 'Color', FG, 'HorizontalAlignment', 'center', ...
    'BackgroundColor', HALO_COL, 'EdgeColor', [0.75 0.75 0.75], 'Margin', 2);
text(ax3, ruta11.path(1,end), ruta11.path(2,end), z_ref(end) + 4.4*z_lift, 'Meta', ...
    'FontSize', 14, 'FontWeight', 'bold', 'Color', FG, 'HorizontalAlignment', 'center', ...
    'BackgroundColor', HALO_COL, 'EdgeColor', [0.75 0.75 0.75], 'Margin', 2);

xlim(ax3, [xg(1) xg(end)]); ylim(ax3, [yg(1) yg(end)]);
zlim(ax3, [z_min - 0.08*z_span, z_max + 0.22*z_span]);
pbaspect(ax3, [1, (yg(end)-yg(1))/(xg(end)-xg(1)), Z_EXAG]);
view(ax3, [-34, 44]);
xlabel(ax3, 'X [m]', 'FontSize', 16, 'FontWeight', 'bold', 'Color', FG);
ylabel(ax3, 'Y [m]', 'FontSize', 16, 'FontWeight', 'bold', 'Color', FG);
zlabel(ax3, 'Elevación z [m]', 'FontSize', 16, 'FontWeight', 'bold', 'Color', FG);
title(ax3, '(a) Vista 3D isométrica del relieve', 'FontSize', 16, 'FontWeight', 'bold', 'Color', FG);
style_axes(ax3, FG, GRID_C, FONT_NAME, 14);
set(ax3, 'Box', 'on', 'LineWidth', 1.0);

% --- Subpanel (b): Vista 2D Superior (Planta completa) ---
ax2d = nexttile(tl); hold(ax2d, 'on');
contourf(ax2d, XX, YY, ZZ, 16, 'LineColor', [0.35 0.32 0.28], 'LineWidth', 0.60, 'HandleVisibility', 'off');
colormap(ax2d, topo_cmap);
clim(ax2d, [z_min, z_max]);

plot(ax2d, ruta11.path(1,:), ruta11.path(2,:), '-',  'Color', HALO_COL, 'LineWidth', 4.0, 'HandleVisibility', 'off');
plot(ax2d, ruta11.path(1,:), ruta11.path(2,:), '--', 'Color', [0.18 0.20 0.24], 'LineWidth', 2.0, 'HandleVisibility', 'off');
plot_with_halo2d(ax2d, r11_ack.x, r11_ack.y, ':', C_ACK, 2.6, HALO_COL);
plot_with_halo2d(ax2d, r11_cir.x, r11_cir.y, '-', C_CIR, 2.8, HALO_COL);
plot_with_halo2d(ax2d, r11_fis.x, r11_fis.y, '-', C_FIS, 3.4, HALO_COL);

plot(ax2d, ruta11.path(1,1), ruta11.path(2,1), 'o', 'MarkerSize', 9, 'MarkerFaceColor', FG, 'MarkerEdgeColor', 'w', 'LineWidth', 1.5, 'HandleVisibility', 'off');
plot(ax2d, ruta11.path(1,end), ruta11.path(2,end), 's', 'MarkerSize', 10, 'MarkerFaceColor', C_FIS, 'MarkerEdgeColor', 'w', 'LineWidth', 1.5, 'HandleVisibility', 'off');
text(ax2d, ruta11.path(1,1), ruta11.path(2,1)-0.34, 'Inicio', 'FontSize', 14, 'FontWeight', 'bold', 'Color', FG, ...
    'HorizontalAlignment', 'center', 'BackgroundColor', HALO_COL, 'Margin', 2);
text(ax2d, ruta11.path(1,end)+0.25, ruta11.path(2,end)-0.04, 'Meta', 'FontSize', 14, 'FontWeight', 'bold', 'Color', FG, ...
    'HorizontalAlignment', 'left', 'BackgroundColor', HALO_COL, 'Margin', 2);

axis(ax2d, 'equal'); xlim(ax2d, [xg(1) xg(end)]); ylim(ax2d, [yg(1) yg(end)]);
xlabel(ax2d, 'X [m]', 'FontSize', 16, 'FontWeight', 'bold', 'Color', FG);
ylabel(ax2d, 'Y [m]', 'FontSize', 16, 'FontWeight', 'bold', 'Color', FG);
title(ax2d, '(b) Vista superior 2D (planta)', 'FontSize', 16, 'FontWeight', 'bold', 'Color', FG);
style_axes(ax2d, FG, GRID_C, FONT_NAME, 14);
grid(ax2d, 'off');

cb = colorbar(ax2d);
cb.Layout.Tile = 'east';
cb.Label.String = 'Elevación z [m]';
cb.Label.FontSize = 15; cb.Label.FontWeight = 'bold'; cb.Color = FG; cb.FontSize = 13;

lg_map = legend(ax3, [h_ref h_ack h_cir h_fis], ...
    {'Referencia', 'Doble Ackermann', 'Geométrico CIR', 'Triple FIS Sugeno'}, ...
    'Orientation', 'horizontal', 'FontSize', 15, 'Box', 'off', 'TextColor', FG);
lg_map.Layout.Tile = 'north';

export_transparent_png(fig, fullfile(out_dir, 'anexoA4_mapa_topografico_respaldo.png'), 300);
close(fig);

%% 7. slide07_etapa2_animacion_3d.mp4 (jerarquia visual: heroe 3D + planta + franja de ruedas)
fprintf('[7/10] slide07_etapa2_animacion_3d.mp4 (layout jerarquico y colas con fade)...\n');
mp4_path = fullfile(out_dir, 'slide07_etapa2_animacion_3d.mp4');
avi_path = fullfile(out_dir, 'slide07_etapa2_animacion_3d.avi');
use_mp4 = true;
try
    vw = VideoWriter(mp4_path, 'MPEG-4');
catch
    use_mp4 = false;
    warning('Perfil MPEG-4 no disponible en este SO; exportando como Motion JPEG AVI.');
    vw = VideoWriter(avi_path, 'Motion JPEG AVI');
end
vw.FrameRate = 25;
vw.Quality = 95;
open(vw);

% ---- Parametros de direccion visual ----
T_TAIL  = 3.0;          % [s] largo de la cola en el 3D
N_SEG   = 6;            % segmentos de la cola (fade suave)
EV_FRAC = 0.60;         % umbral de evento: fraccion de P_wheel_max

t_max_anim = max([r11_ack.t(end), r11_cir.t(end), r11_fis.t(end)]);
n_anim_frames = 500; % 20 s a 25 fps
t_frames = linspace(0, t_max_anim, n_anim_frames);

% Geometria del rover para el panel de detalle de 6 ruedas
p_rv = struct('Lf', 0.35, 'Lr', 0.35, 'Wc', 0.25, 'Wm', 0.29, 'w_len', 0.14, 'w_wid', 0.08);
if isfield(cfg2, 'planta') && isfield(cfg2.planta, 'p')
    pf = cfg2.planta.p;
    for fn = {'Lf', 'Lr', 'Wc', 'Wm', 'w_len', 'w_wid'}
        if isfield(pf, fn{1}), p_rv.(fn{1}) = pf.(fn{1}); end
    end
end
wheel_pos_local = [ p_rv.Lf,  p_rv.Lf,    0,      0, -p_rv.Lr, -p_rv.Lr; ...
                    p_rv.Wc, -p_rv.Wc, p_rv.Wm, -p_rv.Wm,  p_rv.Wc, -p_rv.Wc ];

fig_v = figure('Visible', 'off', 'Color', BG_VID, 'Position', [40 40 1680 940]);

% --- Leyenda global unica (arriba) ---
ax_leg = axes(fig_v, 'Position', [0.02 0.948 0.96 0.045]); hold(ax_leg, 'on');
xlim(ax_leg, [0 1]); ylim(ax_leg, [0 1]);
lg_ref = plot(ax_leg, NaN, NaN, '--', 'Color', [0.18 0.20 0.24], 'LineWidth', 2.0);
lg_ack = plot(ax_leg, NaN, NaN, ':',  'Color', C_ACK, 'LineWidth', 2.8);
lg_cir = plot(ax_leg, NaN, NaN, '-',  'Color', C_CIR, 'LineWidth', 2.8);
lg_fis = plot(ax_leg, NaN, NaN, '-',  'Color', C_FIS, 'LineWidth', 3.4);
axis(ax_leg, 'off');
lg_glob = legend(ax_leg, [lg_ref lg_ack lg_cir lg_fis], ...
    {'Referencia', 'Doble Ackermann', 'Geométrico CIR', 'Triple FIS Sugeno'}, ...
    'Orientation', 'horizontal', 'FontSize', 14, 'Box', 'off', 'TextColor', FG);
lg_glob.Units = 'normalized';
pl = lg_glob.Position;
lg_glob.Position = [0.5 - pl(3)/2, 0.953, pl(3), pl(4)];

% --- PANEL HEROE (izquierda): 3D con colores claros, orbita y colas con fade ---
pos_v3 = [0.02 0.265 0.60 0.635];
ax_v3 = axes(fig_v, 'Position', pos_v3); hold(ax_v3, 'on');
surf(ax_v3, XX, YY, ZZ, 'FaceColor', 'interp', ...
    'EdgeColor', [0.18 0.17 0.16], 'EdgeAlpha', 0.20, 'LineWidth', 0.45, ...
    'HandleVisibility', 'off');
colormap(ax_v3, topo_cmap);
clim(ax_v3, [z_min, z_max]);
light(ax_v3, 'Style', 'infinite', 'Position', [-0.4 0.5 3.0]);
lighting(ax_v3, 'gouraud');
material(ax_v3, [0.78 0.30 0.0]);

plot3(ax_v3, ruta11.path(1,:), ruta11.path(2,:), z_ref + 0.70*z_lift, '-', ...
    'Color', HALO_COL, 'LineWidth', 4.0, 'HandleVisibility', 'off');
plot3(ax_v3, ruta11.path(1,:), ruta11.path(2,:), z_ref + 1.00*z_lift, '--', ...
    'Color', [0.18 0.20 0.24], 'LineWidth', 2.0, 'HandleVisibility', 'off');
plot3(ax_v3, ruta11.path(1,1), ruta11.path(2,1), z_ref(1) + 1.5*z_lift, 'o', ...
    'MarkerSize', 9, 'MarkerFaceColor', FG, 'MarkerEdgeColor', 'w', 'LineWidth', 1.5, 'HandleVisibility', 'off');
plot3(ax_v3, ruta11.path(1,end), ruta11.path(2,end), z_ref(end) + 1.5*z_lift, 's', ...
    'MarkerSize', 10, 'MarkerFaceColor', C_FIS, 'MarkerEdgeColor', 'w', 'LineWidth', 1.5, 'HandleVisibility', 'off');
text(ax_v3, ruta11.path(1,1), ruta11.path(2,1), z_ref(1) + 4.4*z_lift, 'Inicio', ...
    'FontSize', 14, 'FontWeight', 'bold', 'Color', FG, 'HorizontalAlignment', 'center', ...
    'BackgroundColor', HALO_COL, 'EdgeColor', [0.75 0.75 0.75], 'Margin', 2);
text(ax_v3, ruta11.path(1,end), ruta11.path(2,end), z_ref(end) + 4.4*z_lift, 'Meta', ...
    'FontSize', 14, 'FontWeight', 'bold', 'Color', FG, 'HorizontalAlignment', 'center', ...
    'BackgroundColor', HALO_COL, 'EdgeColor', [0.75 0.75 0.75], 'Margin', 2);

% Colas con desvanecimiento (en vez de trayectoria acumulada completa)
tl3_ack = create_tail3d(ax_v3, C_ACK, ':', 2.8, N_SEG, HALO_COL);
tl3_cir = create_tail3d(ax_v3, C_CIR, '-', 3.0, N_SEG, HALO_COL);
tl3_fis = create_tail3d(ax_v3, C_FIS, '-', 3.6, N_SEG, HALO_COL);

rv3_ack = create_rover_3d(ax_v3, C_ACK);
rv3_cir = create_rover_3d(ax_v3, C_CIR);
rv3_fis = create_rover_3d(ax_v3, C_FIS);

xlim(ax_v3, [xg(1) xg(end)]); ylim(ax_v3, [yg(1) yg(end)]);
zlim(ax_v3, [z_min - 0.08*z_span, z_max + 0.22*z_span]);
pbaspect(ax_v3, [1, (yg(end)-yg(1))/(xg(end)-xg(1)), Z_EXAG]);
view(ax_v3, [-46, 44]);
title(ax_v3, 'Vista 3D isométrica', 'FontSize', 15, 'FontWeight', 'bold', 'Color', FG);
style_axes(ax_v3, FG, GRID_C, FONT_NAME, 12);
set(ax_v3, 'Box', 'on', 'LineWidth', 1.0, 'GridAlpha', 0.22, ...
    'XTickLabel', [], 'YTickLabel', [], 'ZTickLabel', []);
set(ax_v3, 'Position', pos_v3);

% --- PANEL DE CONTEXTO (derecha arriba): planta 2D con trayectoria completa ---
pos_v2 = [0.655 0.30 0.295 0.62];
ax_v2 = axes(fig_v, 'Position', pos_v2); hold(ax_v2, 'on');
contourf(ax_v2, XX, YY, ZZ, 14, 'LineColor', [0.35 0.32 0.28], 'LineWidth', 0.60, 'HandleVisibility', 'off');
colormap(ax_v2, topo_cmap);
clim(ax_v2, [z_min, z_max]);

plot(ax_v2, ruta11.path(1,:), ruta11.path(2,:), '-',  'Color', HALO_COL, 'LineWidth', 3.6, 'HandleVisibility', 'off');
plot(ax_v2, ruta11.path(1,:), ruta11.path(2,:), '--', 'Color', [0.18 0.20 0.24], 'LineWidth', 1.8, 'HandleVisibility', 'off');
plot(ax_v2, ruta11.path(1,1), ruta11.path(2,1), 'o', 'MarkerSize', 8, 'MarkerFaceColor', FG, 'MarkerEdgeColor', 'w', 'HandleVisibility', 'off');
plot(ax_v2, ruta11.path(1,end), ruta11.path(2,end), 's', 'MarkerSize', 9, 'MarkerFaceColor', C_FIS, 'MarkerEdgeColor', 'w', 'HandleVisibility', 'off');

hl2_ack = plot(ax_v2, NaN, NaN, '-', 'Color', HALO_COL, 'LineWidth', 4.4, 'HandleVisibility', 'off');
hl2_cir = plot(ax_v2, NaN, NaN, '-', 'Color', HALO_COL, 'LineWidth', 4.6, 'HandleVisibility', 'off');
hl2_fis = plot(ax_v2, NaN, NaN, '-', 'Color', HALO_COL, 'LineWidth', 5.0, 'HandleVisibility', 'off');

tr2_ack = plot(ax_v2, NaN, NaN, ':', 'Color', C_ACK, 'LineWidth', 2.4, 'HandleVisibility', 'off');
tr2_cir = plot(ax_v2, NaN, NaN, '-', 'Color', C_CIR, 'LineWidth', 2.6, 'HandleVisibility', 'off');
tr2_fis = plot(ax_v2, NaN, NaN, '-', 'Color', C_FIS, 'LineWidth', 3.0, 'HandleVisibility', 'off');

mk2_ack = plot(ax_v2, NaN, NaN, 'o', 'MarkerSize', 9,  'MarkerFaceColor', C_ACK, 'MarkerEdgeColor', 'w', 'LineWidth', 1.4, 'HandleVisibility', 'off');
mk2_cir = plot(ax_v2, NaN, NaN, 'o', 'MarkerSize', 9,  'MarkerFaceColor', C_CIR, 'MarkerEdgeColor', 'w', 'LineWidth', 1.4, 'HandleVisibility', 'off');
mk2_fis = plot(ax_v2, NaN, NaN, 'o', 'MarkerSize', 10, 'MarkerFaceColor', C_FIS, 'MarkerEdgeColor', 'w', 'LineWidth', 1.5, 'HandleVisibility', 'off');

axis(ax_v2, 'equal'); xlim(ax_v2, [xg(1) xg(end)]); ylim(ax_v2, [yg(1) yg(end)]);
xlabel(ax_v2, 'X [m]', 'FontSize', 12, 'Color', FG);
ylabel(ax_v2, 'Y [m]', 'FontSize', 12, 'Color', FG);
title(ax_v2, 'Planta (trayectoria completa)', 'FontSize', 13, 'FontWeight', 'normal', 'Color', [0.35 0.35 0.35]);
style_axes(ax_v2, FG, GRID_C, FONT_NAME, 11);
grid(ax_v2, 'off');

txt_t = text(ax_v2, xg(end)-0.15, yg(1)+0.25, 't = 0.0 s', 'FontSize', 15, 'FontWeight', 'bold', 'Color', FG, ...
    'HorizontalAlignment', 'right', 'BackgroundColor', HALO_COL, 'EdgeColor', [0.70 0.67 0.62], 'Margin', 4);

% Colorbar de elevacion delgada (compartida por 3D y planta)
cb_v2 = colorbar(ax_v2, 'Position', [0.962 0.30 0.010 0.62]);
cb_v2.Label.String = 'Elevación z [m]';
cb_v2.Label.FontSize = 11; cb_v2.Color = FG; cb_v2.FontSize = 10;
set(ax_v2, 'Position', pos_v2);

% --- PANEL DE INSTRUMENTOS (franja inferior): 6 ruedas, servos y esfuerzo ---
wheel_cmap = interp1([0 0.45 1], [0.20 0.38 0.58; 0.95 0.62 0.14; 0.85 0.12 0.12], linspace(0, 1, 256));
P_wheel_max = max([1.0, prctile([r11_ack.P_wheel_fight(:); r11_cir.P_wheel_fight(:); r11_fis.P_wheel_fight(:)], 97)]);

sub_titles = {'Doble Ackermann', 'Geométrico CIR', 'Triple FIS Sugeno'};
sub_cols   = {C_ACK, C_CIR, C_FIS};
bx_x = [0.03 0.335 0.64]; bx_y = 0.03; bx_w = 0.295; bx_h = 0.22;
ax_wh  = gobjects(3, 1);
txt_P  = gobjects(3, 1);
wh_handles = cell(3, 1);
for m = 1:3
    ax_wh(m) = axes(fig_v, 'Position', [bx_x(m) bx_y bx_w bx_h]); hold(ax_wh(m), 'on');
    axis(ax_wh(m), 'equal');
    xlim(ax_wh(m), [-1.34 1.34]); ylim(ax_wh(m), [-0.56 0.56]);
    set(ax_wh(m), 'Color', [0.95 0.94 0.91], 'XTick', [], 'YTick', [], ...
        'XColor', sub_cols{m}, 'YColor', sub_cols{m}, 'Box', 'on', 'LineWidth', 2.0);
    wh_handles{m} = init_rover_detail_2d(ax_wh(m), p_rv, sub_cols{m});
    text(ax_wh(m), -1.30, 0.52, sub_titles{m}, 'Color', sub_cols{m}, 'FontSize', 12, ...
        'FontWeight', 'bold', 'HorizontalAlignment', 'left', 'VerticalAlignment', 'top');
    txt_P(m) = text(ax_wh(m), 1.30, 0.52, 'P_{conf} = 0.0 W', 'Color', sub_cols{m}, 'FontSize', 12, ...
        'FontWeight', 'bold', 'HorizontalAlignment', 'right', 'VerticalAlignment', 'top');
end
colormap(ax_wh(3), wheel_cmap);
clim(ax_wh(3), [0, P_wheel_max]);
cb_w = colorbar(ax_wh(3), 'Position', [0.962 bx_y 0.010 bx_h]);
cb_w.Label.String = 'P_{rueda} [W]';
cb_w.Label.FontSize = 11; cb_w.Color = FG; cb_w.FontSize = 10;
set(ax_wh(3), 'Position', [bx_x(3) bx_y bx_w bx_h]);

% Bucle de renderizado de frames (sin atenuacion por fases)
for k = 1:n_anim_frames
    tk  = t_frames(k);
    f   = (k - 1) / max(n_anim_frames - 1, 1);
    ia  = find(r11_ack.t <= tk, 1, 'last'); if isempty(ia), ia = 1; end
    ic  = find(r11_cir.t <= tk, 1, 'last'); if isempty(ic), ic = 1; end
    if_ = find(r11_fis.t <= tk, 1, 'last'); if isempty(if_), if_ = 1; end

    % Orbita suave continua en 3D durante todo el recorrido (-46 deg -> -10 deg)
    u_ease = 0.5 * (1 - cos(pi * f));
    view(ax_v3, [-46 + 36*u_ease, 44 - 5*u_ease]);

    % 3D: colas con fade + rovers
    update_tail3d(tl3_ack, r11_ack,  z_ack, 1.15*z_lift, 0.90*z_lift, tk, T_TAIL);
    update_tail3d(tl3_cir, r11_cir,  z_cir, 1.25*z_lift, 1.00*z_lift, tk, T_TAIL);
    update_tail3d(tl3_fis, r11_fis,  z_fis, 1.40*z_lift, 1.15*z_lift, tk, T_TAIL);

    update_rover_3d(rv3_ack, r11_ack.x(ia),  r11_ack.y(ia),  z_ack(ia),  r11_ack.th(ia),  z_span);
    update_rover_3d(rv3_cir, r11_cir.x(ic),  r11_cir.y(ic),  z_cir(ic),  r11_cir.th(ic),  z_span);
    update_rover_3d(rv3_fis, r11_fis.x(if_), r11_fis.y(if_), z_fis(if_), r11_fis.th(if_), z_span);

    % Planta 2D: trayectoria completa acumulada
    set(hl2_ack, 'XData', r11_ack.x(1:ia),  'YData', r11_ack.y(1:ia));
    set(hl2_cir, 'XData', r11_cir.x(1:ic),  'YData', r11_cir.y(1:ic));
    set(hl2_fis, 'XData', r11_fis.x(1:if_), 'YData', r11_fis.y(1:if_));

    set(tr2_ack, 'XData', r11_ack.x(1:ia),  'YData', r11_ack.y(1:ia));
    set(tr2_cir, 'XData', r11_cir.x(1:ic),  'YData', r11_cir.y(1:ic));
    set(tr2_fis, 'XData', r11_fis.x(1:if_), 'YData', r11_fis.y(1:if_));

    set(mk2_ack, 'XData', r11_ack.x(ia),  'YData', r11_ack.y(ia));
    set(mk2_cir, 'XData', r11_cir.x(ic),  'YData', r11_cir.y(ic));
    set(mk2_fis, 'XData', r11_fis.x(if_), 'YData', r11_fis.y(if_));

    % Ruedas / esfuerzo
    update_rover_detail_2d(wh_handles{1}, wheel_pos_local, r11_ack.th(ia),  r11_ack.delta(:,ia),  r11_ack.P_wheel_fight(:,ia),  wheel_cmap, P_wheel_max);
    update_rover_detail_2d(wh_handles{2}, wheel_pos_local, r11_cir.th(ic),  r11_cir.delta(:,ic),  r11_cir.P_wheel_fight(:,ic),  wheel_cmap, P_wheel_max);
    update_rover_detail_2d(wh_handles{3}, wheel_pos_local, r11_fis.th(if_), r11_fis.delta(:,if_), r11_fis.P_wheel_fight(:,if_), wheel_cmap, P_wheel_max);

    set(txt_P(1), 'String', sprintf('P_{conf} = %.1f W', r11_ack.P_conf(ia)));
    set(txt_P(2), 'String', sprintf('P_{conf} = %.1f W', r11_cir.P_conf(ic)));
    set(txt_P(3), 'String', sprintf('P_{conf} = %.1f W', r11_fis.P_conf(if_)));

    % Marcador sutil de evento en borde del recuadro ante pico de esfuerzo
    P_now = [max(r11_ack.P_wheel_fight(:, ia)), max(r11_cir.P_wheel_fight(:, ic)), max(r11_fis.P_wheel_fight(:, if_))];
    ev = P_now > EV_FRAC * P_wheel_max;
    for m = 1:3
        set(ax_wh(m), 'LineWidth', 2.0 + 2.2*ev(m));
    end

    set(txt_t, 'String', sprintf('t = %.1f s', tk));
    drawnow limitrate;
    writeVideo(vw, getframe(fig_v));
end

% Congelar 2 segundos al final (50 frames)
set(ax_wh, 'LineWidth', 2.0);
drawnow;
last_fr = getframe(fig_v);
for k = 1:50
    writeVideo(vw, last_fr);
end
close(vw);
close(fig_v);

if ~use_mp4
    cmd = sprintf('ffmpeg -y -i "%s" -c:v libx264 -pix_fmt yuv420p -crf 18 "%s" > /dev/null 2>&1', avi_path, mp4_path);
    if system(cmd) == 0
        delete(avi_path);
    end
end

%% 8. slide09_etapa3_pareto.png (TODAS LAS 25 RUTAS, coincidente con Tabla VI)
S3 = load(fullfile(root_dir, 'resultados', 'resultados_triple_fis_25rutas.mat'));
res = S3.res;
mask = (res.A_3d(:,1) == 1) & (res.FIS_3d(:,1) == 1) & all(res.G_pareto3d(:,1,:) == 1, 3);
idx_nom = find(abs(res.s_list - 0.45) < 1e-6, 1);
G_nom3d = res.G_pareto3d(:, :, idx_nom);

fprintf('[8/10] slide09_etapa3_pareto.png...\n');
t_ack = mean(res.A_3d(:, 2));       e_ack = 100 * mean(res.A_3d(:, 3));
t_fis = mean(res.FIS_3d(:, 2));     e_fis = 100 * mean(res.FIS_3d(:, 3));
n_p = numel(res.s_list);
t_g = zeros(1, n_p); e_g = zeros(1, n_p);
for ip = 1:n_p
    t_g(ip) = mean(res.G_pareto3d(:, 2, ip));
    e_g(ip) = 100 * mean(res.G_pareto3d(:, 3, ip));
end

fig = figure('Visible', 'off', 'Color', 'w', 'Position', [100 100 1280 700]);
ax = axes(fig); hold(ax, 'on');

plot(ax, t_g, e_g, '-o', 'Color', C_CIR, 'LineWidth', 2.6, 'MarkerSize', 10, 'MarkerFaceColor', 'w');
plot(ax, t_g(idx_nom), e_g(idx_nom), 'o', 'Color', C_CIR, 'MarkerSize', 15, 'MarkerFaceColor', C_CIR);

for ip = 1:n_p
    lbl = sprintf('%.2f m/s', res.s_list(ip));
    dy = 0.65; va = 'bottom';
    if ip == idx_nom
        dy = 0.78;
    elseif mod(ip, 2) == 0
        dy = -0.78; va = 'top';
    end
    text(ax, t_g(ip), e_g(ip) + dy, lbl, 'Color', C_CIR, 'FontSize', 14, ...
        'FontWeight', 'bold', 'HorizontalAlignment', 'center', 'VerticalAlignment', va);
end

plot(ax, t_ack, e_ack, 's', 'Color', C_ACK, 'MarkerSize', 15, 'MarkerFaceColor', C_ACK);
plot(ax, t_fis, e_fis, 'p', 'Color', C_FIS, 'MarkerSize', 20, 'MarkerFaceColor', C_FIS);

text(ax, t_ack - 0.9, e_ack, 'Doble Ackermann', 'Color', C_ACK, 'FontSize', 16, ...
    'FontWeight', 'bold', 'HorizontalAlignment', 'right', 'VerticalAlignment', 'middle');
text(ax, t_fis + 1.0, e_fis, 'Triple FIS Sugeno', 'Color', C_FIS, 'FontSize', 16, ...
    'FontWeight', 'bold', 'HorizontalAlignment', 'left', 'VerticalAlignment', 'middle');

all_t = [t_fis, t_g, t_ack];
all_e = [e_fis, e_g, e_ack];
dt_span = max(all_t) - min(all_t);
de_span = max(all_e) - min(all_e);

xlim(ax, [min(all_t) - 0.09 * dt_span, max(all_t) + 0.09 * dt_span]);
ylim(ax, [min(all_e) - 0.14 * de_span, max(all_e) + 0.14 * de_span]);

xlabel(ax, 'Tiempo medio de recorrido [s]  (n = 25 rutas)', 'FontSize', 18, 'FontWeight', 'bold', 'Color', FG);
ylabel(ax, 'RMS e_d medio [cm]', 'FontSize', 18, 'FontWeight', 'bold', 'Color', FG);
style_axes(ax, FG, GRID_C, FONT_NAME, 16);

export_transparent_png(fig, fullfile(out_dir, 'slide09_etapa3_pareto.png'), 300);
close(fig);

%% 9. slide10_plano_vs_3d_degradacion.png
fprintf('[9/10] slide10_plano_vs_3d_degradacion.png...\n');
d_cir = 100 * (G_nom3d(:, 3) - res.G_flat(:, 3));
d_fis = 100 * (res.FIS_3d(:, 3) - res.FIS_flat(:, 3));
[~, ci_cir] = estadisticos.degradacion_rms(d_cir, 'geometrico');
[~, ci_fis] = estadisticos.degradacion_rms(d_fis, 'fuzzy_fis');

red_mean = 100 * (mean(d_cir) - mean(d_fis)) / mean(d_cir);
red_ci   = 100 * ((ci_cir(2)-ci_cir(1)) - (ci_fis(2)-ci_fis(1))) / (ci_cir(2)-ci_cir(1));

fig = figure('Visible', 'off', 'Color', 'w', 'Position', [100 100 1280 720]);
ax = axes(fig); hold(ax, 'on');
yline(ax, 0, '--', 'Color', C_REF, 'LineWidth', 1.5);

rng(42);
scatter(ax, 1 + 0.08*(rand(size(d_cir))-0.5), d_cir, 50, C_CIR, 'filled', 'MarkerFaceAlpha', 0.28);
scatter(ax, 2 + 0.08*(rand(size(d_fis))-0.5), d_fis, 50, C_FIS, 'filled', 'MarkerFaceAlpha', 0.28);

errorbar(ax, 1, mean(d_cir), mean(d_cir)-ci_cir(1), ci_cir(2)-mean(d_cir), 'o', ...
    'Color', C_CIR, 'LineWidth', 3.4, 'MarkerSize', 14, 'MarkerFaceColor', C_CIR, 'CapSize', 15);
errorbar(ax, 2, mean(d_fis), mean(d_fis)-ci_fis(1), ci_fis(2)-mean(d_fis), 'o', ...
    'Color', C_FIS, 'LineWidth', 3.4, 'MarkerSize', 14, 'MarkerFaceColor', C_FIS, 'CapSize', 15);

text(ax, 1.12, mean(d_cir), sprintf('+%.2f cm\nIC 95%% [%.2f, %.2f]', mean(d_cir), ci_cir(1), ci_cir(2)), ...
    'Color', C_CIR, 'FontSize', 15, 'FontWeight', 'bold', 'VerticalAlignment', 'middle');
text(ax, 2.12, mean(d_fis), sprintf('+%.2f cm\nIC 95%% [%.2f, %.2f]', mean(d_fis), ci_fis(1), ci_fis(2)), ...
    'Color', C_FIS, 'FontSize', 15, 'FontWeight', 'bold', 'VerticalAlignment', 'middle');

y_max_pts = max([max(d_cir), max(d_fis), ci_cir(2)]);
y_min_pts = min([min(d_cir), min(d_fis), -2.5]);
y_banner  = y_max_pts + 1.3;
ylim(ax, [y_min_pts - 0.8, y_banner + 1.1]);
xlim(ax, [0.45 2.75]);

text(ax, 1.55, y_banner, sprintf('-%.1f%% degradación media  |  -%.0f%% amplitud de IC', red_mean, red_ci), ...
    'Color', C_FIS, 'FontSize', 16, 'FontWeight', 'bold', 'HorizontalAlignment', 'center', ...
    'BackgroundColor', 'none', 'EdgeColor', C_FIS, 'LineWidth', 1.6, 'Margin', 8);

xticks(ax, [1 2]);
xticklabels(ax, {'Geométrico CIR (0.45)', 'Triple FIS Sugeno'});
ylabel(ax, '\DeltaRMS = RMS_{3D} - RMS_{Plano} [cm]', 'FontSize', 18, 'FontWeight', 'bold', 'Color', FG);
style_axes(ax, FG, GRID_C, FONT_NAME, 16);

export_transparent_png(fig, fullfile(out_dir, 'slide10_plano_vs_3d_degradacion.png'), 300);
close(fig);

%% 10. anexoA1_membresias_all.png (3x3 completo) y anexoA3_esfuerzos_mecanicos.png
fprintf('[10/10] anexoA1_membresias_all.png y anexoA3_esfuerzos_mecanicos.png...\n');
fis1 = readfis(fullfile(root_dir, 'resultados', 'fis', 'fis1_steering.fis'));
fis2 = readfis(fullfile(root_dir, 'resultados', 'fis', 'fis2_regularization.fis'));

fis_list = {fis1, fis2, fis3};
titles_mf = { ...
    'FIS-1: Error de rumbo |e_\theta|', 'FIS-1: Error lateral |e_{lat}|', 'FIS-1: SlipIndex'; ...
    'FIS-2: Salto del CIR |\Delta\eta|', 'FIS-2: Desfase servo e_{servo}', 'FIS-2: Urgency'; ...
    'FIS-3: Curvatura |\eta_{peak}|', 'FIS-3: Estrés \mu_{stress}', 'FIS-3: SlipIndex'};

fig = figure('Visible', 'off', 'Color', 'w', 'Position', [80 60 1440 920]);
tl = tiledlayout(3, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
mf_cols = {C_CIR, C_FIS, C_ACK};
for r = 1:3
    fcur = fis_list{r};
    for c = 1:min(3, numel(fcur.Inputs))
        axm = nexttile(tl); hold(axm, 'on');
        in_v = fcur.Inputs(c);
        xm = linspace(in_v.Range(1), in_v.Range(2), 200);
        for m = 1:numel(in_v.MembershipFunctions)
            mf = in_v.MembershipFunctions(m);
            try
                ym = evalmf(mf, xm);
            catch
                ym = evalmf(xm, mf.Parameters, mf.Type);
            end
            plot(axm, xm, ym, 'Color', mf_cols{min(m,3)}, 'LineWidth', 2.4, 'DisplayName', mf.Name);
        end
        ylim(axm, [-0.05 1.12]);
        xlim(axm, in_v.Range);
        title(axm, titles_mf{r, c}, 'FontSize', 14, 'FontWeight', 'bold', 'Color', FG);
        if c == 1, ylabel(axm, 'Membresía \mu', 'FontSize', 14, 'FontWeight', 'bold', 'Color', FG); end
        style_axes(axm, FG, GRID_C, FONT_NAME, 13);
        legend(axm, 'Location', 'east', 'FontSize', 11, 'Box', 'off', 'TextColor', FG);
    end
end
export_transparent_png(fig, fullfile(out_dir, 'anexoA1_membresias_all.png'), 300);
close(fig);

fig = figure('Visible', 'off', 'Color', 'w', 'Position', [80 80 1420 860]);
tl = tiledlayout(2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

ax1 = nexttile(tl); hold(ax1, 'on');
ha1 = plot(ax1, r11_ack.t, r11_ack.P_conf, ':', 'Color', C_ACK, 'LineWidth', 2.0);
ha2 = plot(ax1, r11_cir.t, r11_cir.P_conf, '-', 'Color', C_CIR, 'LineWidth', 2.2);
ha3 = plot(ax1, r11_fis.t, r11_fis.P_conf, '-', 'Color', C_FIS, 'LineWidth', 2.6);
ylabel(ax1, 'P_{conf} [W]', 'FontSize', 15, 'FontWeight', 'bold', 'Color', FG);
title(ax1, '(a) Potencia de conflicto', 'FontSize', 15, 'FontWeight', 'bold', 'Color', FG);
style_axes(ax1, FG, GRID_C, FONT_NAME, 14);

ax2 = nexttile(tl); hold(ax2, 'on');
plot(ax2, r11_ack.t, cumtrapz(r11_ack.t, r11_ack.P_conf), ':', 'Color', C_ACK, 'LineWidth', 2.2);
plot(ax2, r11_cir.t, cumtrapz(r11_cir.t, r11_cir.P_conf), '-', 'Color', C_CIR, 'LineWidth', 2.4);
plot(ax2, r11_fis.t, cumtrapz(r11_fis.t, r11_fis.P_conf), '-', 'Color', C_FIS, 'LineWidth', 2.8);
ylabel(ax2, 'E_{conf} [J]', 'FontSize', 15, 'FontWeight', 'bold', 'Color', FG);
title(ax2, '(b) Energía de conflicto acumulada', 'FontSize', 15, 'FontWeight', 'bold', 'Color', FG);
style_axes(ax2, FG, GRID_C, FONT_NAME, 14);

ax3 = nexttile(tl); hold(ax3, 'on');
ew_ack = get_wheel_energy(r11_ack);
ew_cir = get_wheel_energy(r11_cir);
ew_fis = get_wheel_energy(r11_fis);
hb = bar(ax3, [ew_ack(:), ew_cir(:), ew_fis(:)]);
hb(1).FaceColor = C_ACK; hb(1).EdgeColor = 'none';
hb(2).FaceColor = C_CIR; hb(2).EdgeColor = 'none';
hb(3).FaceColor = C_FIS; hb(3).EdgeColor = 'none';
xticks(ax3, 1:6); xticklabels(ax3, {'FL', 'FR', 'ML', 'MR', 'RL', 'RR'});
ylabel(ax3, 'Energía por rueda [J]', 'FontSize', 15, 'FontWeight', 'bold', 'Color', FG);
title(ax3, '(c) Energía por rueda (FL–RR)', 'FontSize', 15, 'FontWeight', 'bold', 'Color', FG);
style_axes(ax3, FG, GRID_C, FONT_NAME, 14);

ax4 = nexttile(tl); hold(ax4, 'on');
plot(ax4, r11_ack.t, r11_ack.v, ':', 'Color', C_ACK, 'LineWidth', 2.2);
plot(ax4, r11_cir.t, r11_cir.v, '-', 'Color', C_CIR, 'LineWidth', 2.4);
plot(ax4, r11_fis.t, r11_fis.v, '-', 'Color', C_FIS, 'LineWidth', 2.8);
xlabel(ax4, 'Tiempo [s]', 'FontSize', 15, 'FontWeight', 'bold', 'Color', FG);
ylabel(ax4, 'Velocidad v [m/s]', 'FontSize', 15, 'FontWeight', 'bold', 'Color', FG);
title(ax4, '(d) Perfil de velocidad', 'FontSize', 15, 'FontWeight', 'bold', 'Color', FG);
style_axes(ax4, FG, GRID_C, FONT_NAME, 14);

lg3 = legend(ax1, [ha1 ha2 ha3], {'Doble Ackermann', 'Geométrico CIR', 'Triple FIS Sugeno'}, ...
    'Orientation', 'horizontal', 'FontSize', 15, 'Box', 'off', 'TextColor', FG);
lg3.Layout.Tile = 'north';

export_transparent_png(fig, fullfile(out_dir, 'anexoA3_esfuerzos_mecanicos.png'), 300);
close(fig);

%% 11. verificacion_datos.txt
fid = fopen(fullfile(out_dir, 'verificacion_datos.txt'), 'w');
fprintf(fid, '=== VERIFICACION DE DATOS Y RESPUESTAS DEL CODIGO ===\n\n');
fprintf(fid, '1. REPRODUCIBILIDAD ETAPA 2 (seed = 11):\n');
fprintf(fid, '   Rango Z terreno 3D: [%.4f, %.4f] m\n', min(ZZ(:)), max(ZZ(:)));
fprintf(fid, '   RMS_ed [cm]: Ack=%.3f (esp 21.945), CIR=%.3f (esp 13.567), FIS=%.3f (esp 8.039)\n', ...
    rms(r11_ack.ed)*100, rms(r11_cir.ed)*100, rms(r11_fis.ed)*100);
fprintf(fid, '   ITSE [m2s2]: Ack=%.3f (esp 37.122), CIR=%.3f (esp 8.799), FIS=%.3f (esp 2.676)\n\n', ...
    itse_ack(end), itse_cir(end), itse_fis(end));

fprintf(fid, '2. REPRODUCIBILIDAD ETAPA 3 (seed = 20260501, TODAS LAS 25 RUTAS — Tabla VI):\n');
succ_a = res.A_3d(:,1) == 1; succ_c = G_nom3d(:,1) == 1; succ_f = res.FIS_3d(:,1) == 1;
fprintf(fid, '   Exito:        Ack=%.1f%% (esp 68.0%%), CIR(0.45)=%.1f%% (esp 80.0%%), FIS=%.1f%% (esp 100.0%%)\n', ...
    100*mean(succ_a), 100*mean(succ_c), 100*mean(succ_f));
fprintf(fid, '   Tiempo [s]:   Ack=%.2f (esp 58.29), CIR(0.45)=%.2f (esp 44.68), FIS=%.2f (esp 29.86)\n', ...
    mean(res.A_3d(:,2)), mean(G_nom3d(:,2)), mean(res.FIS_3d(:,2)));
fprintf(fid, '   RMS_ed [cm]:  Ack=%.3f (esp 17.537), CIR(0.45)=%.3f (esp 11.391), FIS=%.3f (esp 7.411)\n\n', ...
    100*mean(res.A_3d(:,3)), 100*mean(G_nom3d(:,3)), 100*mean(res.FIS_3d(:,3)));

fprintf(fid, '3. TIEMPO MEDIO Y MEDIANA SOLO EN RUTAS EXITOSAS (Etapa 3):\n');
fprintf(fid, '   Doble Ackermann (n=%d): media=%.3f s, mediana=%.3f s\n', sum(succ_a), mean(res.A_3d(succ_a,2)), median(res.A_3d(succ_a,2)));
for ip = 1:numel(res.s_list)
    sc = res.G_pareto3d(:,1,ip) == 1;
    fprintf(fid, '   Geometrico CIR s=%.2f (n=%d): media=%.3f s, mediana=%.3f s\n', ...
        res.s_list(ip), sum(sc), mean(res.G_pareto3d(sc,2,ip)), median(res.G_pareto3d(sc,2,ip)));
end
fprintf(fid, '   Triple FIS (n=%d): media=%.3f s, mediana=%.3f s\n', sum(succ_f), mean(res.FIS_3d(succ_f,2)), median(res.FIS_3d(succ_f,2)));
both_cf = succ_c & succ_f;
fprintf(fid, '   Interseccion CIR(0.45) & FIS exitosos (n=%d): CIR=%.3f s, FIS=%.3f s\n', ...
    sum(both_cf), mean(G_nom3d(both_cf,2)), mean(res.FIS_3d(both_cf,2)));
fprintf(fid, '   Interseccion todos exitosos (n=%d): Ack=%.3f s, CIR(0.45)=%.3f s, FIS=%.3f s\n\n', ...
    sum(mask), mean(res.A_3d(mask,2)), mean(G_nom3d(mask,2)), mean(res.FIS_3d(mask,2)));

fprintf(fid, '4. DEGRADACION PLANO -> 3D (n=25, Bootstrap 2000):\n');
fprintf(fid, '   CIR(0.45): +%.3f cm, IC95%% [+%.3f, +%.3f]\n', mean(d_cir), ci_cir(1), ci_cir(2));
fprintf(fid, '   Triple FIS: +%.3f cm, IC95%% [+%.3f, +%.3f]\n', mean(d_fis), ci_fis(1), ci_fis(2));
fclose(fid);
fprintf('=== EXPORTACION COMPLETADA ===\n');
end

%% ========================================================================
%% FUNCIONES AUXILIARES
%% ========================================================================

function export_transparent_png(fig, filepath, dpi)
% Genera PNG con transparencia real y antialiasing exacto via renderizado dual
% (fondo blanco + fondo negro) y recorta margenes transparentes sobrantes.
set(fig, 'InvertHardcopy', 'off', 'PaperPositionMode', 'auto');
ax_all = findall(fig, 'Type', 'axes');
set(ax_all, 'Color', 'none');

tmp_w = [tempname, '_w.png'];
tmp_b = [tempname, '_b.png'];
res_flag = sprintf('-r%d', dpi);

set(fig, 'Color', [1 1 1]);
drawnow;
print(fig, tmp_w, '-dpng', res_flag);

set(fig, 'Color', [0 0 0]);
drawnow;
print(fig, tmp_b, '-dpng', res_flag);

Iw = double(imread(tmp_w)) / 255;
Ib = double(imread(tmp_b)) / 255;
delete(tmp_w); delete(tmp_b);

h = min(size(Iw, 1), size(Ib, 1));
w = min(size(Iw, 2), size(Ib, 2));
Iw = Iw(1:h, 1:w, 1:3);
Ib = Ib(1:h, 1:w, 1:3);

alpha = 1 - mean(Iw - Ib, 3);
alpha = min(max(alpha, 0), 1);

rgb = zeros(size(Ib));
valid = alpha > 1e-4;
for ch = 1:3
    plane = zeros(h, w);
    ib_c = Ib(:,:,ch);
    plane(valid) = ib_c(valid) ./ alpha(valid);
    rgb(:,:,ch) = min(max(plane, 0), 1);
end

[rr, cc] = find(alpha > 0.01);
if ~isempty(rr)
    pad = 20;
    r1 = max(1, min(rr) - pad); r2 = min(h, max(rr) + pad);
    c1 = max(1, min(cc) - pad); c2 = min(w, max(cc) + pad);
    rgb   = rgb(r1:r2, c1:c2, :);
    alpha = alpha(r1:r2, c1:c2);
end

imwrite(rgb, filepath, 'Alpha', alpha);
end

function h = plot3_with_halo(ax, x, y, z, lstyle, col, lw, halo_col, dz_halo)
plot3(ax, x, y, z - dz_halo, '-', 'Color', halo_col, 'LineWidth', lw + 2.6, 'HandleVisibility', 'off');
h = plot3(ax, x, y, z, lstyle, 'Color', col, 'LineWidth', lw);
end

function h = plot_with_halo2d(ax, x, y, lstyle, col, lw, halo_col)
plot(ax, x, y, '-', 'Color', halo_col, 'LineWidth', lw + 2.4, 'HandleVisibility', 'off');
h = plot(ax, x, y, lstyle, 'Color', col, 'LineWidth', lw);
end

function rv = create_rover_3d(ax, col)
% Prisma direccional 3D (5 vertices abajo + 5 arriba) + vastago al suelo
rv.stem = plot3(ax, [0 0], [0 0], [0 0], '-', 'Color', 'w', 'LineWidth', 2.2, 'HandleVisibility', 'off');
faces = [1 2 3 4 5; 6 7 8 9 10; 1 2 7 6 NaN; 2 3 8 7 NaN; 3 4 9 8 NaN; 4 5 10 9 NaN; 5 1 6 10 NaN];
rv.body = patch(ax, 'Vertices', zeros(10, 3), 'Faces', faces, ...
    'FaceColor', col, 'EdgeColor', 'w', 'LineWidth', 1.4, 'HandleVisibility', 'off');
end

function update_rover_3d(rv, x, y, zg, th, z_span)
h_hover = 0.055 * z_span;
h_thick = 0.065 * z_span;
z0 = zg + h_hover;
z1 = z0 + h_thick;

base_xy = [ 0.24,  0.07, -0.19, -0.19,  0.07; ...
            0.00,  0.13,  0.13, -0.13, -0.13];
R = [cos(th), -sin(th); sin(th), cos(th)];
W = R * base_xy + [x; y];

V = [W(1,:)', W(2,:)', repmat(z0, 5, 1); ...
     W(1,:)', W(2,:)', repmat(z1, 5, 1)];
set(rv.body, 'Vertices', V);
set(rv.stem, 'XData', [x x], 'YData', [y y], 'ZData', [zg, z0]);
end

function hd = init_rover_detail_2d(ax, p, accent_col)
% Inicializa chasis, rocker-bogie, flecha frontal y 6 ruedas orientables
hd.rocker_L = plot(ax, NaN, NaN, '-', 'Color', [0.35 0.35 0.38], 'LineWidth', 3.0);
hd.rocker_R = plot(ax, NaN, NaN, '-', 'Color', [0.35 0.35 0.38], 'LineWidth', 3.0);
hd.chassis_local = [ 0.26,  0.26, -0.26, -0.26; ...
                     0.16, -0.16, -0.16,  0.16];
hd.chassis = patch(ax, NaN, NaN, [0.90 0.91 0.93], 'EdgeColor', accent_col, 'LineWidth', 2.0);
hd.heading = plot(ax, NaN, NaN, '-', 'Color', accent_col, 'LineWidth', 2.4);
hd.wheel_poly = [ p.w_len/2,  p.w_len/2, -p.w_len/2, -p.w_len/2; ...
                  p.w_wid/2, -p.w_wid/2, -p.w_wid/2,  p.w_wid/2];
hd.wheels = gobjects(6, 1);
for i = 1:6
    hd.wheels(i) = patch(ax, NaN, NaN, [0.20 0.38 0.58], 'EdgeColor', [0.12 0.12 0.12], 'LineWidth', 1.2);
end
end

function update_rover_detail_2d(hd, wheel_pos_local, th, delta4, p_wheel6, w_cmap, p_max)
% Dibuja al rover rotado segun su rumbo real th, con sus 6 ruedas y esfuerzo
Rw = [cos(th), -sin(th); sin(th), cos(th)];
cw = Rw * hd.chassis_local;
set(hd.chassis, 'XData', cw(1,:), 'YData', cw(2,:));

hv = Rw * [0, 0.24; 0, 0];
set(hd.heading, 'XData', hv(1,:), 'YData', hv(2,:));

ww = Rw * wheel_pos_local;
set(hd.rocker_L, 'XData', ww(1, [1 3 5]), 'YData', ww(2, [1 3 5]));
set(hd.rocker_R, 'XData', ww(1, [2 4 6]), 'YData', ww(2, [2 4 6]));

ang6 = [delta4(1); delta4(2); 0; 0; delta4(3); delta4(4)];
n_c  = size(w_cmap, 1);
for i = 1:6
    ang_tot = th + ang6(i);
    Rwh = [cos(ang_tot), -sin(ang_tot); sin(ang_tot), cos(ang_tot)];
    wp = Rwh * hd.wheel_poly + ww(:, i);
    lvl = min(max(p_wheel6(i) / max(p_max, 1e-6), 0), 1);
    idx_c = 1 + round(lvl * (n_c - 1));
    set(hd.wheels(i), 'XData', wp(1,:), 'YData', wp(2,:), 'FaceColor', w_cmap(idx_c, :));
end
end

function tl = create_tail3d(ax, col, lstyle, lw, n_seg, halo_col)
% Cola 3D con desvanecimiento: halo blanco continuo + n_seg segmentos
% cuyo color se mezcla hacia el halo (viejo -> claro y delgado, nuevo -> pleno).
tl.halo = plot3(ax, NaN, NaN, NaN, '-', 'Color', halo_col, 'LineWidth', lw + 2.4, 'HandleVisibility', 'off');
tl.seg  = gobjects(n_seg, 1);
for s = 1:n_seg
    a = s / n_seg;
    alpha = 0.10 + 0.90 * a^1.5;
    c = halo_col + (col - halo_col) * alpha;
    w = lw * (0.45 + 0.55 * a);
    tl.seg(s) = plot3(ax, NaN, NaN, NaN, lstyle, 'Color', c, 'LineWidth', w, 'HandleVisibility', 'off');
end
end

function update_tail3d(tl, r, zr, z_off, z_off_halo, tk, T_tail)
% Actualiza la cola con los ultimos T_tail segundos de la trayectoria r.
tkr = min(tk, r.t(end));
i1  = find(r.t <= tkr, 1, 'last');           if isempty(i1), i1 = 1; end
i0  = find(r.t >= tkr - T_tail, 1, 'first'); if isempty(i0), i0 = i1; end
i0  = min(i0, i1);

set(tl.halo, 'XData', r.x(i0:i1), 'YData', r.y(i0:i1), 'ZData', zr(i0:i1) + z_off_halo);

n_seg = numel(tl.seg);
edges = round(linspace(i0, i1, n_seg + 1));
for s = 1:n_seg
    ii = edges(s):edges(s+1);
    set(tl.seg(s), 'XData', r.x(ii), 'YData', r.y(ii), 'ZData', zr(ii) + z_off);
end
end

function ZZ = eval_terrain_grid(terrain, XX, YY)
ZZ = zeros(size(XX));
try
    z_try = planta.evaluar_terreno3d(XX, YY, terrain);
    if isequal(size(z_try), size(XX)) && (max(z_try(:)) - min(z_try(:)) > 1e-6)
        ZZ = z_try; return;
    end
catch
end
try
    z_try = planta.evaluar_terreno3d(terrain, XX, YY);
    if isequal(size(z_try), size(XX)) && (max(z_try(:)) - min(z_try(:)) > 1e-6)
        ZZ = z_try; return;
    end
catch
end
try
    z1 = planta.evaluar_terreno3d(XX(1), YY(1), terrain);
    z2 = planta.evaluar_terreno3d(XX(round(end/2)), YY(round(end/2)), terrain);
    if isscalar(z1) && isscalar(z2) && (abs(z1) > 1e-9 || abs(z2) > 1e-9)
        for i = 1:numel(XX)
            ZZ(i) = planta.evaluar_terreno3d(XX(i), YY(i), terrain);
        end
        if max(ZZ(:)) - min(ZZ(:)) > 1e-6, return; end
    end
catch
end
try
    for i = 1:numel(XX)
        ZZ(i) = planta.evaluar_terreno3d(terrain, XX(i), YY(i));
    end
    if max(ZZ(:)) - min(ZZ(:)) > 1e-6, return; end
catch
end
if isstruct(terrain) && isfield(terrain, 'centers') && isfield(terrain, 'amps') && isfield(terrain, 'sigmas')
    ZZ = zeros(size(XX));
    for b = 1:numel(terrain.amps)
        dx = XX - terrain.centers(1, b);
        dy = YY - terrain.centers(2, b);
        ZZ = ZZ + terrain.amps(b) * exp(-(dx.^2 + dy.^2) / (2 * terrain.sigmas(b)^2));
    end
end
end

function ew = get_wheel_energy(r)
if isfield(r, 'P_wheel_fight') && ~isempty(r.P_wheel_fight)
    ew = trapz(r.t, r.P_wheel_fight, 2);
elseif isfield(r, 'E_wheels') && ~isempty(r.E_wheels)
    if size(r.E_wheels, 1) == 6
        ew = r.E_wheels(:, end);
    else
        ew = sum(r.E_wheels, 1)';
    end
else
    ew = zeros(6, 1);
end
end

function s = extract_sim(H)
n = H.n_steps;
if isfield(H, 't'), s.t = H.t(1:n);
elseif isfield(H, 't_ctrl'), s.t = H.t_ctrl(1:n);
elseif isfield(H, 'time'), s.t = H.time(1:n);
else, s.t = (0:n-1) * (H.elapsed_time / max(n-1, 1));
end
s.ed = H.e_d(1:n);
s.x  = H.pose(1, 1:n);
s.y  = H.pose(2, 1:n);
s.th = H.pose(3, 1:n);
if isfield(H, 'P_fight'), s.P_conf = H.P_fight(1:n); else, s.P_conf = zeros(1, n); end
if isfield(H, 'E_fight'), s.E_conf = H.E_fight(1:n); else, s.E_conf = zeros(1, n); end
if isfield(H, 'P_wheel_fight')
    s.P_wheel_fight = H.P_wheel_fight(:, 1:n);
elseif isfield(H, 'P_wheels')
    s.P_wheel_fight = H.P_wheels(:, 1:n);
else
    s.P_wheel_fight = repmat(s.P_conf / 6, 6, 1);
end
if isfield(H, 'E_wheels'), s.E_wheels = H.E_wheels(:, 1:n); end
if isfield(H, 'delta_real')
    s.delta = H.delta_real(:, 1:n);
elseif isfield(H, 'delta')
    s.delta = H.delta(:, 1:n);
elseif isfield(H, 'steer_real')
    s.delta = H.steer_real(:, 1:n);
else
    s.delta = zeros(4, n);
end
if isfield(H, 'v')
    s.v = H.v(1:n);
elseif isfield(H, 'v_cmd')
    s.v = H.v_cmd(1:n);
else
    dt = s.t(2) - s.t(1);
    s.v = [hypot(diff(s.x), diff(s.y)) / max(dt, 1e-6), 0];
end
end

function style_axes(ax, fg, grid_c, font_name, fsz)
set(ax, 'Color', 'none', 'XColor', fg, 'YColor', fg, 'ZColor', fg, ...
    'GridColor', grid_c, 'GridAlpha', 0.40, 'FontName', font_name, 'FontSize', fsz, ...
    'Box', 'off', 'LineWidth', 1.2);
grid(ax, 'on');
end

function ts = calc_settling_time(t, y_cm, band_cm)
idx = find(abs(y_cm) > band_cm, 1, 'last');
if isempty(idx), ts = t(1); elseif idx < numel(t), ts = t(idx+1); else, ts = t(end); end
end

function te = find_exit_time(r, s_exit)
ds = hypot(diff(r.x), diff(r.y));
s_cum = [0; cumsum(ds(:))];
idx = find(s_cum >= s_exit, 1, 'first');
if isempty(idx), te = r.t(end); else, te = r.t(idx); end
end