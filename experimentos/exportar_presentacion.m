function exportar_presentacion(con_video)
%EXPORTAR_PRESENTACION Exporta las láminas y, opcionalmente, el video.
if nargin == 0, con_video = true; end
root_dir = fileparts(fileparts(mfilename('fullpath')));
out_dir = fullfile(root_dir, 'build', 'presentacion_assets');
if ~exist(out_dir, 'dir'), mkdir(out_dir); end

% Identidad visual obligatoria
[FG, GRID_C, C_ACK, C_CIR, C_FIS, FONT_NAME, C_REF] = visualizacion.estilo_presentacion();

fprintf('=== EXPORTANDO ASSETS DE PRESENTACION EN %s ===\n', out_dir);

%% 1. slide02_rocker_bogie.png (fondo transparente real)
fprintf('[1/10] slide02_rocker_bogie.png...\n');
src_rb = fullfile(root_dir, 'experimentos', 'recursos', 'rocker_bogie.png');
copyfile(src_rb, fullfile(out_dir, 'slide02_rocker_bogie.png'));

%% 2. slide04_fis3_surface.png
fprintf('[2/10] slide04_fis3_surface.png...\n');
cfg = crear_configuracion();
sistemas = controlador.fis.crear_sistemas(cfg.controlador.fc);
fis3 = sistemas.fis_speed;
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
visualizacion.estilizar_ejes(ax1, FG, GRID_C, FONT_NAME, 14);

ax2 = nexttile(tl);
surf(ax2, KK, SS, Z_slip, 'EdgeColor', 'none');
view(ax2, [-38 28]);
zlim(ax2, [0.37 0.59]); clim(ax2, [0.38 0.58]);
xlabel(ax2, lbl_k, 'FontSize', 16, 'FontWeight', 'bold', 'Color', FG);
ylabel(ax2, 'Estrés \mu_{stress}', 'FontSize', 16, 'FontWeight', 'bold', 'Color', FG);
zlabel(ax2, 's_{fuzzy} [m/s]', 'FontSize', 16, 'FontWeight', 'bold', 'Color', FG);
title(ax2, sprintf('(b) Alerta de deslizamiento (Slip = %.2f)', slip_high), 'FontSize', 16, 'FontWeight', 'bold', 'Color', FG);
visualizacion.estilizar_ejes(ax2, FG, GRID_C, FONT_NAME, 14);

colormap(fig, parula(256));
cb = colorbar(ax2);
cb.Layout.Tile = 'east';
cb.Label.String = 'Velocidad objetivo s_{fuzzy} [m/s]';
cb.Label.FontSize = 16; cb.Label.FontWeight = 'bold'; cb.Color = FG;
cb.FontSize = 14;

visualizacion.exportar_png_transparente(fig, fullfile(out_dir, 'slide04_fis3_surface.png'), 300);
close(fig);

%% 3. slide06_etapa1_plano_ideal.png
fprintf('[3/10] slide06_etapa1_plano_ideal.png...\n');
[plano, A, B, salidas] = ejecutar_plano(false);
rA_ack = extraer_senales(A{1}); rA_cir = extraer_senales(A{2}); rA_fis = extraer_senales(A{3});
rB_ack = extraer_senales(B{1}); rB_cir = extraer_senales(B{2}); rB_fis = extraer_senales(B{3});
[ts_ack, ts_cir, ts_fis] = plano.tbl_a.ts;
t_exit_ack = salidas(1); t_exit_cir = salidas(2); t_exit_fis = salidas(3);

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
visualizacion.estilizar_ejes(ax1, FG, GRID_C, FONT_NAME, 16);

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
visualizacion.estilizar_ejes(ax2, FG, GRID_C, FONT_NAME, 16);

lg = legend(ax1, [h1 h2 h3], {'Doble Ackermann', 'Geométrico CIR', 'Triple FIS Sugeno'}, ...
    'Orientation', 'horizontal', 'FontSize', 15, 'Box', 'off', 'TextColor', FG);
lg.Layout.Tile = 'north';

visualizacion.exportar_png_transparente(fig, fullfile(out_dir, 'slide06_etapa1_plano_ideal.png'), 300);
close(fig);

%% 4. Simulacion Etapa 2 (seed = 11) para slide07, slide08, anexoA3, anexoA4
fprintf('[4/10] Simulando Etapa 2 (seed = 11)...\n');
[ruta11, ent11, cfg2] = entorno.preparar_ruta(cfg, 11);
[H_ack, H_geom, H_fis] = ensayos.comparar_controladores(cfg2, ruta11, ent11);
r11_ack = extraer_senales(H_ack);
r11_cir = extraer_senales(H_geom);
r11_fis = extraer_senales(H_fis);

%% 5. slide08_etapa2_error_itse.png
fprintf('[5/10] slide08_etapa2_error_itse.png...\n');
itse_ack = cumsum(r11_ack.t .* (r11_ack.ed.^2)) * cfg2.simulacion.dt;
itse_cir = cumsum(r11_cir.t .* (r11_cir.ed.^2)) * cfg2.simulacion.dt;
itse_fis = cumsum(r11_fis.t .* (r11_fis.ed.^2)) * cfg2.simulacion.dt;

t_end_max = max([r11_ack.t(end), r11_cir.t(end), r11_fis.t(end)]);
fig = figure('Visible', 'off', 'Color', 'w', 'Position', [100 100 1120 820]);
tl = tiledlayout(2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

ax1 = nexttile(tl); hold(ax1, 'on');
h1 = plot(ax1, r11_ack.t, abs(r11_ack.ed)*100, ':', 'Color', C_ACK, 'LineWidth', 2.2);
h2 = plot(ax1, r11_cir.t, abs(r11_cir.ed)*100, '-', 'Color', C_CIR, 'LineWidth', 2.6);
h3 = plot(ax1, r11_fis.t, abs(r11_fis.ed)*100, '-', 'Color', C_FIS, 'LineWidth', 3.2);
ylabel(ax1, '|e_d(t)| [cm]', 'FontSize', 18, 'FontWeight', 'bold', 'Color', FG);
xlim(ax1, [0 t_end_max + 4.0]);
visualizacion.estilizar_ejes(ax1, FG, GRID_C, FONT_NAME, 16);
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
visualizacion.estilizar_ejes(ax2, FG, GRID_C, FONT_NAME, 16);

lg = legend(ax1, [h1 h2 h3], {'Doble Ackermann', 'Geométrico CIR', 'Triple FIS Sugeno'}, ...
    'Orientation', 'horizontal', 'FontSize', 15, 'Box', 'off', 'TextColor', FG);
lg.Layout.Tile = 'north';

visualizacion.exportar_png_transparente(fig, fullfile(out_dir, 'slide08_etapa2_error_itse.png'), 300);
close(fig);

ZZ = visualizacion.exportar_trayectorias(out_dir, cfg2, ruta11, ent11, ...
    r11_ack, r11_cir, r11_fis, con_video);

%% 8. slide09_etapa3_pareto.png (TODAS LAS 25 RUTAS, coincidente con Tabla VI)
S3 = load(fullfile(root_dir, 'resultados', 'resultados_triple_fis_25rutas.mat'));
res = S3.res;
mask = res.A_3d(:,1) == 1 & analisis.mascara_exito_comun(res.G_pareto3d, res.FIS_3d);
idx_nom = find(abs(res.s_list - 0.45) < 1e-6, 1);
G_nom3d = res.G_pareto3d(:, :, idx_nom);

fprintf('[8/10] slide09_etapa3_pareto.png...\n');
t_ack = mean(res.A_3d(:, 2));       e_ack = 100 * mean(res.A_3d(:, 3));
t_fis = mean(res.FIS_3d(:, 2));     e_fis = 100 * mean(res.FIS_3d(:, 3));
n_p = numel(res.s_list);
[t_g, e_g] = analisis.tiempo_error_barrido(res.G_pareto3d, res.mask_common_3d);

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

all_t = [t_fis; t_g; t_ack];
all_e = [e_fis; e_g; e_ack];
dt_span = max(all_t) - min(all_t);
de_span = max(all_e) - min(all_e);

xlim(ax, [min(all_t) - 0.09 * dt_span, max(all_t) + 0.09 * dt_span]);
ylim(ax, [min(all_e) - 0.14 * de_span, max(all_e) + 0.14 * de_span]);

xlabel(ax, 'Tiempo medio de recorrido [s]  (n = 25 rutas)', 'FontSize', 18, 'FontWeight', 'bold', 'Color', FG);
ylabel(ax, 'RMS e_d medio [cm]', 'FontSize', 18, 'FontWeight', 'bold', 'Color', FG);
visualizacion.estilizar_ejes(ax, FG, GRID_C, FONT_NAME, 16);

visualizacion.exportar_png_transparente(fig, fullfile(out_dir, 'slide09_etapa3_pareto.png'), 300);
close(fig);

%% 9. slide10_plano_vs_3d_degradacion.png
fprintf('[9/10] slide10_plano_vs_3d_degradacion.png...\n');
d_cir = 100 * (G_nom3d(:, 3) - res.G_flat(:, 3));
d_fis = 100 * (res.FIS_3d(:, 3) - res.FIS_flat(:, 3));
[~, ci_cir] = analisis.degradacion_rms(d_cir, 'geometrico');
[~, ci_fis] = analisis.degradacion_rms(d_fis, 'fuzzy_fis');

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
visualizacion.estilizar_ejes(ax, FG, GRID_C, FONT_NAME, 16);

visualizacion.exportar_png_transparente(fig, fullfile(out_dir, 'slide10_plano_vs_3d_degradacion.png'), 300);
close(fig);

%% 10. anexoA1_membresias_all.png (3x3 completo) y anexoA3_esfuerzos_mecanicos.png
fprintf('[10/10] anexoA1_membresias_all.png y anexoA3_esfuerzos_mecanicos.png...\n');
fis1 = sistemas.fis_steering;
fis2 = sistemas.fis_regularization;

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
        visualizacion.estilizar_ejes(axm, FG, GRID_C, FONT_NAME, 13);
        legend(axm, 'Location', 'east', 'FontSize', 11, 'Box', 'off', 'TextColor', FG);
    end
end
visualizacion.exportar_png_transparente(fig, fullfile(out_dir, 'anexoA1_membresias_all.png'), 300);
close(fig);

fig = figure('Visible', 'off', 'Color', 'w', 'Position', [80 80 1420 860]);
tl = tiledlayout(2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

ax1 = nexttile(tl); hold(ax1, 'on');
ha1 = plot(ax1, r11_ack.t, r11_ack.P_conf, ':', 'Color', C_ACK, 'LineWidth', 2.0);
ha2 = plot(ax1, r11_cir.t, r11_cir.P_conf, '-', 'Color', C_CIR, 'LineWidth', 2.2);
ha3 = plot(ax1, r11_fis.t, r11_fis.P_conf, '-', 'Color', C_FIS, 'LineWidth', 2.6);
ylabel(ax1, 'P_{conf} [W]', 'FontSize', 15, 'FontWeight', 'bold', 'Color', FG);
title(ax1, '(a) Potencia de conflicto', 'FontSize', 15, 'FontWeight', 'bold', 'Color', FG);
visualizacion.estilizar_ejes(ax1, FG, GRID_C, FONT_NAME, 14);

ax2 = nexttile(tl); hold(ax2, 'on');
plot(ax2, r11_ack.t, cumsum(r11_ack.P_conf) * cfg2.simulacion.dt, ':', 'Color', C_ACK, 'LineWidth', 2.2);
plot(ax2, r11_cir.t, cumsum(r11_cir.P_conf) * cfg2.simulacion.dt, '-', 'Color', C_CIR, 'LineWidth', 2.4);
plot(ax2, r11_fis.t, cumsum(r11_fis.P_conf) * cfg2.simulacion.dt, '-', 'Color', C_FIS, 'LineWidth', 2.8);
ylabel(ax2, 'E_{conf} [J]', 'FontSize', 15, 'FontWeight', 'bold', 'Color', FG);
title(ax2, '(b) Energía de conflicto acumulada', 'FontSize', 15, 'FontWeight', 'bold', 'Color', FG);
visualizacion.estilizar_ejes(ax2, FG, GRID_C, FONT_NAME, 14);

ax3 = nexttile(tl); hold(ax3, 'on');
ew_ack = analisis.energia_por_rueda(H_ack);
ew_cir = analisis.energia_por_rueda(H_geom);
ew_fis = analisis.energia_por_rueda(H_fis);
hb = bar(ax3, [ew_ack(:), ew_cir(:), ew_fis(:)]);
hb(1).FaceColor = C_ACK; hb(1).EdgeColor = 'none';
hb(2).FaceColor = C_CIR; hb(2).EdgeColor = 'none';
hb(3).FaceColor = C_FIS; hb(3).EdgeColor = 'none';
xticks(ax3, 1:6); xticklabels(ax3, {'FL', 'FR', 'ML', 'MR', 'RL', 'RR'});
ylabel(ax3, 'Energía por rueda [J]', 'FontSize', 15, 'FontWeight', 'bold', 'Color', FG);
title(ax3, '(c) Energía por rueda (FL–RR)', 'FontSize', 15, 'FontWeight', 'bold', 'Color', FG);
visualizacion.estilizar_ejes(ax3, FG, GRID_C, FONT_NAME, 14);

ax4 = nexttile(tl); hold(ax4, 'on');
plot(ax4, r11_ack.t, r11_ack.v, ':', 'Color', C_ACK, 'LineWidth', 2.2);
plot(ax4, r11_cir.t, r11_cir.v, '-', 'Color', C_CIR, 'LineWidth', 2.4);
plot(ax4, r11_fis.t, r11_fis.v, '-', 'Color', C_FIS, 'LineWidth', 2.8);
xlabel(ax4, 'Tiempo [s]', 'FontSize', 15, 'FontWeight', 'bold', 'Color', FG);
ylabel(ax4, 'Velocidad v [m/s]', 'FontSize', 15, 'FontWeight', 'bold', 'Color', FG);
title(ax4, '(d) Perfil de velocidad', 'FontSize', 15, 'FontWeight', 'bold', 'Color', FG);
visualizacion.estilizar_ejes(ax4, FG, GRID_C, FONT_NAME, 14);

lg3 = legend(ax1, [ha1 ha2 ha3], {'Doble Ackermann', 'Geométrico CIR', 'Triple FIS Sugeno'}, ...
    'Orientation', 'horizontal', 'FontSize', 15, 'Box', 'off', 'TextColor', FG);
lg3.Layout.Tile = 'north';

visualizacion.exportar_png_transparente(fig, fullfile(out_dir, 'anexoA3_esfuerzos_mecanicos.png'), 300);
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

function s = extraer_senales(H)
n = H.n_steps;
s.t = H.t_ctrl;
s.ed = H.e_d(1:n);
s.x = H.pose(1, 1:n);
s.y = H.pose(2, 1:n);
s.th = H.pose(3, 1:n);
s.P_conf = H.P_fight(1:n);
s.P_wheel_fight = H.P_wheel_fight(:, 1:n);
s.delta = H.delta_real(:, 1:n);
s.v = H.v_cmd(1:n);
end
