function ZZ = exportar_trayectorias(out_dir, cfg2, ruta11, ent11, r11_ack, r11_cir, r11_fis, con_video)
%EXPORTAR_TRAYECTORIAS Comparte el relieve entre el mapa y la animación.
[FG, GRID_C, C_ACK, C_CIR, C_FIS, FONT_NAME, ~, BG_VID] = visualizacion.estilo_presentacion();
%% 6. Mapa topografico complementario 3D + 2D (anexoA4)
fprintf('[6/10] anexoA4_mapa_topografico_respaldo.png (3D + 2D con colores igualados)...\n');
xg = linspace(min(ruta11.path(1,:))-0.85, max(ruta11.path(1,:))+0.85, 68);
yg = linspace(min(ruta11.path(2,:))-0.85, max(ruta11.path(2,:))+0.85, 68);
[XX, YY] = meshgrid(xg, yg);
ZZ = entorno.evaluar_terreno3d(XX, YY, ent11.terrain);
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

z_ref = entorno.evaluar_terreno3d(ruta11.path(1,:), ruta11.path(2,:), ent11.terrain);
z_ack = entorno.evaluar_terreno3d(r11_ack.x, r11_ack.y, ent11.terrain);
z_cir = entorno.evaluar_terreno3d(r11_cir.x, r11_cir.y, ent11.terrain);
z_fis = entorno.evaluar_terreno3d(r11_fis.x, r11_fis.y, ent11.terrain);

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
h_ack = visualizacion.trazar_con_halo_3d(ax3, r11_ack.x, r11_ack.y, z_ack + 1.15*z_lift, ':', C_ACK, 2.6, HALO_COL, 0.25*z_lift);
h_cir = visualizacion.trazar_con_halo_3d(ax3, r11_cir.x, r11_cir.y, z_cir + 1.25*z_lift, '-', C_CIR, 2.8, HALO_COL, 0.25*z_lift);
h_fis = visualizacion.trazar_con_halo_3d(ax3, r11_fis.x, r11_fis.y, z_fis + 1.40*z_lift, '-', C_FIS, 3.4, HALO_COL, 0.25*z_lift);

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
visualizacion.estilizar_ejes(ax3, FG, GRID_C, FONT_NAME, 14);
set(ax3, 'Box', 'on', 'LineWidth', 1.0);

% --- Subpanel (b): Vista 2D Superior (Planta completa) ---
ax2d = nexttile(tl); hold(ax2d, 'on');
contourf(ax2d, XX, YY, ZZ, 16, 'LineColor', [0.35 0.32 0.28], 'LineWidth', 0.60, 'HandleVisibility', 'off');
colormap(ax2d, topo_cmap);
clim(ax2d, [z_min, z_max]);

plot(ax2d, ruta11.path(1,:), ruta11.path(2,:), '-',  'Color', HALO_COL, 'LineWidth', 4.0, 'HandleVisibility', 'off');
plot(ax2d, ruta11.path(1,:), ruta11.path(2,:), '--', 'Color', [0.18 0.20 0.24], 'LineWidth', 2.0, 'HandleVisibility', 'off');
visualizacion.trazar_con_halo_2d(ax2d, r11_ack.x, r11_ack.y, ':', C_ACK, 2.6, HALO_COL);
visualizacion.trazar_con_halo_2d(ax2d, r11_cir.x, r11_cir.y, '-', C_CIR, 2.8, HALO_COL);
visualizacion.trazar_con_halo_2d(ax2d, r11_fis.x, r11_fis.y, '-', C_FIS, 3.4, HALO_COL);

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
visualizacion.estilizar_ejes(ax2d, FG, GRID_C, FONT_NAME, 14);
grid(ax2d, 'off');

cb = colorbar(ax2d);
cb.Layout.Tile = 'east';
cb.Label.String = 'Elevación z [m]';
cb.Label.FontSize = 15; cb.Label.FontWeight = 'bold'; cb.Color = FG; cb.FontSize = 13;

lg_map = legend(ax3, [h_ref h_ack h_cir h_fis], ...
    {'Referencia', 'Doble Ackermann', 'Geométrico CIR', 'Triple FIS Sugeno'}, ...
    'Orientation', 'horizontal', 'FontSize', 15, 'Box', 'off', 'TextColor', FG);
lg_map.Layout.Tile = 'north';

visualizacion.exportar_png_transparente(fig, fullfile(out_dir, 'anexoA4_mapa_topografico_respaldo.png'), 300);
close(fig);

if ~con_video, return; end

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
p_rv = cfg2.planta.p;
wheel_pos_local = cfg2.planta.wheel_pos_local;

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

% El orden de los tres historiales es común a todos los paneles.
series = {r11_ack, r11_cir, r11_fis};
alturas = {z_ack, z_cir, z_fis};
colores = {C_ACK, C_CIR, C_FIS};
estilos = {':', '-', '-'};
grosores = [2.8 3.0 3.6];
elevacion = [1.15 1.25 1.40] * z_lift;
estelas = cell(1,3);
rovers = cell(1,3);
for m = 1:3
    estelas{m} = crear_estela_3d(ax_v3, colores{m}, estilos{m}, grosores(m), N_SEG, HALO_COL);
    rovers{m} = crear_rover_3d(ax_v3, colores{m});
end

xlim(ax_v3, [xg(1) xg(end)]); ylim(ax_v3, [yg(1) yg(end)]);
zlim(ax_v3, [z_min - 0.08*z_span, z_max + 0.22*z_span]);
pbaspect(ax_v3, [1, (yg(end)-yg(1))/(xg(end)-xg(1)), Z_EXAG]);
view(ax_v3, [-46, 44]);
title(ax_v3, 'Vista 3D isométrica', 'FontSize', 15, 'FontWeight', 'bold', 'Color', FG);
visualizacion.estilizar_ejes(ax_v3, FG, GRID_C, FONT_NAME, 12);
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

halos = gobjects(1,3);
trazos = gobjects(1,3);
marcas = gobjects(1,3);
anchos = [2.4 2.6 3.0];
for m = 1:3
    halos(m) = plot(ax_v2, NaN, NaN, '-', 'Color', HALO_COL, 'LineWidth', anchos(m)+2);
end
for m = 1:3
    trazos(m) = plot(ax_v2, NaN, NaN, estilos{m}, 'Color', colores{m}, 'LineWidth', anchos(m));
    marcas(m) = plot(ax_v2, NaN, NaN, 'o', 'MarkerSize', 9 + (m == 3), ...
        'MarkerFaceColor', colores{m}, 'MarkerEdgeColor', 'w', 'LineWidth', 1.4);
end

axis(ax_v2, 'equal'); xlim(ax_v2, [xg(1) xg(end)]); ylim(ax_v2, [yg(1) yg(end)]);
xlabel(ax_v2, 'X [m]', 'FontSize', 12, 'Color', FG);
ylabel(ax_v2, 'Y [m]', 'FontSize', 12, 'Color', FG);
title(ax_v2, 'Planta (trayectoria completa)', 'FontSize', 13, 'FontWeight', 'normal', 'Color', [0.35 0.35 0.35]);
visualizacion.estilizar_ejes(ax_v2, FG, GRID_C, FONT_NAME, 11);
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
bx_x = [0.03 0.335 0.64]; bx_y = 0.03; bx_w = 0.295; bx_h = 0.22;
ax_wh  = gobjects(3, 1);
txt_P  = gobjects(3, 1);
wh_handles = cell(3, 1);
for m = 1:3
    ax_wh(m) = axes(fig_v, 'Position', [bx_x(m) bx_y bx_w bx_h]); hold(ax_wh(m), 'on');
    axis(ax_wh(m), 'equal');
    xlim(ax_wh(m), [-1.34 1.34]); ylim(ax_wh(m), [-0.56 0.56]);
    set(ax_wh(m), 'Color', [0.95 0.94 0.91], 'XTick', [], 'YTick', [], ...
        'XColor', colores{m}, 'YColor', colores{m}, 'Box', 'on', 'LineWidth', 2.0);
    wh_handles{m} = crear_detalle_2d(ax_wh(m), p_rv, colores{m});
    text(ax_wh(m), -1.30, 0.52, sub_titles{m}, 'Color', colores{m}, 'FontSize', 12, ...
        'FontWeight', 'bold', 'HorizontalAlignment', 'left', 'VerticalAlignment', 'top');
    txt_P(m) = text(ax_wh(m), 1.30, 0.52, 'P_{conf} = 0.0 W', 'Color', colores{m}, 'FontSize', 12, ...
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

    % Orbita suave continua en 3D durante todo el recorrido (-46 deg -> -10 deg)
    u_ease = 0.5 * (1 - cos(pi * f));
    view(ax_v3, [-46 + 36*u_ease, 44 - 5*u_ease]);

    for m = 1:3
        r = series{m};
        z = alturas{m};
        i = find(r.t <= tk, 1, 'last');
        actualizar_estela_3d(estelas{m}, r, z, elevacion(m), elevacion(m)-0.25*z_lift, tk, T_TAIL);
        actualizar_rover_3d(rovers{m}, r.x(i), r.y(i), z(i), r.th(i), z_span);
        set([halos(m), trazos(m)], 'XData', r.x(1:i), 'YData', r.y(1:i));
        set(marcas(m), 'XData', r.x(i), 'YData', r.y(i));

        potencia = r.P_wheel_fight(:,i);
        actualizar_detalle_2d(wh_handles{m}, wheel_pos_local, r.th(i), r.delta(:,i), ...
            potencia, wheel_cmap, P_wheel_max);
        set(txt_P(m), 'String', sprintf('P_{conf} = %.1f W', r.P_conf(i)));
        pico = max(potencia) > EV_FRAC * P_wheel_max;
        set(ax_wh(m), 'LineWidth', 2.0 + 2.2*pico);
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

end

function rv = crear_rover_3d(ax, col)
% Prisma direccional 3D (5 vertices abajo + 5 arriba) + vastago al suelo
rv.stem = plot3(ax, [0 0], [0 0], [0 0], '-', 'Color', 'w', 'LineWidth', 2.2, 'HandleVisibility', 'off');
faces = [1 2 3 4 5; 6 7 8 9 10; 1 2 7 6 NaN; 2 3 8 7 NaN; 3 4 9 8 NaN; 4 5 10 9 NaN; 5 1 6 10 NaN];
rv.body = patch(ax, 'Vertices', zeros(10, 3), 'Faces', faces, ...
    'FaceColor', col, 'EdgeColor', 'w', 'LineWidth', 1.4, 'HandleVisibility', 'off');
end

function actualizar_rover_3d(rv, x, y, zg, th, z_span)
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

function hd = crear_detalle_2d(ax, p, accent_col)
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

function actualizar_detalle_2d(hd, wheel_pos_local, th, delta4, p_wheel6, w_cmap, p_max)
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

function tl = crear_estela_3d(ax, col, lstyle, lw, n_seg, halo_col)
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

function actualizar_estela_3d(tl, r, zr, z_off, z_off_halo, tk, T_tail)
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
