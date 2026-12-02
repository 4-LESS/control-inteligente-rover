function animar_comparacion(H_geom, H_fuzzy, ruta, cfg, entorno, H_fuzzy_ga, H_ack)
%ANIMAR_COMPARACION Animacion sincronizada en XY y curvas temporales.
%   simulacion.animar_comparacion(H_geom, H_fuzzy, ruta, cfg, entorno, H_fuzzy_ga, H_ack)
%   cfg: struct con .planta (geometría para dibujar) y .simulacion (dt,
%   animation_stride, animation_pause). entorno aporta el relieve de fondo.
%   H_fuzzy_ga (opcional): tercer historial para mostrar Fuzzy Calibrado (GA).
%   H_ack      (opcional): cuarto historial para mostrar Doble Ackermann Base.
% La suspension se dibuja usando los estados registrados por la planta:
%   H.wheel_pos_eff       - posiciones efectivas XY de las seis ruedas.
%   H.wheel_articulation  - articulacion de cada rueda extrema.
% El chasis se mantiene en el plano XY: no se visualizan pitch ni roll.

has_ga = nargin >= 6 && ~isempty(H_fuzzy_ga);
has_ack = nargin >= 7 && ~isempty(H_ack);
path_world = ruta.path;
p = cfg.planta.p;
wheel_pos = cfg.planta.wheel_pos_local;
cs = cfg.simulacion;
terrain = entorno.terrain;

fig = figure('Name', 'Monte Carlo rover: Doble Ackermann vs Geometrico ICR vs Triple Sugeno FIS', ...
    'Color', 'w', 'Position', [20 40 1680 860]);

if has_ack && has_ga
    ax_a  = subplot(2, 4, 1);
    ha    = crear_rover_grafico(ax_a, path_world, p, 'DOBLE ACKERMANN BASE', terrain);
    ax_g  = subplot(2, 4, 2);
    hg    = crear_rover_grafico(ax_g, path_world, p, 'GEOMETRICO ICR', terrain);
    ax_f  = subplot(2, 4, 3);
    hf    = crear_rover_grafico(ax_f, path_world, p, 'TRIPLE SUGENO FIS', terrain);
    ax_ga = subplot(2, 4, 4);
    hga   = crear_rover_grafico(ax_ga, path_world, p, 'FUZZY CALIBRADO (GA)', terrain);
    ax_e  = subplot(2, 4, [5 6]);
    ax_E  = subplot(2, 4, [7 8]);
elseif has_ack
    ax_a  = subplot(2, 3, 1);
    ha    = crear_rover_grafico(ax_a, path_world, p, 'DOBLE ACKERMANN BASE', terrain);
    ax_g  = subplot(2, 3, 2);
    hg    = crear_rover_grafico(ax_g, path_world, p, 'GEOMETRICO ICR', terrain);
    ax_f  = subplot(2, 3, 3);
    hf    = crear_rover_grafico(ax_f, path_world, p, 'TRIPLE SUGENO FIS', terrain);
    ax_e  = subplot(2, 2, 3);
    ax_E  = subplot(2, 2, 4);
elseif has_ga
    ax_g  = subplot(2, 3, 1);
    hg    = crear_rover_grafico(ax_g, path_world, p, 'GEOMETRICO ICR', terrain);
    ax_f  = subplot(2, 3, 2);
    hf    = crear_rover_grafico(ax_f, path_world, p, 'TRIPLE SUGENO FIS', terrain);
    ax_ga = subplot(2, 3, 3);
    hga   = crear_rover_grafico(ax_ga, path_world, p, 'FUZZY CALIBRADO (GA)', terrain);
    ax_e  = subplot(2, 2, 3);
    ax_E  = subplot(2, 2, 4);
else
    ax_g = subplot(2, 2, 1);
    hg   = crear_rover_grafico(ax_g, path_world, p, 'GEOMETRICO ICR', terrain);
    ax_f = subplot(2, 2, 2);
    hf   = crear_rover_grafico(ax_f, path_world, p, 'TRIPLE SUGENO FIS', terrain);
    ax_e = subplot(2, 2, 3);
    ax_E = subplot(2, 2, 4);
end

% Error lateral
hold(ax_e, 'on'); grid(ax_e, 'on');
if has_ack
    plot(ax_e, H_ack.t_ctrl, 100 * abs(H_ack.e_d), ...
        'Color', [0.85 0.35 0.10], 'LineWidth', 1.4, 'DisplayName', 'Doble Ackermann');
end
plot(ax_e, H_geom.t_ctrl, 100 * abs(H_geom.e_d), ...
    'Color', [0.05 0.30 0.80], 'LineWidth', 1.5, 'DisplayName', 'Geometrico ICR');
plot(ax_e, H_fuzzy.t_ctrl, 100 * abs(H_fuzzy.e_d), ...
    'Color', [0.10 0.62 0.25], 'LineWidth', 1.6, 'DisplayName', 'Triple Sugeno FIS');
if has_ga
    plot(ax_e, H_fuzzy_ga.t_ctrl, 100 * abs(H_fuzzy_ga.e_d), ...
        'Color', [0.10 0.62 0.25], 'LineWidth', 1.6, 'DisplayName', 'Fuzzy Calibrado');
end
xlabel(ax_e, 'Tiempo (s)'); ylabel(ax_e, '|e_d| (cm)');
title(ax_e, 'Error lateral absoluto');
legend(ax_e, 'Location', 'best');
yl_e = ylim(ax_e);
marker_e = line(ax_e, [0 0], yl_e, 'Color', [0.1 0.1 0.1], ...
    'LineStyle', '--', 'LineWidth', 1.0);

% Energia acumulada
hold(ax_E, 'on'); grid(ax_E, 'on');
if has_ack
    plot(ax_E, H_ack.t_pose, H_ack.E_fight, ...
        'Color', [0.85 0.35 0.10], 'LineWidth', 1.4, 'DisplayName', 'Doble Ackermann');
end
plot(ax_E, H_geom.t_pose, H_geom.E_fight, ...
    'Color', [0.05 0.30 0.80], 'LineWidth', 1.5, 'DisplayName', 'Geometrico ICR');
plot(ax_E, H_fuzzy.t_pose, H_fuzzy.E_fight, ...
    'Color', [0.10 0.62 0.25], 'LineWidth', 1.6, 'DisplayName', 'Triple Sugeno FIS');
if has_ga
    plot(ax_E, H_fuzzy_ga.t_pose, H_fuzzy_ga.E_fight, ...
        'Color', [0.10 0.62 0.25], 'LineWidth', 1.6, 'DisplayName', 'Fuzzy Calibrado');
end
xlabel(ax_E, 'Tiempo (s)'); ylabel(ax_E, 'Energia (J)');
title(ax_E, 'Energia acumulada de pelea mecanica');
legend(ax_E, 'Location', 'best');
yl_E = ylim(ax_E);
marker_E = line(ax_E, [0 0], yl_E, 'Color', [0.1 0.1 0.1], ...
    'LineStyle', '--', 'LineWidth', 1.0);

max_frames = max(size(H_geom.pose, 2), size(H_fuzzy.pose, 2));
if has_ga
    max_frames = max(max_frames, size(H_fuzzy_ga.pose, 2));
end
if has_ack
    max_frames = max(max_frames, size(H_ack.pose, 2));
end
stride = max(1, round(cs.animation_stride));
frames = 1:stride:max_frames;
if isempty(frames) || frames(end) ~= max_frames
    frames(end + 1) = max_frames;
end

for q = 1:numel(frames)
    if ~isgraphics(fig), break; end
    frame = frames(q);

    if has_ack
        actualizar_rover_grafico(ha, H_ack, frame, wheel_pos, p, cs);
    end
    actualizar_rover_grafico(hg, H_geom, frame, wheel_pos, p, cs);
    actualizar_rover_grafico(hf, H_fuzzy, frame, wheel_pos, p, cs);
    if has_ga
        actualizar_rover_grafico(hga, H_fuzzy_ga, frame, wheel_pos, p, cs);
    end

    t_now = (frame - 1) * cs.dt;
    set(marker_e, 'XData', [t_now t_now], 'YData', yl_e);
    set(marker_E, 'XData', [t_now t_now], 'YData', yl_E);
    drawnow limitrate;
    pause(cs.animation_pause);
end
end

function h = crear_rover_grafico(ax, path_world, p, name, terrain)
hold(ax, 'on'); grid(ax, 'on'); axis(ax, 'equal');

% Curvas de nivel del relieve: solo contexto visual en el plano XY.
if isfield(terrain, 'enable') && terrain.enable
    xlim0 = [min(path_world(1, :)) - 1.2, max(path_world(1, :)) + 1.2];
    ylim0 = [min(path_world(2, :)) - 1.2, max(path_world(2, :)) + 1.2];
    [X, Y] = meshgrid(linspace(xlim0(1), xlim0(2), 65), ...
        linspace(ylim0(1), ylim0(2), 65));
    Z = planta.evaluar_terreno3d(X, Y, terrain);
    contour(ax, X, Y, Z, 12, 'LineWidth', 0.8);
    colormap(ax, bone(128));
end

plot(ax, path_world(1, :), path_world(2, :), '--', ...
    'Color', [0.2 0.2 0.2], 'LineWidth', 1.3);
xlabel(ax, 'X global (m)'); ylabel(ax, 'Y global (m)');
title(ax, name, 'FontWeight', 'bold');
margin = 1.2;
xlim(ax, [min(path_world(1, :)) - margin, max(path_world(1, :)) + margin]);
ylim(ax, [min(path_world(2, :)) - margin, max(path_world(2, :)) + margin]);

h.trail = plot(ax, nan, nan, '-', 'Color', [0.05 0.65 0.75], 'LineWidth', 1.8);
h.target = plot(ax, nan, nan, 'mo', 'MarkerSize', 5, 'MarkerFaceColor', 'm');

% El chasis se representa siempre plano: solo sigue x, y y yaw.
h.chassis = patch(ax, nan, nan, [0.86 0.88 0.92], ...
    'EdgeColor', [0.18 0.28 0.48], 'LineWidth', 1.8);
h.center = plot(ax, nan, nan, 'ko', 'MarkerSize', 5, ...
    'MarkerFaceColor', [0.1 0.8 0.2]);

% Brazos laterales: cada extremo se conecta al pivote de su lado.
h.arm_FL = plot(ax, nan, nan, '-', 'Color', [0.12 0.38 0.68], 'LineWidth', 3.0);
h.arm_RL = plot(ax, nan, nan, '-', 'Color', [0.12 0.38 0.68], 'LineWidth', 3.0);
h.arm_FR = plot(ax, nan, nan, '-', 'Color', [0.62 0.30 0.62], 'LineWidth', 3.0);
h.arm_RR = plot(ax, nan, nan, '-', 'Color', [0.62 0.30 0.62], 'LineWidth', 3.0);
h.pivots = plot(ax, nan, nan, 'ko', 'MarkerSize', 7, ...
    'MarkerFaceColor', [0.95 0.72 0.18], 'LineWidth', 1.0);
h.middle_axle = plot(ax, nan, nan, '-', 'Color', [0.35 0.35 0.38], ...
    'LineWidth', 2.0);

wheel_poly = [p.w_len/2, p.w_len/2, -p.w_len/2, -p.w_len/2; ...
    p.w_wid/2, -p.w_wid/2, -p.w_wid/2, p.w_wid/2];
h.wheels = gobjects(6, 1);
h.vectors = gobjects(6, 1);
for i = 1:6
    h.wheels(i) = patch(ax, nan, nan, [0.2 0.38 0.62], ...
        'EdgeColor', 'w', 'LineWidth', 1.1);
    h.vectors(i) = quiver(ax, 0, 0, 0, 0, ...
        'Color', [0.12 0.65 0.18], 'LineWidth', 1.2, 'MaxHeadSize', 0.6);
end

h.hud = text(ax, 0, 0, '', 'FontName', 'FixedWidth', 'FontSize', 8, ...
    'BackgroundColor', [1 1 1], 'Margin', 4, 'VerticalAlignment', 'top');
h.wheel_poly = wheel_poly;
h.pivot_local = [0, 0; p.Wc, -p.Wc]; % pivote izquierdo y derecho
end

function actualizar_rover_grafico(h, H, frame, wheel_pos_local, p, cfg)
if H.n_steps == 0
    return;
end

pose_idx = min(frame, size(H.pose, 2));
pose = H.pose(:, pose_idx);
ctrl_idx = min(max(frame - 1, 1), H.n_steps);
now = (frame - 1) * cfg.dt;
R = [cos(pose(3)), -sin(pose(3)); sin(pose(3)), cos(pose(3))];

% Usar el estado que realmente produjo la simulacion. No volver a resolver
% la suspension durante la animacion, para evitar discrepancias visuales.
if isfield(H, 'wheel_pos_eff') && size(H.wheel_pos_eff, 3) >= ctrl_idx
    wheel_pos_eff = H.wheel_pos_eff(:, :, ctrl_idx);
else
    wheel_pos_eff = wheel_pos_local;
end
if any(~isfinite(wheel_pos_eff(:)))
    wheel_pos_eff = wheel_pos_local;
end
wheel_world = R * wheel_pos_eff + pose(1:2);

% Chasis sin pitch/roll: solo se aplica la orientacion yaw en XY.
chassis_poly = [0.28, 0.28, -0.28, -0.28; ...
    0.18, -0.18, -0.18, 0.18];
chassis_world = R * chassis_poly + pose(1:2);
set(h.chassis, 'XData', chassis_world(1, :), 'YData', chassis_world(2, :));
set(h.center, 'XData', pose(1), 'YData', pose(2));

% Pivotes fijados al chasis y brazos que cambian con la articulacion.
pivot_world = R * h.pivot_local + pose(1:2);
set(h.arm_FL, 'XData', [pivot_world(1,1), wheel_world(1,1)], ...
    'YData', [pivot_world(2,1), wheel_world(2,1)]);
set(h.arm_RL, 'XData', [pivot_world(1,1), wheel_world(1,5)], ...
    'YData', [pivot_world(2,1), wheel_world(2,5)]);
set(h.arm_FR, 'XData', [pivot_world(1,2), wheel_world(1,2)], ...
    'YData', [pivot_world(2,2), wheel_world(2,2)]);
set(h.arm_RR, 'XData', [pivot_world(1,2), wheel_world(1,6)], ...
    'YData', [pivot_world(2,2), wheel_world(2,6)]);
set(h.pivots, 'XData', pivot_world(1,:), 'YData', pivot_world(2,:));
set(h.middle_axle, 'XData', wheel_world(1,[3 4]), ...
    'YData', wheel_world(2,[3 4]));

set(h.trail, 'XData', H.pose(1, 1:pose_idx), ...
    'YData', H.pose(2, 1:pose_idx));
if isfield(H, 'target_point') && size(H.target_point, 2) >= ctrl_idx
    set(h.target, 'XData', H.target_point(1, ctrl_idx), ...
        'YData', H.target_point(2, ctrl_idx));
end

ax = ancestor(h.trail, 'axes');
window = 1.30;
xlim(ax, pose(1) + [-window window]);
ylim(ax, pose(2) + [-window window]);

% Orientacion de las ruedas: giro de direccion, no inclinacion del chasis.
if isfield(H, 'delta_real') && size(H.delta_real, 2) >= ctrl_idx
    delta = H.delta_real(:, ctrl_idx);
else
    delta = zeros(4, 1);
end
wheel_angles = [delta(1); delta(2); 0; 0; delta(3); delta(4)];
if isfield(H, 'P_wheel_fight') && size(H.P_wheel_fight, 2) >= ctrl_idx
    wheel_power = H.P_wheel_fight(:, ctrl_idx);
else
    wheel_power = zeros(6, 1);
end
if isfield(H, 'wheel_speed_real') && size(H.wheel_speed_real, 2) >= ctrl_idx
    wheel_speed = H.wheel_speed_real(:, ctrl_idx);
else
    wheel_speed = zeros(6, 1);
end

for i = 1:6
    angle = pose(3) + wheel_angles(i);
    Rw = [cos(angle), -sin(angle); sin(angle), cos(angle)];
    wheel_poly_world = Rw * h.wheel_poly + wheel_world(:, i);
    load_factor = min(1, max(0, wheel_power(i) / 0.5));
    wheel_color = (1 - load_factor) * [0.20 0.40 0.64] + ...
        load_factor * [1.0 0.15 0.12];
    set(h.wheels(i), 'XData', wheel_poly_world(1, :), ...
        'YData', wheel_poly_world(2, :), 'FaceColor', wheel_color);
    v_arrow = Rw * [wheel_speed(i) * 0.48; 0];
    set(h.vectors(i), 'XData', wheel_world(1, i), ...
        'YData', wheel_world(2, i), 'UData', v_arrow(1), 'VData', v_arrow(2));
end

% Mostrar articulaciones de los cuatro extremos, sin mostrar pitch ni roll.
if isfield(H, 'wheel_articulation') && ...
        size(H.wheel_articulation, 2) >= ctrl_idx
    art = H.wheel_articulation(:, ctrl_idx);
else
    art = zeros(6, 1);
end
hud = sprintf(['t = %5.2f s | e_d = %+6.3f m\n' ...
    'v = %5.3f m/s | P = %6.3f W\n' ...
    'Art [deg] FL %+5.1f | FR %+5.1f | RL %+5.1f | RR %+5.1f'], ...
    now, H.e_d(ctrl_idx), H.s_virtual(ctrl_idx), H.P_fight(ctrl_idx), ...
    rad2deg(art(1)), rad2deg(art(2)), rad2deg(art(5)), rad2deg(art(6)));
set(h.hud, 'String', hud, ...
    'Position', [pose(1) - 1.22, pose(2) + 1.12, 0]);
end
