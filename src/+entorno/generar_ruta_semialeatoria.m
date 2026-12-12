function ruta = generar_ruta_semialeatoria(rcfg, start_pose, R_min)
%GENERAR_RUTA_SEMIALEATORIA Genera una ruta suave y comprueba autocruces.
%   ruta = entorno.generar_ruta_semialeatoria(rcfg, start_pose, R_min)
%   Devuelve un struct con: path (2xN), theta (1xN), kappa (1xN),
%   d_vert (1xN, distancia al próximo evento de curvatura), ds [m] e info
%   (seed, attempt, length, num_turns, min_radius, clearances).
%   Lanza error 'Ruta:SinSolucion' si no encuentra una ruta válida.

if ischar(rcfg.seed) && strcmpi(rcfg.seed, 'shuffle')
    rng('shuffle');
    seed = randi(2^31 - 1);
else
    seed = double(rcfg.seed);
end
rng(seed, 'twister');

ds = rcfg.ds;
radius_min = max(rcfg.radius_range(1), R_min + 0.18);
radius_max = rcfg.radius_range(2);
if radius_min > radius_max
    error('Ruta:RadioInvalido', 'No existe un radio de giro compatible con R_min.');
end

accepted = false;
for attempt = 1:rcfg.max_attempts
    n_turns = randi(rcfg.turn_count_range);
    signs = sign(randn(1, n_turns));
    signs(signs == 0) = 1;
    if all(signs > 0), signs(end) = -1; end
    if all(signs < 0), signs(end) = 1; end

    kappa_all = zeros(1, max(1, round(util.uniforme_en_rango(rcfg.start_straight_range) / ds)));
    turn_start_idx = zeros(1, n_turns);
    radii = zeros(1, n_turns);

    for j = 1:n_turns
        if j > 1
            n_straight = max(3, round(util.uniforme_en_rango(rcfg.straight_range) / ds));
            kappa_all = [kappa_all, zeros(1, n_straight)]; %#ok<AGROW>
        end

        radius = util.uniforme_en_rango([radius_min, radius_max]);
        angle_requested = deg2rad(util.uniforme_en_rango(rcfg.turn_angle_deg_range));
        n_ramp = max(8, round(rcfg.curvature_ramp_length / ds));
        ramp = util.smoothstep(linspace(0, 1, n_ramp));
        ramp_area = sum(ramp) * ds;
        hold_length = max(0.12, angle_requested * radius - 2 * ramp_area);
        n_hold = max(3, round(hold_length / ds));
        profile = [ramp, ones(1, n_hold), fliplr(ramp)];

        turn_start_idx(j) = numel(kappa_all) + 1;
        kappa_all = [kappa_all, signs(j) * profile / radius]; %#ok<AGROW>
        radii(j) = radius;
    end

    n_end = max(3, round(util.uniforme_en_rango(rcfg.end_straight_range) / ds));
    kappa_all = [kappa_all, zeros(1, n_end)]; %#ok<AGROW>
    n_segments = numel(kappa_all);
    total_length = n_segments * ds;
    if total_length < rcfg.length_range(1) || total_length > rcfg.length_range(2)
        continue;
    end

    path_try = zeros(2, n_segments + 1);
    theta_try = zeros(1, n_segments + 1);
    path_try(:, 1) = start_pose(1:2);
    theta_try(1) = start_pose(3);

    for q = 1:n_segments
        th = theta_try(q);
        kap = kappa_all(q);
        dth = kap * ds;
        if abs(kap) < 1e-10
            delta_xy = ds * [cos(th); sin(th)];
        else
            delta_xy = [(sin(th + dth) - sin(th)) / kap; ...
                (-cos(th + dth) + cos(th)) / kap];
        end
        path_try(:, q + 1) = path_try(:, q) + delta_xy;
        theta_try(q + 1) = th + dth;
    end

    extent = max([max(abs(path_try(1, :) - start_pose(1))), ...
        max(abs(path_try(2, :) - start_pose(2)))]);
    if extent > rcfg.max_extent || norm(path_try(:, end) - path_try(:, 1)) < 1.0
        continue;
    end

    [clearance, endpoint_clearance] = comprobar_autocercania( ...
        path_try, ds, rcfg.self_check_spacing, rcfg.self_check_arc_gap);
    if clearance < rcfg.min_self_clearance || ...
            endpoint_clearance < rcfg.min_self_clearance
        continue;
    end

    accepted = true;
    break;
end

if ~accepted
    error('Ruta:SinSolucion', ...
        'No se encontró una ruta válida tras %d intentos.', rcfg.max_attempts);
end

path_world = path_try;
theta_path = theta_try;
kappa_path = [kappa_all, kappa_all(end)];
n_path = size(path_world, 2);
s_arc = (0:n_path - 1) * ds;
events = unique([turn_start_idx, n_path]);
d_vert = zeros(1, n_path);
for q = 1:n_path
    next_event = find(events >= q, 1, 'first');
    if ~isempty(next_event)
        d_vert(q) = max(0, s_arc(events(next_event)) - s_arc(q));
    end
end

info.seed = seed;
info.attempt = attempt;
info.length = total_length;
info.num_turns = n_turns;
info.min_radius = min(radii);
info.min_self_clearance = clearance;
info.endpoint_clearance = endpoint_clearance;

ruta.path = path_world;
ruta.theta = theta_path;
ruta.kappa = kappa_path;
ruta.d_vert = d_vert;
ruta.ds = ds;
ruta.info = info;
end

function [minimum_clearance, endpoint_clearance] = ...
    comprobar_autocercania(path, ds, check_spacing, arc_gap)
stride = max(1, round(check_spacing / ds));
idx = 1:stride:size(path, 2);
if idx(end) ~= size(path, 2)
    idx(end + 1) = size(path, 2);
end
sampled = path(:, idx);
s_sample = (idx - 1) * ds;
minimum_clearance = inf;

for i = 1:numel(idx) - 1
    j0 = find(s_sample >= s_sample(i) + arc_gap, 1, 'first');
    if isempty(j0), continue; end
    distances = hypot(sampled(1, j0:end) - sampled(1, i), ...
        sampled(2, j0:end) - sampled(2, i));
    minimum_clearance = min(minimum_clearance, min(distances));
end

valid_end = s_sample <= s_sample(end) - arc_gap;
if any(valid_end)
    endpoint_clearance = min(hypot(sampled(1, valid_end) - sampled(1, end), ...
        sampled(2, valid_end) - sampled(2, end)));
else
    endpoint_clearance = inf;
end
end
