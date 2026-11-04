function [estado, medidas, diag] = paso(estado, u, entorno, idx_ruta, k, cfg, dt)
%PASO Avanza la planta un intervalo dt con las órdenes del controlador.
%   [estado, medidas, diag] = planta.paso(estado, u, entorno, idx_ruta, k, cfg, dt)
%
%   Entradas
%     estado    Estado de la planta (planta.inicializar).
%     u         Órdenes del controlador: u.delta_target (4x1, ángulos de
%               servo deseados) y u.v_wheels (6x1, velocidad de rodadura).
%     entorno   planta.crear_entorno.
%     idx_ruta  Índice de la muestra de ruta más cercana. SOLO se usa para
%               leer el perfil de fricción mu_path, que está muestreado sobre
%               la ruta (acoplamiento conocido; ver README).
%     k         Índice del paso (para el ruido del giroscopio).
%     cfg       planta.configuracion().
%     dt        Paso de integración [s].
%
%   Salidas
%     estado    Estado siguiente (pose y ángulos físicos de servo).
%     medidas   ÚNICO canal planta -> controlador (además de la pose):
%                 w_odo   guiñada obtenida por odometría de ruedas [rad/s]
%                 w_gyro  guiñada medida por giroscopio con ruido [rad/s]
%     diag      Variables internas SOLO para registro/diagnóstico: servo_error,
%               delta_actual, wheel_pos_eff, pitch, roll, articulation,
%               v_wheels_real, twist_body, P_util, P_fight, P_wheel_fight,
%               mu_eff, beta_slip.
p = cfg.p;
wheel_pos = cfg.wheel_pos_local;
pose = estado.pose;
delta_target = u.delta_target(:);

%% Servos físicos con límite de velocidad
max_step = cfg.servo.max_speed * dt;
delta_actual = estado.delta_actual + ...
    max(min(delta_target - estado.delta_actual, max_step), -max_step);
servo_error = max(abs(delta_target - delta_actual));

% El motor sigue su consigna; la desalineación de dirección aparece como
% scrub al reconstruir el twist, no como pérdida artificial de velocidad.
v_wheels_real = u.v_wheels(:);

%% Contacto con el terreno y suspensión rocker-bogie
if isfield(estado, 'q_rb')
    q_rb_prev = estado.q_rb;
else
    q_rb_prev = [];
end
if entorno.terrain.enable
    [wheel_pos_eff, Fn_wheels, terrain_grad, pitch, roll, ~, articulation, q_rb] = ...
        planta.resolver_rocker_bogie(pose, wheel_pos, p, entorno.terrain, q_rb_prev);
    [v_wheels_horizontal, ~] = planta.proyectar_velocidades_ruedas( ...
        v_wheels_real, pose(3), delta_actual, terrain_grad);
else
    wheel_pos_eff = wheel_pos;
    Fn_wheels = p.Fn_rueda * ones(6, 1);
    pitch = 0;
    roll = 0;
    articulation = zeros(1, 6);
    q_rb = [];
    v_wheels_horizontal = v_wheels_real;
end

if cfg.slip.enable
    mu_eff = entorno.mu_path(min(idx_ruta, numel(entorno.mu_path)));
else
    mu_eff = p.mu_lat;
end
p_contact = p;
p_contact.mu_lat = mu_eff; % La fricción local afecta también el scrub lateral.

%% Cinemática real, scrub y deslizamiento
[twist_odo, P_util, P_fight, P_wheel_fight] = ...
    planta.evaluar_energia_y_pelea(delta_actual, v_wheels_horizontal, ...
    wheel_pos_eff, p_contact, Fn_wheels);
[twist_body, beta_slip, ~, P_slip] = ...
    planta.aplicar_deslizamiento(twist_odo, mu_eff, cfg.slip, Fn_wheels, p, pitch, roll);
P_fight = P_fight + P_slip;
P_wheel_fight = P_wheel_fight + ...
    P_slip * Fn_wheels / max(sum(Fn_wheels), eps);

%% Integración de la pose en el marco del cuerpo
R = [cos(pose(3)), -sin(pose(3)); sin(pose(3)), cos(pose(3))];
pose_next = pose;
pose_next(1:2) = pose(1:2) + R * twist_body(1:2) * dt;
pose_next(3) = pose(3) + twist_body(3) * dt;

estado.pose = pose_next;
estado.delta_actual = delta_actual;
estado.q_rb = q_rb;

%% Sensores entregados al controlador
medidas.w_odo = twist_odo(3);
medidas.w_gyro = twist_body(3) + entorno.gyro_noise(k);

%% Diagnóstico (no realimentar)
diag.servo_error = servo_error;
diag.delta_actual = delta_actual;
diag.wheel_pos_eff = wheel_pos_eff;
diag.pitch = pitch;
diag.roll = roll;
diag.articulation = articulation(:);
diag.v_wheels_real = v_wheels_real;
diag.twist_body = twist_body;
diag.P_util = P_util;
diag.P_fight = P_fight;
diag.P_wheel_fight = P_wheel_fight;
diag.mu_eff = mu_eff;
diag.beta_slip = beta_slip;
end
