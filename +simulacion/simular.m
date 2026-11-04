function H = simular(nombre, tipo, cfg, ruta, entorno)
%SIMULAR Lazo cerrado planta + controlador sobre una ruta.
%   H = simulacion.simular(nombre, tipo, cfg, ruta, entorno)
%
%   Entradas
%     nombre   Etiqueta de la simulación (para gráficos).
%     tipo     'geometrico' | 'fuzzy'.
%     cfg      Struct con .planta, .controlador y .simulacion.
%     ruta     estadisticos.generar_ruta_semialeatoria(...).
%     entorno  planta.crear_entorno(...); su gyro_noise debe tener al menos
%              simulacion.numero_pasos(cfg.simulacion) elementos.
%
%   Salida H: historial crudo (señales por paso, estados de planta y
%   resultados globales: reached, n_steps, elapsed_time, final_distance,
%   E_fight, E_util). Las métricas derivadas se calculan en
%   estadisticos.extraer_metricas(H).
%
%   Flujo por paso (única conexión entre los dos módulos):
%     pose real -> localizar_en_ruta -> y -> controlador.paso -> u
%     u -> planta.paso -> (pose', medidas) ; medidas -> y del paso siguiente
cs = cfg.simulacion;
dt = cs.dt;
N = simulacion.numero_pasos(cs);
N_path = size(ruta.path, 2);
if N_path < 2
    error('Simulacion:RutaCorta', 'La ruta debe contener al menos dos puntos.');
end
ds_path = hypot(ruta.path(1, 2) - ruta.path(1, 1), ...
    ruta.path(2, 2) - ruta.path(2, 1));
if numel(entorno.gyro_noise) < N
    error('Simulacion:EntornoCorto', ...
        'entorno.gyro_noise tiene menos de %d elementos.', N);
end

%% Historial
H.pose = nan(3, N + 1);
H.pose(:, 1) = cs.initial_pose(:);
fields_1d = {'e_d','e_th','v_cmd','w_cmd','eta_cmd','s_virtual','P_util', ...
    'P_fight','servo_error','steer_saturation','mu_lag','mu_icr', ...
    'mu_servo','mu_steer_rate','eta_raw','t_lead','mu_eff','beta_slip', ...
    'rho_est','mu_slip'};
for i = 1:numel(fields_1d)
    H.(fields_1d{i}) = nan(1, N);
end
H.P_wheel_fight = nan(6, N);
H.delta_real = nan(4, N); % Estado físico de la planta; solo diagnóstico.
H.wheel_pos_eff = nan(2, 6, N);
H.pitch_roll = nan(2, N);
H.wheel_articulation = nan(6, N);
H.delta_target = nan(4, N);
H.wheel_speed_real = nan(6, N);
H.twist_body = nan(3, N);
H.target_point = nan(2, N);
H.w_speed_rules = nan(4, N);

%% Inicialización de los dos módulos
estado = planta.inicializar(cs.initial_pose);
ctrl = controlador.crear(tipo, cfg.controlador, dt);
medidas = struct('w_odo', 0, 'w_gyro', 0);
idx_center = 1;
reached = false;
n_steps = 0;

%% Bucle de integración
for k = 1:N
    pose = estado.pose;

    [idx_center, e_d, e_th] = simulacion.localizar_en_ruta( ...
        pose, ruta, idx_center, cs.search_ahead);

    goal_distance = hypot(ruta.path(1, end) - pose(1), ruta.path(2, end) - pose(2));
    if goal_distance < cs.goal_tol
        reached = true;
        break;
    end

    % Canal planta -> controlador: errores de seguimiento y sensores.
    y.e_d = e_d;
    y.e_th = e_th;
    y.kappa = ruta.kappa(idx_center);
    y.d_vert = ruta.d_vert(idx_center);
    y.preview = struct('kappa', ruta.kappa, 'idx', idx_center, 'ds', ds_path);
    y.w_odo = medidas.w_odo;
    y.w_gyro = medidas.w_gyro;

    [u, ctrl] = controlador.paso(ctrl, y);
    [estado, medidas, dp] = planta.paso(estado, u, entorno, idx_center, k, ...
        cfg.planta, dt);

    %% Registro
    H.e_d(k) = e_d;
    H.e_th(k) = e_th;
    H.v_cmd(k) = u.v_cmd;
    H.w_cmd(k) = u.w_cmd;
    H.eta_cmd(k) = u.eta_cmd;
    H.s_virtual(k) = u.s_virtual;
    H.steer_saturation(k) = u.sat;
    H.delta_target(:, k) = u.delta_target;
    H.mu_lag(k) = u.diag.mu_lag;
    H.mu_icr(k) = u.diag.mu_icr;
    H.mu_servo(k) = u.diag.mu_servo;
    H.mu_steer_rate(k) = u.diag.mu_steer_rate;
    H.eta_raw(k) = u.diag.eta_raw;
    H.mu_slip(k) = u.diag.mu_slip;
    H.t_lead(k) = u.diag.t_lead;
    H.rho_est(k) = u.diag.rho;
    H.w_speed_rules(:, k) = u.diag.w_rules;

    H.P_util(k) = dp.P_util;
    H.P_fight(k) = dp.P_fight;
    H.P_wheel_fight(:, k) = dp.P_wheel_fight;
    H.servo_error(k) = dp.servo_error;
    H.delta_real(:, k) = dp.delta_actual;
    H.wheel_pos_eff(:, :, k) = dp.wheel_pos_eff;
    H.pitch_roll(:, k) = [dp.pitch; dp.roll];
    H.wheel_articulation(:, k) = dp.articulation;
    H.wheel_speed_real(:, k) = dp.v_wheels_real;
    H.twist_body(:, k) = dp.twist_body;
    H.mu_eff(k) = dp.mu_eff;
    H.beta_slip(k) = dp.beta_slip;
    H.target_point(:, k) = ruta.path(:, idx_center);

    H.pose(:, k + 1) = estado.pose;
    n_steps = k;

    if hypot(ruta.path(1, end) - estado.pose(1), ...
            ruta.path(2, end) - estado.pose(2)) < cs.goal_tol
        reached = true;
        break;
    end
end

%% Recorte
H.pose = H.pose(:, 1:n_steps + 1);
for i = 1:numel(fields_1d)
    name = fields_1d{i};
    values = H.(name);
    H.(name) = values(1:n_steps);
end
H.P_wheel_fight = H.P_wheel_fight(:, 1:n_steps);
H.delta_real = H.delta_real(:, 1:n_steps);
H.wheel_pos_eff = H.wheel_pos_eff(:, :, 1:n_steps);
H.pitch_roll = H.pitch_roll(:, 1:n_steps);
H.wheel_articulation = H.wheel_articulation(:, 1:n_steps);
H.delta_target = H.delta_target(:, 1:n_steps);
H.wheel_speed_real = H.wheel_speed_real(:, 1:n_steps);
H.twist_body = H.twist_body(:, 1:n_steps);
H.target_point = H.target_point(:, 1:n_steps);
H.w_speed_rules = H.w_speed_rules(:, 1:n_steps);

%% Resultados globales
H.dt = dt;
H.t_ctrl = (0:n_steps - 1) * dt;
H.t_pose = (0:n_steps) * dt;
H.E_fight = [0, cumsum(H.P_fight) * dt];
H.E_util = [0, cumsum(H.P_util) * dt];
H.name = nombre;
H.reached = reached;
H.n_steps = n_steps;
H.elapsed_time = n_steps * dt;
H.final_distance = norm(ruta.path(:, end) - H.pose(1:2, end));
end
