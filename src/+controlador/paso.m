function [u, ctrl] = paso(ctrl, y)
%PASO Un ciclo de control: de errores y medidas a órdenes de actuadores.
%   [u, ctrl] = controlador.paso(ctrl, y)
%
%   Entrada y (todo lo que el controlador puede saber)
%     e_d      Error lateral respecto de la ruta [m].
%     e_th     Error de rumbo [rad].
%     kappa    Curvatura de la ruta en el punto de referencia [1/m].
%     d_vert   Distancia al próximo evento de curvatura [m].
%     preview  struct(kappa, idx, ds): curvatura de toda la ruta e índice actual.
%     w_odo    Guiñada por odometría medida en el ciclo anterior [rad/s].
%     w_gyro   Guiñada por giroscopio medida en el ciclo anterior [rad/s].
%
%   Salida u
%     delta_target  Ángulos de servo deseados [FL; FR; RL; RR] (4x1) [rad].
%     v_wheels      Velocidad de rodadura deseada por rueda (6x1) [m/s].
%     v_cmd, w_cmd  Consignas filtradas del chasis.
%     eta_cmd       Ángulo del ICR comandado [rad].
%     s_virtual     Velocidad virtual del controlador [m/s].
%     sat           Saturación de dirección en la cinemática inversa [rad].
%     diag          Señales internas para registro (mu_*, eta_raw, t_lead,
%                   rho, w_rules). Valores neutros si el controlador no las usa.
%
%   Este módulo NO accede a la planta: no ve alturas, posiciones efectivas de
%   ruedas ni ángulos físicos de servo.
cfg = ctrl.cfg;
gc = cfg.gc;
fc = cfg.fc;
geo = cfg.geometria;
st = ctrl.estado;

st.w_odo_meas = y.w_odo;
st.w_gyro_meas = y.w_gyro;

switch ctrl.tipo
    case 'ackermann'
        [v_target, w_target, dbg] = controlador.control_doble_ackermann( ...
            y.e_d, y.e_th, y.kappa, cfg.ac, geo);
    case 'geometrico'
        [v_target, w_target, dbg] = controlador.control_geometrico( ...
            y.e_d, y.e_th, y.kappa, y.d_vert, gc);
    case 'fuzzy'
        [v_target, w_target, dbg, st] = historico.control_fuzzy_icr_dualtsk( ...
            y.e_d, y.e_th, y.kappa, y.d_vert, gc, fc, st, geo, y.preview);
    case 'fuzzy_fis'
        [v_target, w_target, dbg, st] = controlador.fis.control_fuzzy_fis_estandar( ...
            y.e_d, y.e_th, y.kappa, y.d_vert, gc, fc, st, geo);
end

% Filtro de consignas.
st.v_cmd = (1 - cfg.cmd_blend) * st.v_cmd + cfg.cmd_blend * v_target;
st.w_cmd = (1 - cfg.cmd_blend) * st.w_cmd + cfg.cmd_blend * w_target;
eta_cmd = atan2(gc.ell * st.w_cmd, st.v_cmd);
st.eta_prev = eta_cmd;

% Cinemática inversa de dirección y velocidades de rueda.
if strcmp(ctrl.tipo, 'ackermann')
    [delta_target, v_wheels, sat] = controlador.cinematica_inversa_doble_ackermann( ...
        st.v_cmd, st.w_cmd, geo);
else
    [delta_target, v_wheels, sat] = controlador.cinematica_inversa_icr_unica( ...
        st.v_cmd, st.w_cmd, geo, st.delta_target_prev);
end

% Modelo open-loop del servo (no es una medición).
max_step = geo.max_servo_speed * ctrl.dt;
st.delta_est = st.delta_est + ...
    max(min(delta_target - st.delta_est, max_step), -max_step);
st.delta_target_prev = delta_target(:);
st.servo_lag = sqrt(mean((delta_target(:) - st.delta_est(:)).^2));

u.delta_target = delta_target(:);
u.v_wheels = v_wheels(:);
u.v_cmd = st.v_cmd;
u.w_cmd = st.w_cmd;
u.eta_cmd = eta_cmd;
u.s_virtual = dbg.s;
u.sat = sat;

if isfield(dbg, 'mu_lag')
    d.mu_lag = dbg.mu_lag;
    d.mu_icr = dbg.mu_icr;
    d.mu_servo = dbg.mu_servo;
    d.mu_steer_rate = dbg.mu_steer_rate;
    d.eta_raw = dbg.eta_raw;
    d.mu_slip = dbg.mu_slip;
    d.w_rules = dbg.w_rules(:);
else
    d.mu_lag = 0;
    d.mu_icr = 0;
    d.mu_servo = 0;
    d.mu_steer_rate = 0;
    d.eta_raw = eta_cmd;
    d.mu_slip = 0;
    d.w_rules = [1; 0; 0; 0];
end
if isfield(dbg, 't_lead'), d.t_lead = dbg.t_lead; else, d.t_lead = 0; end
if isfield(dbg, 'rho'), d.rho = dbg.rho; else, d.rho = 1; end
u.diag = d;

ctrl.estado = st;
end
