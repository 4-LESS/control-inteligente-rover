function ctrl = crear(tipo, cfg, dt)
%CREAR Instancia un controlador con su estado interno inicial.
%   ctrl = controlador.crear(tipo, cfg, dt)
%
%   tipo  'ackermann' | 'geometrico' | 'fuzzy' | 'fuzzy_fis'.
%   cfg   config.parametros_controlador(geometria) (se puede modificar antes,
%         p. ej. cfg.gc.s_max para el barrido de velocidad).
%   dt    Periodo de control [s].
%
%   Uso en lazo: [u, ctrl] = controlador.paso(ctrl, y).
tipo = lower(tipo);
if ~any(strcmp(tipo, {'ackermann', 'geometrico', 'fuzzy', 'fuzzy_fis'}))
    error('Controlador:Tipo', 'Tipo de controlador desconocido: %s', tipo);
end
st.v_cmd = 0;
st.w_cmd = 0;
st.eta_prev = 0;
st.servo_lag = 0;
st.delta_target_prev = zeros(4, 1);
% Estimador open-loop de los servos: se alimenta SOLO de comandos previos.
st.delta_est = zeros(4, 1);
st.s_prev = cfg.fc.s_near;
st.w_odo_meas = 0;
st.w_gyro_meas = 0;
st.w_odo_f = 0;
st.w_gyro_f = 0;
st.ratio_f = 1;
if strcmp(tipo, 'fuzzy_fis')
    st.fis_bundle = controlador.fis.crear_fis_estandar(cfg.fc);
end

ctrl.tipo = tipo;
ctrl.cfg = cfg;
ctrl.dt = dt;
ctrl.estado = st;
end
