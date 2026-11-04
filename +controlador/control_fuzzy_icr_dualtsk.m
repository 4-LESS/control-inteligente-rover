function [v, w, dbg, state] = control_fuzzy_icr_dualtsk( ...
    e_d, e_th, kappa_p, d_vert, gc, fc, state, geo, prev)
%CONTROL_FUZZY_ICR_DUALTSK Reglas Dual-TSK, preview y adaptación al slip.
%   [v, w, dbg, state] = controlador.control_fuzzy_icr_dualtsk(e_d, e_th, ...
%       kappa_p, d_vert, gc, fc, state, geo, prev)
%   Lo invoca controlador.paso; no se llama directamente desde la simulación.
%   geo: geometría nominal. prev: struct(kappa, idx, ds) con la curvatura de ruta.
% No recibe alturas, posiciones efectivas de ruedas ni ángulos reales de servo.
% state.delta_est es una predicción open-loop basada en comandos anteriores.

%% Estimación de pérdida de guiñada a partir de odometría y giroscopio
if fc.use_slip_adaptation
    a = fc.slip_filter;
    state.w_odo_f = (1 - a) * state.w_odo_f + a * state.w_odo_meas;
    state.w_gyro_f = (1 - a) * state.w_gyro_f + a * state.w_gyro_meas;
    if abs(state.w_odo_f) > fc.slip_w_min
        ratio_new = util.limitar(state.w_gyro_f / state.w_odo_f, 0.4, 1.1);
        state.ratio_f = state.ratio_f + fc.slip_ratio_rate * (ratio_new - state.ratio_f);
    else
        state.ratio_f = state.ratio_f + fc.slip_decay * (1 - state.ratio_f);
    end
    rho_est = state.ratio_f;
    mu_slip = util.smoothstep((1 - rho_est) / fc.slip_loss_scale);
else
    rho_est = 1;
    mu_slip = 0;
end

%% Preview de curvatura
s_ref = max(state.s_prev, fc.s_near);
eta_now = atan(gc.ell * kappa_p);
if fc.use_preview
    kappa_far = kappa_adelante(prev, fc.t_lead_max * s_ref);
    d_eta_ahead = abs(atan(gc.ell * kappa_far) - eta_now);
    mu_ahead = util.smoothstep(d_eta_ahead / fc.lead_eta_scale);
    mu_lag_in = util.smoothstep(state.servo_lag / fc.lead_servo_scale);
    mu_lead = 1 - (1 - mu_ahead) * (1 - mu_lag_in) * ...
        (1 - fc.slip_lead_weight * mu_slip);
    t_lead = fc.t_lead_min + (fc.t_lead_max - fc.t_lead_min) * mu_lead;
    kappa_ff = kappa_adelante(prev, t_lead * s_ref);
else
    mu_lead = 0;
    t_lead = 0;
    kappa_ff = kappa_p;
end
kappa_ff = kappa_ff * (1 + fc.slip_ff_gain * (1 / max(rho_est, 0.5) - 1));
eta_ff = atan(gc.ell * kappa_ff);

%% Membresías de error y ganancias interpoladas
 e_lateral = atan(e_d / fc.L_la);
mu_heading_large = 1 - exp(-(abs(e_th) / fc.heading_error_scale)^2);
mu_heading_small = 1 - mu_heading_large;
mu_lateral_large = 1 - exp(-(abs(e_lateral) / fc.lateral_error_scale)^2);
mu_lateral_small = 1 - mu_lateral_large;

g_heading = mu_heading_small * fc.g_heading_small + ...
    mu_heading_large * fc.g_heading_large;
g_lateral = mu_lateral_small * fc.g_lateral_small + ...
    mu_lateral_large * fc.g_lateral_large;
g_lateral = g_lateral * (1 + fc.slip_lat_boost * mu_slip);
eta_raw = util.limitar( ...
    eta_ff - g_heading * e_th - g_lateral * e_lateral, -pi/2, pi/2);

%% Predicción de esfuerzo de servo y regularización de ICR
[delta_preview, ~, sat_pred] = controlador.cinematica_inversa_icr_unica( ...
    cos(eta_raw), sin(eta_raw) / gc.ell, geo, state.delta_target_prev);
% Predicción open-loop del estado de los servos: no es una medición.
% state.delta_est se actualiza desde los comandos y el modelo del actuador.
servo_lag_pred = sqrt(mean((delta_preview(:) - state.delta_est(:)).^2));
steer_change_pred = sqrt(mean((delta_preview(:) - state.delta_target_prev(:)).^2));

d_eta = abs(eta_raw - state.eta_prev);
mu_icr = util.smoothstep(d_eta / fc.icr_change_scale);
mu_servo = util.smoothstep(servo_lag_pred / fc.servo_error_scale);
mu_steer_rate = util.smoothstep(steer_change_pred / fc.steer_change_scale);
urgency = max(mu_heading_large, mu_lateral_large);
regularization_context = 0.15 + 0.85 * (1 - urgency);
lambda_total = regularization_context * (fc.lambda_icr * mu_icr + ...
    fc.lambda_servo * mu_servo + fc.lambda_steer_rate * mu_steer_rate);
eta = state.eta_prev + (eta_raw - state.eta_prev) / (1 + lambda_total);
eta = util.limitar(eta, -pi/2, pi/2);

%% Supervisor de velocidad Dual-TSK
x_d = util.limitar(max(0, d_vert) / fc.d_brake, 0, 1);
if fc.use_speed_supervisor
    if fc.use_preview && fc.speed_horizon > 0
        n_horizon = max(1, round(fc.speed_horizon / prev.ds));
        idx_horizon = prev.idx:min(numel(prev.kappa), prev.idx + n_horizon);
        eta_peak = max(abs(atan(gc.ell * prev.kappa(idx_horizon))));
    else
        eta_peak = abs(eta_now);
    end
    mu_curve = util.smoothstep(eta_peak / fc.curve_eta_scale);
    mu_servo_speed = util.smoothstep(servo_lag_pred / fc.stress_servo_scale);
    mu_sat = util.smoothstep(sat_pred / fc.sat_scale);
    mu_stress = 1 - (1 - urgency) * (1 - mu_servo_speed) * (1 - mu_sat);

    w1 = (1 - mu_curve) * (1 - mu_stress);
    w2 = (1 - mu_curve) * mu_stress;
    w3 = mu_curve * (1 - mu_stress) * (1 - mu_slip);
    w4 = mu_curve * (mu_stress + (1 - mu_stress) * mu_slip);
    w_rules = [w1; w2; w3; w4];
    s_fuzzy = w1 * fc.s_fast + w2 * fc.s_mid + ...
        w3 * fc.s_curve + w4 * fc.s_slow;
    s_base = fc.s_near + (s_fuzzy - fc.s_near) * sqrt(x_d);
else
    mu_curve = 0;
    mu_stress = 0;
    w_rules = [1; 0; 0; 0];
    s_fuzzy = fc.s_cruise;
    s_base = fc.s_near + (fc.s_cruise - fc.s_near) * sqrt(x_d);
end

servo_speed_factor = 1 - fc.servo_speed_penalty * mu_servo * (1 - urgency);
s = s_base * servo_speed_factor;
v = s * cos(eta);
w = s * sin(eta) / gc.ell;
state.eta_prev = eta;
state.s_prev = s;

dbg = struct('eta', eta, 'eta_raw', eta_raw, 'eta_ff', eta_ff, 's', s, ...
    'e_lateral', e_lateral, 'g_heading', g_heading, 'g_lateral', g_lateral, ...
    'mu_lag', mu_servo, 'mu_icr', mu_icr, 'mu_servo', mu_servo, ...
    'mu_steer_rate', mu_steer_rate, 'servo_lag_pred', servo_lag_pred, ...
    'steer_change_pred', steer_change_pred, 'lambda_total', lambda_total, ...
    't_lead', t_lead, 'mu_lead', mu_lead, 'mu_curve', mu_curve, ...
    'mu_stress', mu_stress, 's_fuzzy', s_fuzzy, 'mu_slip', mu_slip, ...
    'rho', rho_est, 'w_rules', w_rules);
end

function k = kappa_adelante(prev, distance)
n = numel(prev.kappa);
pos = min(prev.idx + max(0, distance) / prev.ds, n);
i0 = max(1, floor(pos));
i1 = min(n, i0 + 1);
frac = pos - i0;
k = (1 - frac) * prev.kappa(i0) + frac * prev.kappa(i1);
end
