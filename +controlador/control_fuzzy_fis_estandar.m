function [v, w, dbg, state] = control_fuzzy_fis_estandar( ...
    e_d, e_th, kappa_p, d_vert, gc, fc, state, geo)
%CONTROL_FUZZY_FIS_ESTANDAR Controlador Dual-TSK implementado con sugfis estandar.
%   [v, w, dbg, state] = controlador.control_fuzzy_fis_estandar( ...
%       e_d, e_th, kappa_p, d_vert, gc, fc, state, geo)
%
%   Evalua explicitamente los tres objetos Sugeno (MATLAB Fuzzy Logic Toolbox):
%     1) FIS-1 (fis_steering)       : ganancias (g_heading, g_lateral, k_ff_mult)
%     2) FIS-2 (fis_regularization) : amortiguamiento dinamico del ICR (lambda)
%     3) FIS-3 (fis_speed)          : supervisor de velocidad longitudinal (s_fuzzy)
%
%   Mantiene el mismo contrato ciego a la planta que el controlador analitico.

%% 1) Estimador sensorial de perdida de guinada (odometria vs giroscopio)
if fc.use_slip_adaptation
    a = fc.slip_filter;
    state.w_odo_f  = (1 - a) * state.w_odo_f  + a * state.w_odo_meas;
    state.w_gyro_f = (1 - a) * state.w_gyro_f + a * state.w_gyro_meas;
    if abs(state.w_odo_f) > fc.slip_w_min
        ratio_new = util.limitar(state.w_gyro_f / state.w_odo_f, 0.4, 1.1);
        state.ratio_f = state.ratio_f + fc.slip_ratio_rate * (ratio_new - state.ratio_f);
    else
        state.ratio_f = state.ratio_f + fc.slip_decay * (1 - state.ratio_f);
    end
    rho_est = state.ratio_f;
else
    rho_est = 1.0;
end

slip_index = util.limitar(1 - rho_est, 0, 0.6);
e_lateral  = atan(e_d / fc.L_la);

%% 2) FIS-1: Ganancias adaptativas de direccion y compensacion de deslizamiento
in_fis1 = [ ...
    util.limitar(abs(e_th),      0, 0.6), ...
    util.limitar(abs(e_lateral), 0, 0.6), ...
    slip_index ...
];
out_fis1  = evalfis(state.fis_bundle.fis_steering, in_fis1);
g_heading = out_fis1(1);
g_lateral = out_fis1(2);
k_ff_mult = out_fis1(3);

% Limite fisico del angulo ICR para mantener el CIR fuera del ancho de via
% (|v/w| > Wc <=> |eta| < atan(ell / Wc) ~= 63.6 deg), evitando el salto
% discontinuo de 108 deg (-54 -> +54 deg) en las ruedas interiores.
eta_max = min(deg2rad(60), 0.94 * atan(gc.ell / max(geo.Wc, 1e-3)));

kappa_ff = kappa_p * k_ff_mult;
eta_ff   = atan(gc.ell * kappa_ff);
eta_raw  = util.limitar( ...
    eta_ff - g_heading * e_th - g_lateral * e_lateral, -eta_max, eta_max);

%% 3) Prediccion open-loop de esfuerzo de servos y FIS-2 (Regularizacion ICR)
[delta_preview, ~, sat_pred] = controlador.cinematica_inversa_icr_unica( ...
    cos(eta_raw), sin(eta_raw) / gc.ell, geo, state.delta_target_prev);
servo_lag_pred    = sqrt(mean((delta_preview(:) - state.delta_est(:)).^2));
steer_change_pred = sqrt(mean((delta_preview(:) - state.delta_target_prev(:)).^2));
d_eta             = abs(eta_raw - state.eta_prev);

% Urgencia normalizada de error en [0, 1]
mu_h_large = evalmf(state.fis_bundle.fis_steering.Inputs(1).MembershipFunctions(2), ...
    util.limitar(abs(e_th), 0, 0.6));
mu_l_large = evalmf(state.fis_bundle.fis_steering.Inputs(2).MembershipFunctions(2), ...
    util.limitar(abs(e_lateral), 0, 0.6));
urgency = max(mu_h_large, mu_l_large);

in_fis2 = [ ...
    util.limitar(d_eta,          0, 0.30), ...
    util.limitar(servo_lag_pred, 0, 0.15), ...
    util.limitar(urgency,        0, 1.0) ...
];
lambda_total = evalfis(state.fis_bundle.fis_regularization, in_fis2);

eta = state.eta_prev + (eta_raw - state.eta_prev) / (1 + lambda_total);
eta = util.limitar(eta, -eta_max, eta_max);

%% 4) FIS-3: Supervisor de velocidad longitudinal
eta_now        = atan(gc.ell * kappa_p);
eta_peak       = abs(eta_now);
mu_servo_speed = util.smoothstep(servo_lag_pred / fc.stress_servo_scale);
mu_sat         = util.smoothstep(sat_pred / fc.sat_scale);
mu_stress      = 1 - (1 - urgency) * (1 - mu_servo_speed) * (1 - mu_sat);

in_fis3 = [ ...
    util.limitar(eta_peak,  0, 1.0), ...
    util.limitar(mu_stress, 0, 1.0), ...
    slip_index ...
];
s_fuzzy = evalfis(state.fis_bundle.fis_speed, in_fis3);

% Frenado terminal por proximidad a curva/meta y penalizacion por lag de servo
x_d    = util.limitar(max(0, d_vert) / fc.d_brake, 0, 1);
s_base = fc.s_near + (s_fuzzy - fc.s_near) * sqrt(x_d);

mu_servo = evalmf(state.fis_bundle.fis_regularization.Inputs(2).MembershipFunctions(2), ...
    util.limitar(servo_lag_pred, 0, 0.15));
servo_speed_factor = 1 - fc.servo_speed_penalty * mu_servo * (1 - urgency);
s = s_base * servo_speed_factor;

v = s * cos(eta);
w = s * sin(eta) / gc.ell;

state.eta_prev = eta;
state.s_prev   = s;

%% 5) Diagnosticos compatibles con simulacion.simular
mu_slip  = evalmf(state.fis_bundle.fis_steering.Inputs(3).MembershipFunctions(2), slip_index);
mu_curve = evalmf(state.fis_bundle.fis_speed.Inputs(1).MembershipFunctions(2), ...
    util.limitar(eta_peak, 0, 1.0));
mu_icr   = evalmf(state.fis_bundle.fis_regularization.Inputs(1).MembershipFunctions(2), ...
    util.limitar(d_eta, 0, 0.30));
mu_steer = util.smoothstep(steer_change_pred / fc.steer_change_scale);

% Pesos agrupados equivalentes [R1..R4] para registro en historial H
w1 = (1 - mu_curve) * (1 - mu_stress);
w2 = (1 - mu_curve) * mu_stress;
w3 = mu_curve * (1 - mu_stress) * (1 - mu_slip);
w4 = mu_curve * (mu_stress + (1 - mu_stress) * mu_slip);

dbg = struct('eta', eta, 'eta_raw', eta_raw, 'eta_ff', eta_ff, 's', s, ...
    'e_lateral', e_lateral, 'g_heading', g_heading, 'g_lateral', g_lateral, ...
    'k_ff_mult', k_ff_mult, 'mu_lag', mu_servo, 'mu_icr', mu_icr, ...
    'mu_servo', mu_servo, 'mu_steer_rate', mu_steer, ...
    'servo_lag_pred', servo_lag_pred, 'steer_change_pred', steer_change_pred, ...
    'lambda_total', lambda_total, 't_lead', 0, 'mu_lead', 0, ...
    'mu_curve', mu_curve, 'mu_stress', mu_stress, 's_fuzzy', s_fuzzy, ...
    'mu_slip', mu_slip, 'rho', rho_est, 'w_rules', [w1; w2; w3; w4]);
end
