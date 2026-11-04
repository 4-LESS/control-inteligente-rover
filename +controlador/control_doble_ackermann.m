function [v, w, dbg] = control_doble_ackermann(e_d, e_th, kappa_p, ac, geo)
%CONTROL_DOBLE_ACKERMANN Seguidor de línea básico con Doble Ackermann puro.
%   [v, w, dbg] = controlador.control_doble_ackermann(e_d, e_th, kappa_p, ac, geo)
%   Línea base ("desde cero") sin métodos de control inteligente, sin frenado
%   predictivo ni proyección esférica del CIR:
%     - Velocidad longitudinal constante v = ac.v_ref.
%     - Ley geométrica tipo Stanley sobre el ángulo virtual de dirección central.
L_ack = 0.5 * (geo.Lf + geo.Lr);
delta_ff = atan(L_ack * kappa_p);
e_comp = -(e_th + atan(e_d / ac.L_la));
delta_c = util.limitar(delta_ff + ac.k_steer * e_comp, -geo.max_steer, geo.max_steer);

v = ac.v_ref;
kappa_cmd = tan(delta_c) / max(L_ack, 1e-6);
w = v * kappa_cmd;

eta = atan2(geo.R_min * w, max(v, 1e-6));
dbg = struct('eta', eta, 's', hypot(v, geo.R_min * w), 'e_comp', e_comp, ...
    'delta_c', delta_c);
end
