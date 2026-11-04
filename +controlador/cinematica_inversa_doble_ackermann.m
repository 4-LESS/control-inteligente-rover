function [delta_target, v_wheels, steer_saturation] = ...
    cinematica_inversa_doble_ackermann(v, w, geo)
%CINEMATICA_INVERSA_DOBLE_ACKERMANN Geometría Doble Ackermann simétrica y tracción uniforme.
%   [delta_target, v_wheels, sat] = controlador.cinematica_inversa_doble_ackermann(v, w, geo)
%   - Asume semibatalla simétrica L_ack = (Lf + Lr)/2 y giro opuesto entre el
%     tren delantero y trasero: delta_RL = -delta_FL, delta_RR = -delta_FR.
%   - No optimiza velocidades diferenciales por radio de giro ni en las ruedas
%     centrales: comanda la misma velocidad lineal v en los 6 motores.
L_ack = 0.5 * (geo.Lf + geo.Lr);
W_c = geo.Wc;

if abs(v) < 1e-6
    kappa = 0;
else
    kappa = w / v;
end

% Ángulos Ackermann del tren delantero (izquierda y derecha)
denom_L = max(1 - kappa * W_c, 0.15);
denom_R = max(1 + kappa * W_c, 0.15);
alpha_FL = atan2(L_ack * kappa, denom_L);
alpha_FR = atan2(L_ack * kappa, denom_R);

% Simetría Doble Ackermann pura: tren trasero opuesto al delantero
alpha_raw = [alpha_FL; alpha_FR; -alpha_FL; -alpha_FR];
delta_target = min(max(alpha_raw, -geo.max_steer), geo.max_steer);
steer_saturation = max(abs(alpha_raw - delta_target));

% Tracción uniforme en las 6 ruedas (sin compensar radio de giro del centro/esquinas)
v_wheels = repmat(v, 6, 1);
end
