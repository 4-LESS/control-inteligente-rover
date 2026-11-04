function [twist, beta, sigma, P_slip] = ...
    aplicar_deslizamiento(twist_in, mu_eff, slip, Fn_wheels, p, pitch, roll)
%APLICAR_DESLIZAMIENTO Perturba velocidades del chasis por fricción, inclinación y cargas.
%   [twist, beta, sigma, P_slip] = planta.aplicar_deslizamiento(twist_in, ...
%       mu_eff, slip, Fn_wheels, p, pitch, roll)
%
%   Entradas
%     twist_in   [vx; vy; w] del chasis según la odometría (marco cuerpo).
%     mu_eff     Fricción local del parche actual.
%     slip       Parámetros de deslizamiento (cfg_planta.slip).
%     Fn_wheels  Cargas normales por rueda (6x1) [N].
%     p          Parámetros físicos (masa, gravedad, etc.).
%     pitch      Inclinación longitudinal del chasis [rad] (opcional, 0 por defecto).
%     roll       Inclinación lateral del chasis [rad] (opcional, 0 por defecto).
%   Salidas
%     twist      Twist real tras el deslizamiento longitudinal, lateral y de guiñada.
%     beta       Ángulo de deslizamiento lateral [rad].
%     sigma      Demanda de fricción saturada en [0, 1).
%     P_slip     Potencia disipada por deslizamiento [W].
%
%   PERTENECE A LA PLANTA: el controlador no ve beta, sigma, pitch, roll ni Fn_wheels.
twist = twist_in;
beta = 0;
sigma = 0;
P_slip = 0;
if ~slip.enable
    return;
end
if nargin < 6 || isempty(pitch), pitch = 0; end
if nargin < 7 || isempty(roll),  roll = 0;  end

if isfield(slip, 'slope_lat_gain'),  k_lat  = slip.slope_lat_gain;  else, k_lat  = 0.40; end
if isfield(slip, 'slope_long_gain'), k_long = slip.slope_long_gain; else, k_long = 0.35; end
if isfield(slip, 'slope_vx_loss'),   k_vx   = slip.slope_vx_loss;   else, k_vx   = 0.15; end
if isfield(slip, 'load_imb_gain'),   k_imb  = slip.load_imb_gain;   else, k_imb  = 0.50; end

% Capacidad efectiva de tracción modulada por la carga normal total y su asimetría L/R
Fn_total = sum(Fn_wheels);
W_nom = max(p.masa * 9.81, eps);
Fn_left = sum(Fn_wheels([1, 3, 5]));
Fn_right = sum(Fn_wheels([2, 4, 6]));
imb_ratio = abs(Fn_left - Fn_right) / max(Fn_total, eps);
load_factor = (Fn_total / W_nom) * max(0.4, 1 - k_imb * imb_ratio);

% Demanda de aceleración en el círculo de fricción: centrífuga + gravedad en pendiente
lateral_accel = twist_in(1) * twist_in(3) + k_lat * 9.81 * sin(roll);
long_accel = k_long * 9.81 * sin(pitch);
total_accel = hypot(lateral_accel, long_accel);

mu_avail = max(mu_eff * load_factor, 0.02);
friction_demand = total_accel / (mu_avail * 9.81);
sigma = tanh(friction_demand / slip.r_ref);

if total_accel > 1e-12
    dir_lat = lateral_accel / total_accel;
else
    dir_lat = 0;
end
beta = -dir_lat * slip.beta_max * sigma;
vy_slip = abs(twist_in(1)) * tan(beta);

% Pérdida de avance en subida con deslizamiento, deriva lateral y pérdida de guiñada
vx_loss = k_vx * sigma * max(0, sin(pitch));
twist(1) = twist_in(1) * (1 - vx_loss);
twist(2) = twist_in(2) + vy_slip;
twist(3) = twist_in(3) * (1 - slip.yaw_loss * sigma);

if slip.count_energy
    v_slip_mag = hypot(vy_slip, twist_in(1) - twist(1));
    P_slip = Fn_total * mu_eff * ...
        tanh(v_slip_mag * 15) * v_slip_mag;
end
end
