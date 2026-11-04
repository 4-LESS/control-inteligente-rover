function [twist, P_util, P_fight_total, P_wheel_fight] = ...
    evaluar_energia_y_pelea(delta, wheel_speeds_cmd, wheel_pos, p, Fn_wheels)
%EVALUAR_ENERGIA_Y_PELEA Estima twist, pérdidas de rodadura y scrub longitudinal/lateral.
%   [twist, P_util, P_fight_total, P_wheel_fight] = ...
%       planta.evaluar_energia_y_pelea(delta, wheel_speeds_cmd, wheel_pos, p, Fn_wheels)
%
%   Entradas
%     delta             Ángulos físicos de servo [FL; FR; RL; RR] (4x1) [rad].
%     wheel_speeds_cmd  Velocidad de rodadura horizontal por rueda (6x1) [m/s].
%     wheel_pos         Posiciones EFECTIVAS de las ruedas (2x6) [m].
%     p                 Parámetros físicos (mu_roll, mu_lat, k_long, kt_motor...).
%     Fn_wheels         Cargas normales (6x1) [N]; opcional.
%   Salidas
%     twist             Twist [vx; vy; w] por mínimos cuadrados (odometría).
%     P_util            Potencia por rodadura [W].
%     P_fight_total     Potencia perdida por "pelea" entre ruedas [W].
%     P_wheel_fight     Idem por rueda (6x1).
if nargin < 5 || isempty(Fn_wheels)
    Fn_wheels = p.Fn_rueda * ones(6, 1);
end

wheel_angles = [delta(1); delta(2); 0; 0; delta(3); delta(4)];
w_fn = Fn_wheels(:) / max(mean(Fn_wheels), eps);
A = zeros(12, 3);
b = zeros(12, 1);
for i = 1:6
    row = 2*i - 1;
    wi = sqrt(max(w_fn(i), 0));
    A(row, :) = wi * [1, 0, -wheel_pos(2, i)];
    A(row + 1, :) = wi * [0, 1, wheel_pos(1, i)];
    b(row) = wi * wheel_speeds_cmd(i) * cos(wheel_angles(i));
    b(row + 1) = wi * wheel_speeds_cmd(i) * sin(wheel_angles(i));
end
twist = A \ b;
P_util = 0;
P_wheel_fight = zeros(6, 1);
fn_nom = max(p.Fn_rueda, eps);

for i = 1:6
    vx = twist(1) - twist(3) * wheel_pos(2, i);
    vy = twist(2) + twist(3) * wheel_pos(1, i);
    v_long = vx * cos(wheel_angles(i)) + vy * sin(wheel_angles(i));
    v_lat = -vx * sin(wheel_angles(i)) + vy * cos(wheel_angles(i));

    P_util = P_util + Fn_wheels(i) * p.mu_roll * abs(v_long);
    F_lat = Fn_wheels(i) * p.mu_lat * tanh(abs(v_lat) * 15);
    P_lat = F_lat * abs(v_lat);

    delta_v_long = wheel_speeds_cmd(i) - v_long;
    F_fight_long = p.k_long * (Fn_wheels(i) / fn_nom) * abs(delta_v_long);
    I_extra = F_fight_long * p.kt_motor;
    P_long = F_fight_long * abs(delta_v_long) + I_extra^2 * p.R_armadura;
    P_wheel_fight(i) = P_lat + P_long;
end
P_fight_total = sum(P_wheel_fight);
end
