function [delta_target, v_wheels, steer_saturation] = ...
    cinematica_inversa_icr_unica(v, w, geo, delta_previous)
%CINEMATICA_INVERSA_ICR_UNICA Calcula dirección de ruedas y velocidades.
%   [delta_target, v_wheels, sat] = controlador.cinematica_inversa_icr_unica(v, w, geo, delta_previous)
% geo es config.parametros_controlador(...).geometria: geometría NOMINAL (hoja de
% datos), campos wheel_pos_local (2x6) y max_steer. Nunca la geometría efectiva.
% delta_previous es el último comando enviado, no una lectura de sensores.
delta_target = delta_previous(:);
v_wheels = zeros(6, 1);
steer_saturation = 0;
idx_servo = [1 2 3 4];
idx_wheel = [1 2 5 6];

for i = 1:6
    x_i = geo.wheel_pos_local(1, i);
    y_i = geo.wheel_pos_local(2, i);
    vx_i = v - w * y_i;
    vy_i = w * x_i;

    if i == 3 || i == 4
        v_wheels(i) = vx_i;
        continue;
    end

    j = find(idx_wheel == i, 1, 'first');
    speed_i = hypot(vx_i, vy_i);
    if speed_i < 1e-9
        v_wheels(i) = 0;
        continue;
    end

    alpha = atan2(vy_i, vx_i);
    if alpha > pi/2
        alpha = alpha - pi;
    elseif alpha < -pi/2
        alpha = alpha + pi;
    end
    alpha_limited = util.limitar(alpha, -geo.max_steer, geo.max_steer);
    steer_saturation = max(steer_saturation, abs(alpha - alpha_limited));
    delta_target(idx_servo(j)) = alpha_limited;
    v_wheels(i) = vx_i * cos(alpha_limited) + vy_i * sin(alpha_limited);
end
end
