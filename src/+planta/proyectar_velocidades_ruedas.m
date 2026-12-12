function [v_horizontal, cos_slope] = proyectar_velocidades_ruedas( ...
    v_surface, heading, delta_actual, terrain_grad)
%PROYECTAR_VELOCIDADES_RUEDAS Proyecta la velocidad de rodadura en XY.
%
% La pendiente se evalúa en la dirección REAL de cada rueda. Esta función
% pertenece a la planta: usa gradientes del terreno y ángulos físicos de los
% servos, que no se entregan al controlador.

wheel_angles = [delta_actual(1); delta_actual(2); 0; 0; ...
                delta_actual(3); delta_actual(4)];
wheel_heading = heading + wheel_angles;
direction_xy = [cos(wheel_heading)'; sin(wheel_heading)'];

slope_along_wheel = sum(terrain_grad .* direction_xy, 1)';
cos_slope = 1 ./ sqrt(1 + slope_along_wheel.^2);
v_horizontal = v_surface(:) .* cos_slope;
end
