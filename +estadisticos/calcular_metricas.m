function M = calcular_metricas(H)
%CALCULAR_METRICAS Métricas derivadas de un historial de simulación.
%   M = estadisticos.calcular_metricas(H)
%   H es la salida de simulacion.simular. Devuelve un struct con
%   path_length, rms_lateral, max_lateral, rms_heading_deg, rms_servo_deg,
%   energy_fight, energy_util, energy_per_meter, mean_fight_power,
%   max/rms_steer_saturation_deg, saturated_samples_pct,
%   icr_rate_rms_deg_s y steer_command_rate_rms_deg_s.
dt = H.dt;
M.path_length = sum(hypot(diff(H.pose(1, :)), diff(H.pose(2, :))));
M.rms_lateral = util.calcular_rms(H.e_d);
M.max_lateral = util.calcular_max_abs(H.e_d);
M.rms_heading_deg = rad2deg(util.calcular_rms(H.e_th));
M.rms_servo_deg = rad2deg(util.calcular_rms(H.servo_error));
M.energy_fight = sum(H.P_fight, 'omitnan') * dt;
M.energy_util = sum(H.P_util, 'omitnan') * dt;
M.energy_per_meter = M.energy_fight / max(M.path_length, eps);
M.mean_fight_power = util.calcular_media(H.P_fight);
M.max_steer_saturation_deg = rad2deg(util.calcular_max_abs(H.steer_saturation));
M.rms_steer_saturation_deg = rad2deg(util.calcular_rms(H.steer_saturation));
M.saturated_samples_pct = 100 * mean(H.steer_saturation > deg2rad(0.5), 'omitnan');

if H.n_steps > 1
    M.icr_rate_rms_deg_s = rad2deg(util.calcular_rms(diff(H.eta_cmd) / dt));
    steering_diff = diff(H.delta_target, 1, 2) / dt;
    steering_rate = sqrt(mean(steering_diff.^2, 1));
    M.steer_command_rate_rms_deg_s = rad2deg(util.calcular_rms(steering_rate));
else
    M.icr_rate_rms_deg_s = 0;
    M.steer_command_rate_rms_deg_s = 0;
end
end
