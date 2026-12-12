function mu_stress = esfuerzo_normalizado(urgency, servo_lag_pred, sat_pred, fc)
mu_servo_speed = util.smoothstep(servo_lag_pred / fc.stress_servo_scale);
mu_sat         = util.smoothstep(sat_pred / fc.sat_scale);
mu_stress      = 1 - (1 - urgency) * (1 - mu_servo_speed) * (1 - mu_sat);

end
