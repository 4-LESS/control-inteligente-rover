function [servo_lag_pred, steer_change_pred, sat_pred, d_eta] = predecir_servos(eta_raw, gc, geo, state)
%PREDECIR_SERVOS Estima el esfuerzo usando el modelo interno de los actuadores.
[delta_preview, ~, sat_pred] = controlador.cinematica_inversa_icr_unica( ...
    cos(eta_raw), sin(eta_raw) / gc.ell, geo, state.delta_target_prev);
servo_lag_pred    = sqrt(mean((delta_preview(:) - state.delta_est(:)).^2));
steer_change_pred = sqrt(mean((delta_preview(:) - state.delta_target_prev(:)).^2));
d_eta             = abs(eta_raw - state.eta_prev);

end
