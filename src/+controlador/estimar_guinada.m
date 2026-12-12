function [rho_est, state] = estimar_guinada(fc, state)
%ESTIMAR_GUINADA Filtra la relación entre giroscopio y odometría.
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

end
