function [v, w, s, state] = aplicar_frenado(eta, s_fuzzy, d_vert, mu_servo, urgency, gc, fc, state)
%APLICAR_FRENADO Modula la velocidad por distancia y retraso del servo.
x_d    = util.limitar(max(0, d_vert) / fc.d_brake, 0, 1);
s_base = fc.s_near + (s_fuzzy - fc.s_near) * sqrt(x_d);

servo_speed_factor = 1 - fc.servo_speed_penalty * mu_servo * (1 - urgency);
s = s_base * servo_speed_factor;

v = s * cos(eta);
w = s * sin(eta) / gc.ell;

state.eta_prev = eta;
state.s_prev   = s;

end
