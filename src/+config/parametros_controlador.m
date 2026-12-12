function cfg = parametros_controlador(geometria)
%CONFIGURACION Parámetros del CONTROLADOR (Ackermann, geométrico, Triple FIS y Dual-TSK).
%   cfg = config.parametros_controlador(geometria)
%
%   geometria  Salida de planta.geometria_nominal: hoja de datos del rover.
%              Es lo único que el controlador sabe de la planta.
%
%   Campos de cfg
%     geometria  Copia de la geometría nominal recibida.
%     cmd_blend  Filtro de primer orden sobre las consignas (v, w), en (0, 1].
%     gc         Controlador geométrico ICR (ell, s_max, s_min, d_b, L_la, g).
%     fc         Fuzzy ICR Dual-TSK (ganancias, preview, supervisor, slip).
%
%   Para estudiar desajuste de modelo (p. ej. servo más lento de lo supuesto)
%   modifique cfg.geometria.max_servo_speed después de crear la configuración.
cfg.geometria = geometria;
cfg.cmd_blend = 0.30;

%% Línea base: Doble Ackermann puro (velocidad constante y 6 ruedas a igual velocidad)
ac.v_ref = 0.36;
ac.L_la = 0.70;
ac.k_steer = 1.40;

%% Controlador geométrico
gc.ell = geometria.R_min;
gc.s_max = 0.45;
gc.s_min = 0.15;
gc.d_b = 0.60;
gc.L_la = 0.70;
gc.g = 6.0;

%% Fuzzy ICR Dual-TSK
fc.L_la = 0.70;
fc.g_heading_small = 5.3108;
fc.g_heading_large = 5.8419;
fc.g_lateral_small = 6.8894;
fc.g_lateral_large = 9.0093;
fc.heading_error_scale = 0.15;
fc.lateral_error_scale = 0.12;

fc.d_brake = 0.32;
fc.s_near = 0.28;
fc.s_cruise = 0.45;

fc.icr_change_scale = deg2rad(5.0);
fc.servo_error_scale = deg2rad(1.0);
fc.steer_change_scale = deg2rad(3.0);
fc.lambda_icr = 0.012;
fc.lambda_servo = 0.025;
fc.lambda_steer_rate = 0.025;
fc.servo_speed_penalty = 0.03;

% Preview de curvatura (desactivado: igualdad de condiciones frente al geométrico)
fc.use_preview = false;
fc.t_lead_min = 0.12;
fc.t_lead_max = 0.38;
fc.lead_eta_scale = deg2rad(8);
fc.lead_servo_scale = deg2rad(3);

% Supervisor difuso de velocidad
fc.use_speed_supervisor = true;
fc.s_fast = 0.58;
fc.s_mid = 0.48;
fc.s_curve = 0.48;
fc.s_slow = 0.38;
fc.speed_horizon = 0.0;
fc.curve_eta_scale = deg2rad(32);
fc.stress_servo_scale = deg2rad(8.0);
fc.sat_scale = deg2rad(4.0);

% Adaptación al deslizamiento
fc.use_slip_adaptation = true;
fc.slip_filter = 0.08;
fc.slip_w_min = 0.10;
fc.slip_ratio_rate = 0.20;
fc.slip_decay = 0.04;
fc.slip_loss_scale = 0.22;
fc.slip_ff_gain = 0.65;
fc.slip_lat_boost = 0.30;
fc.slip_lead_weight = 0.50;

%% Fuzzy ICR Dual-TSK Calibrado (Algoritmo Genético)
fc_ga = fc;
fc_ga.L_la = 0.6600;
fc_ga.g_heading_small = 5.6000;
fc_ga.g_heading_large = 6.4000;
fc_ga.g_lateral_small = 7.5000;
fc_ga.g_lateral_large = 9.8000;
fc_ga.heading_error_scale = 0.1400;
fc_ga.lateral_error_scale = 0.1100;
fc_ga.d_brake = 0.3400;
fc_ga.s_near = 0.2700;
fc_ga.s_fast = 0.5800;
fc_ga.s_mid = 0.4800;
fc_ga.s_curve = 0.4600;
fc_ga.s_slow = 0.3650;
fc_ga.slip_loss_scale = 0.1900;
fc_ga.slip_ff_gain = 0.7000;
fc_ga.slip_lat_boost = 0.2200;
fc_ga.lambda_servo = 0.0420;
fc_ga.lambda_steer_rate = 0.0420;
fc_ga.servo_speed_penalty = 0.0350;

cfg.ac = ac;
cfg.gc = gc;
cfg.fc = fc;
cfg.fc_ga = fc_ga;
end
