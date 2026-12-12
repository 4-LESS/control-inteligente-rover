function cfg = parametros_planta()
%CONFIGURACION Parámetros de la PLANTA: rover, actuadores, contacto y sensores.
%   cfg = config.parametros_planta()
%
%   Campos de cfg
%     p                Parámetros físicos del rover (geometría, masa, fricción...).
%     wheel_pos_local  Posiciones nominales de las ruedas (2x6) [m].
%                      Orden: FL, FR, ML, MR, RL, RR.
%     servo.max_speed  Velocidad máxima REAL de los servos de dirección [rad/s].
%     slip             Modelo de deslizamiento y rango de fricción de los parches.
%     terrain3d        Parámetros del generador de relieve gaussiano.
%     sensores         Ruido de los sensores que la planta entrega al controlador.
%
%   Nada de lo que hay aquí se entrega al controlador salvo lo que expone
%   planta.geometria_nominal (la "hoja de datos" del rover).

%% Geometría y parámetros físicos
p.Lf = 0.35; p.Lr = 0.35;
p.Wc = 0.25; p.Wm = 0.29;
p.w_len = 0.14; p.w_wid = 0.08;
p.r_w = p.w_len / 2; % Radio de rueda [m] (Perseverance escala 1/4)
p.max_steer = deg2rad(54);
p.R_min = p.Wc + max(p.Lf, p.Lr) / tan(p.max_steer);

p.masa = 12.0;
p.h_pivote = 0.18; % Altura del pivote del balancín sobre los centros de rueda [m]
p.h_bogie = 0.09;  % Altura del pivote del bogie sobre los centros de rueda [m]
p.x_pivote = 0.0;  % Posición longitudinal del pivote del balancín en el chasis [m]
p.x_bogie = -p.Lr / 2; % Posición longitudinal nominal del pivote del bogie [m]
p.h_cg = 0.24;
p.Fn_rueda = p.masa * 9.81 / 6;

% Parámetros desde CAD por lado (Perseverance escala 1/4, origen del chasis en el eje diferencial)
p.rb.r_w = p.r_w;
p.rb.P_L = [p.x_pivote;  p.Wc; 0];
p.rb.P_R = [p.x_pivote; -p.Wc; 0];
p.rb.r_F_L = [p.Lf - p.x_pivote; 0; -p.h_pivote];
p.rb.r_F_R = [p.Lf - p.x_pivote; 0; -p.h_pivote];
p.rb.r_B_L = [p.x_bogie - p.x_pivote; 0; -(p.h_pivote - p.h_bogie)];
p.rb.r_B_R = [p.x_bogie - p.x_pivote; 0; -(p.h_pivote - p.h_bogie)];
p.rb.r_M_L = [0 - p.x_bogie;  (p.Wm - p.Wc); -p.h_bogie];
p.rb.r_M_R = [0 - p.x_bogie; -(p.Wm - p.Wc); -p.h_bogie];
p.rb.r_R_L = [-p.Lr - p.x_bogie; 0; -p.h_bogie];
p.rb.r_R_R = [-p.Lr - p.x_bogie; 0; -p.h_bogie];
p.mu_roll = 0.08;
p.mu_lat = 0.65;
p.k_long = 85.0;
p.R_armadura = 1.8;
p.kt_motor = 0.12;

% Orden: FL, FR, ML, MR, RL, RR.
wheels = [ p.Lf,  p.Lf,    0,     0, -p.Lr, -p.Lr;
           p.Wc, -p.Wc, p.Wm, -p.Wm,  p.Wc, -p.Wc ];

%% Actuadores de dirección
servo.max_speed = deg2rad(85);

%% Modelo de deslizamiento
slip.enable = true;
slip.beta_max = deg2rad(20);
slip.r_ref = 0.08;
slip.yaw_loss = 0.25;
slip.mu_range = [0.08, 0.50];
slip.patch_len_range = [0.8, 2.0];
slip.smooth_len = 0.30;
slip.count_energy = true;
slip.slope_lat_gain = 0.40;  % Acoplamiento de inclinación lateral g*sin(roll)
slip.slope_long_gain = 0.35; % Acoplamiento de pendiente longitudinal g*sin(pitch)
slip.slope_vx_loss = 0.15;   % Pérdida de avance longitudinal en pendiente con slip
slip.load_imb_gain = 0.50;   % Penalización de tracción por asimetría de fuerzas Fn

%% Terreno: amp_max limita la amplitud de cada gaussiana, no la suma total.
terrain3d.enable = true;
terrain3d.amp_max = 0.16;
terrain3d.n_bumps = 30;
terrain3d.sigma_range = [0.15, 0.40];

%% Sensores
sensores.gyro_noise_std = 0.01; % [rad/s]

cfg.p = p;
cfg.wheel_pos_local = wheels;
cfg.servo = servo;
cfg.slip = slip;
cfg.terrain3d = terrain3d;
cfg.sensores = sensores;
end
