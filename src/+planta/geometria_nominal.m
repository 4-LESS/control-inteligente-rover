function geo = geometria_nominal(cfg)
%GEOMETRIA_NOMINAL Datos del rover que se entregan al diseñador del controlador.
%   geo = planta.geometria_nominal(cfg_planta)
%
%   Es el ÚNICO canal de parámetros planta -> controlador. Contiene solo lo
%   que figuraría en una hoja de datos: dimensiones nominales, límite de
%   dirección y velocidad máxima del servo. No incluye masa, fricción,
%   suspensión, terreno ni ruido.
%
%   Campos: Lf, Lr, Wc, Wm, max_steer, R_min, max_servo_speed,
%           wheel_pos_local (2x6, geometría nominal).
p = cfg.p;
geo.Lf = p.Lf;
geo.Lr = p.Lr;
geo.Wc = p.Wc;
geo.Wm = p.Wm;
geo.max_steer = p.max_steer;
geo.R_min = p.R_min;
geo.max_servo_speed = cfg.servo.max_speed;
geo.wheel_pos_local = cfg.wheel_pos_local;
end
