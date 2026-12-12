function cfg = parametros_simulacion()
%CONFIGURACION Parámetros del lazo cerrado y de la animación.
%   cfg = config.parametros_simulacion()
%
%     dt            Paso de integración y periodo de control [s].
%     T_max         Tiempo máximo de simulación [s] (los llamadores lo amplían
%                   según la longitud de la ruta).
%     goal_tol      Distancia a la meta para dar la ruta por completada [m].
%     search_ahead  Ventana (muestras) de búsqueda del punto de ruta más cercano.
%     initial_pose  Pose inicial [x; y; yaw].
%     quiet         Suprime advertencias informativas.
%     animation_*   Salto de cuadros y pausa de la animación.
cfg.dt = 0.06;
cfg.T_max = 38.0;
cfg.goal_tol = 0.14;
cfg.search_ahead = 25;
cfg.initial_pose = [0; 0; 0];
cfg.quiet = true;
cfg.animation_stride = 2;
cfg.animation_pause = 0.012;
end
