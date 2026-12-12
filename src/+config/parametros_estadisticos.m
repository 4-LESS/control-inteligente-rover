function cfg = parametros_estadisticos(geometria)
%CONFIGURACION Parámetros del experimento estadístico (Monte Carlo y rutas).
%   cfg = config.parametros_estadisticos(geometria)
%
%   geometria  planta.geometria_nominal(...); solo se usa R_min para validar
%              que el generador de rutas pueda producir giros realizables.
%
%   cfg.mc
%     N, progress_every, max_route_attempts, seed ('shuffle' o entero),
%     pareto_tolerance, pareto_s_max_list (barrido de s_max del geométrico),
%     score_weights / score_names (11 métricas de coste de la puntuación).
%   cfg.route
%     Parámetros del generador entorno.generar_ruta_semialeatoria.

%% Monte Carlo y barrido de s_max
mc.N = 25;
mc.progress_every = 5;
mc.max_route_attempts = 20 * mc.N;
mc.seed = 'shuffle';
mc.pareto_tolerance = 0.03;
mc.pareto_s_max_list = [0.30, 0.35, 0.40, 0.45, 0.55];
mc.score_weights = [0.18 0.15 0.10 0.07 0.08 0.17 0.05 0.05 0.05 0.05 0.05];
mc.score_names = {'Tiempo','Error lateral RMS','Error lateral max', ...
    'Error rumbo RMS','Error servo RMS','Energía por metro', ...
    'Saturación max','Saturación RMS','Muestras saturadas', ...
    'Variación ICR','Variación orden servo'};

%% Generador de rutas
route.seed = 1;
route.ds = 0.04;
route.turn_count_range = [3, 4];
route.radius_range = [0.72, 1.25];
route.turn_angle_deg_range = [50, 112];
route.straight_range = [0.85, 1.55];
route.start_straight_range = [1.25, 1.85];
route.end_straight_range = [1.25, 1.85];
route.curvature_ramp_length = 0.48;
route.length_range = [8.0, 12.5];
route.max_extent = 5.5;
route.min_self_clearance = 0.42;
route.self_check_spacing = 0.20;
route.self_check_arc_gap = 0.95;
route.max_attempts = 250;

%% Validaciones
assert(mc.N > 0 && mc.N == floor(mc.N), 'mc.N debe ser un entero positivo.');
assert(~isempty(mc.pareto_s_max_list), 'El barrido Pareto está vacío.');
assert(all(mc.pareto_s_max_list > 0), 'Todos los s_max deben ser positivos.');
assert(route.radius_range(2) > max(route.radius_range(1), geometria.R_min + 0.18), ...
    'El intervalo de radios no permite generar giros válidos.');

cfg.mc = mc;
cfg.route = route;
end
