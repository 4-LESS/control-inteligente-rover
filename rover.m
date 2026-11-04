%% ROVER - VERSIÓN 3: Doble Ackermann vs Geométrico ICR vs Fuzzy Base vs Fuzzy Calibrado (GA)
% Controladores ciegos a la altura del terreno y a la articulación.
% Flujo: crear_configuracion -> estadisticos.ejecutar_monte_carlo ->
%        repetición del mejor caso con los 4 controladores -> animación ->
%        análisis estadístico y frente de Pareto.
clear; clc; close all;
root_dir = fileparts(mfilename('fullpath'));
addpath(root_dir);

cfg = crear_configuracion();

% Si existe un archivo entrenado por GA en resultados/, usar su calibración óptima
ga_file = fullfile(root_dir, 'resultados', 'entrenamiento_fuzzy_ga.mat');
if exist(ga_file, 'file')
    datos_ga = load(ga_file, 'res_ga');
    if isfield(datos_ga, 'res_ga') && isfield(datos_ga.res_ga, 'best_fc')
        % Conserva fc_ga de configuracion.m salvo que el usuario haya re-entrenado
        fprintf('Nota: configuración Fuzzy Calibrado (GA) activa.\n');
    end
end

resultados = estadisticos.ejecutar_monte_carlo(cfg);

if resultados.n_rutas == 0
    error('MonteCarlo:SinRutas', ...
        'No se pudo generar ninguna ruta válida. Revisa cfg.estadisticos.route.');
end

% Repetición del mejor caso comparativo con los 4 controladores
best = resultados.best;
cfg_best = cfg;
cfg_best.simulacion.quiet = false;
cfg_best.simulacion.T_max = max(cfg.simulacion.T_max, ...
    2.50 * best.ruta.info.length / max(cfg.controlador.gc.s_max, eps));
entorno = planta.crear_entorno(best.ruta, best.seed, cfg_best.planta, ...
    simulacion.numero_pasos(cfg_best.simulacion));

cfg_best_ga = cfg_best;
cfg_best_ga.controlador.fc = cfg_best.controlador.fc_ga;

H_ack = simulacion.simular('Doble Ackermann Base', 'ackermann', ...
    cfg_best, best.ruta, entorno);
H_geom = simulacion.simular('Geométrico ICR', 'geometrico', ...
    cfg_best, best.ruta, entorno);
H_fuzzy = simulacion.simular('Fuzzy Base', 'fuzzy', ...
    cfg_best, best.ruta, entorno);
H_fuzzy_ga = simulacion.simular('Fuzzy Calibrado (GA)', 'fuzzy', ...
    cfg_best_ga, best.ruta, entorno);

simulacion.animar_comparacion(H_geom, H_fuzzy, best.ruta, cfg_best, entorno, H_fuzzy_ga, H_ack);
estadisticos.analizar_resultados(resultados, cfg.estadisticos.mc);
