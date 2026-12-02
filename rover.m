%% ROVER - RAMA FIS-ESTANDAR: Doble Ackermann vs Geométrico ICR vs Triple Sugeno FIS
% Controladores ciegos a la altura del terreno y a la articulación.
% Flujo: crear_configuracion -> estadisticos.ejecutar_monte_carlo ->
%        repetición del mejor caso con los 3 controladores -> animación ->
%        análisis estadístico y frente de Pareto.
clear; clc; close all;
root_dir = fileparts(mfilename('fullpath'));
addpath(root_dir);

cfg = crear_configuracion();

resultados = estadisticos.ejecutar_monte_carlo(cfg);

if resultados.n_rutas == 0
    error('MonteCarlo:SinRutas', ...
        'No se pudo generar ninguna ruta válida. Revisa cfg.estadisticos.route.');
end

% Repetición del mejor caso comparativo con los 3 controladores
best = resultados.best;
cfg_best = cfg;
cfg_best.simulacion.quiet = false;
cfg_best.simulacion.T_max = max(cfg.simulacion.T_max, ...
    2.50 * best.ruta.info.length / max(cfg.controlador.gc.s_max, eps));
entorno = planta.crear_entorno(best.ruta, best.seed, cfg_best.planta, ...
    simulacion.numero_pasos(cfg_best.simulacion));

H_ack = simulacion.simular('Doble Ackermann Base', 'ackermann', ...
    cfg_best, best.ruta, entorno);
H_geom = simulacion.simular('Geométrico ICR', 'geometrico', ...
    cfg_best, best.ruta, entorno);
H_fis = simulacion.simular('Triple Sugeno FIS', 'fuzzy_fis', ...
    cfg_best, best.ruta, entorno);

simulacion.animar_comparacion(H_geom, H_fis, best.ruta, cfg_best, entorno, [], H_ack);
estadisticos.analizar_resultados(resultados, cfg.estadisticos.mc);
