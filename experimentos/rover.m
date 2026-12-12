function resultados = rover(cfg)
%ROVER Comparación animada con una configuración opcional.
if nargin == 0, cfg = crear_configuracion(); end
resultados = ensayos.ejecutar_monte_carlo(cfg);

if resultados.n_rutas == 0
    error('MonteCarlo:SinRutas', ...
        'No se pudo generar ninguna ruta válida. Revisa cfg.estadisticos.route.');
end

% Repetición del mejor caso comparativo con los 3 controladores
best = resultados.best;
cfg_best = cfg;
cfg_best.simulacion.quiet = false;
cfg_best.simulacion.T_max = simulacion.horizonte_barrido(cfg, best.ruta.info.length);
escena = entorno.crear_entorno(best.ruta, best.seed, cfg_best.planta, ...
    simulacion.numero_pasos(cfg_best.simulacion));

H_ack = simulacion.simular('Doble Ackermann Base', 'ackermann', ...
    cfg_best, best.ruta, escena);
H_geom = simulacion.simular('Geométrico ICR', 'geometrico', ...
    cfg_best, best.ruta, escena);
H_fis = simulacion.simular('Triple Sugeno FIS', 'fuzzy_fis', ...
    cfg_best, best.ruta, escena);

visualizacion.animar_comparacion(H_geom, H_fis, best.ruta, cfg_best, escena, [], H_ack);
analisis.analizar_resultados(resultados, cfg.estadisticos.mc);
end
