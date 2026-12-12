function resultados = ejecutar_demo(cfg)
%EJECUTAR_DEMO Comparación animada con una configuración opcional.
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
[cfg_best, escena] = entorno.preparar_barrido(cfg_best, best.ruta, best.seed);
[H_ack, H_geom, H_fis] = ensayos.comparar_controladores(cfg_best, best.ruta, escena);

visualizacion.animar_comparacion(H_geom, H_fis, best.ruta, cfg_best, escena, H_ack);
analisis.analizar_resultados(resultados, cfg.estadisticos.mc);
end
