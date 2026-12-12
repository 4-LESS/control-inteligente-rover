function [ruta, escena, cfg] = preparar_ruta(cfg, seed)
%PREPARAR_RUTA Escenario individual con horizonte basado en la velocidad nominal.
route_cfg = cfg.estadisticos.route;
route_cfg.seed = seed;
ruta = entorno.generar_ruta_semialeatoria(route_cfg, cfg.simulacion.initial_pose, cfg.planta.p.R_min);
cfg.simulacion.T_max = max(cfg.simulacion.T_max, ...
    2.60 * ruta.info.length / max(cfg.controlador.gc.s_max, eps));
escena = entorno.crear_entorno(ruta, seed, cfg.planta, simulacion.numero_pasos(cfg.simulacion));
end
