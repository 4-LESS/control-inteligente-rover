function [cfg, escena] = preparar_barrido(cfg, ruta, semilla)
%PREPARAR_BARRIDO El horizonte cubre también la velocidad más lenta.
cfg.simulacion.T_max = simulacion.horizonte_barrido(cfg, ruta.info.length);
escena = entorno.crear_entorno(ruta, semilla, cfg.planta, simulacion.numero_pasos(cfg.simulacion));
end
