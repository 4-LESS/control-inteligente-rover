function [ruta, seed] = intentar_ruta(cfg, base_seed, intento)
%INTENTAR_RUTA Misma secuencia de escenarios para la demo y el estudio.
% Devuelve [] solo si el generador agotó sus intentos para esta semilla.
seed = mod(base_seed + intento * 104729, 2^31 - 2) + 1;
rc = cfg.estadisticos.route;
rc.seed = seed;
try
    ruta = estadisticos.generar_ruta_semialeatoria( ...
        rc, cfg.simulacion.initial_pose, cfg.planta.p.R_min);
catch ME
    if ~strcmp(ME.identifier, 'Ruta:SinSolucion')
        rethrow(ME);
    end
    ruta = [];
end
end
