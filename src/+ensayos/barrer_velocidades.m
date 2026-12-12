function [metricas, nominal] = barrer_velocidades(cfg, ruta, escena)
%BARRER_VELOCIDADES Evalúa el CIR geométrico y reutiliza la corrida nominal.
velocidades = cfg.estadisticos.mc.pareto_s_max_list;
metricas = nan(1, 19, numel(velocidades));
nominal = [];
variante = cfg;
for i = 1:numel(velocidades)
    variante.controlador.gc.s_max = velocidades(i);
    H = simulacion.simular('Geometric ICR', 'geometrico', variante, ruta, escena);
    metricas(1,:,i) = analisis.extraer_metricas_estudio(H, H.dt);
    if abs(velocidades(i) - cfg.controlador.gc.s_max) < 1e-9
        nominal = H;
    end
end
if nargout > 1 && isempty(nominal)
    nominal = simulacion.simular('Geometric ICR', 'geometrico', cfg, ruta, escena);
end
end
