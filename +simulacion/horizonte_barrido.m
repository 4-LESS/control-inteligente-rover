function segundos = horizonte_barrido(cfg, longitud)
%HORIZONTE_BARRIDO Tiempo común para el barrido y la repetición animada.
velocidades = cfg.estadisticos.mc.pareto_s_max_list;
validateattributes(velocidades, {'numeric'}, {'vector','real','finite','positive','nonempty'});
validateattributes(longitud, {'numeric'}, {'scalar','real','finite','positive'});
segundos = max(cfg.simulacion.T_max, 2.80 * longitud / min(velocidades));
end
