function n = numero_pasos(cfg_sim)
%NUMERO_PASOS Número máximo de pasos de una simulación.
%   n = simulacion.numero_pasos(cfg.simulacion)  ->  ceil(T_max / dt)
n = ceil(cfg_sim.T_max / cfg_sim.dt);
end
