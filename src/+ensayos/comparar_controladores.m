function [H_ack, H_geom, H_fis, H_dual] = comparar_controladores(cfg, ruta, escena)
%COMPARAR_CONTROLADORES Ejecuta Dual-TSK solo cuando se solicita la cuarta salida.
H_ack = simulacion.simular('Double Ackermann', 'ackermann', cfg, ruta, escena);
H_geom = simulacion.simular('Geometric ICR', 'geometrico', cfg, ruta, escena);
H_fis = simulacion.simular('Triple Sugeno FIS', 'fuzzy_fis', cfg, ruta, escena);
if nargout == 4
    H_dual = simulacion.simular('Previous Dual-TSK', 'fuzzy', cfg, ruta, escena);
end
end
