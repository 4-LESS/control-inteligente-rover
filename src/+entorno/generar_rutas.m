function [rutas, semillas, intentos] = generar_rutas(cfg, semilla_base, cantidad)
%GENERAR_RUTAS Fija la muestra antes de simular para mantener el orden en parfor.
rutas = cell(cantidad, 1);
semillas = zeros(cantidad, 1);
intentos = 0;
n = 0;
while n < cantidad && intentos < cfg.estadisticos.mc.max_route_attempts
    intentos = intentos + 1;
    [ruta, semilla] = entorno.intentar_ruta(cfg, semilla_base, intentos);
    if isempty(ruta), continue; end
    n = n + 1;
    rutas{n} = ruta;
    semillas(n) = semilla;
end
rutas = rutas(1:n);
semillas = semillas(1:n);
end
