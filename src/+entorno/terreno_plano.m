function terrain = terreno_plano()
%TERRENO_PLANO Mapa de terreno desactivado (sin relieve).
%   terrain = entorno.terreno_plano()
%   Con terrain.enable = false la planta omite suspensión, pitch/roll,
%   proyección XY y redistribución de normales.
terrain.centers = zeros(2, 0);
terrain.amps = zeros(1, 0);
terrain.sigma_long = zeros(1, 0);
terrain.sigma_lat = zeros(1, 0);
terrain.theta = zeros(1, 0);
terrain.enable = false;
end
