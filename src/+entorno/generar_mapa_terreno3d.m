
function terrain = generar_mapa_terreno3d(path_world, seed, tcfg)
%GENERAR_MAPA_TERRENO3D Genera perturbaciones gaussianas asimetricas.
%   terrain = entorno.generar_mapa_terreno3d(path_world, seed, tcfg)
%   Montículos gaussianos elípticos distribuidos alrededor de la ruta.
%   Si tcfg.enable es falso devuelve entorno.terreno_plano().

stream = RandStream('mt19937ar', ...
    'Seed', double(mod(seed + 15485863, 2^31 - 2)));

n_bumps = tcfg.n_bumps;
n_path = size(path_world, 2);

if ~tcfg.enable || n_bumps == 0
    terrain = entorno.terreno_plano();
    return;
end

% Seleccionar posiciones sobre la trayectoria
idx = randi(stream, n_path, 1, n_bumps);

% Orientacion local de la trayectoria
for k = 1:n_bumps

    i = idx(k);

    i_prev = max(1, i-1);
    i_next = min(n_path, i+1);

    tangent = path_world(:, i_next) - path_world(:, i_prev);
    tangent = tangent / (norm(tangent) + eps);

    % Vector perpendicular a la trayectoria
    normal = [-tangent(2); tangent(1)];

    % Desplazamiento longitudinal y lateral
    offset_long = 1.2 * (2*rand(stream)-1);
    offset_lat = 1.5 * (2*rand(stream)-1);

    terrain.centers(:,k) = path_world(:,i) + ...
        offset_long*tangent + offset_lat*normal;

    % Amplitud positiva o negativa
    terrain.amps(k) = tcfg.amp_max * ...
        (2*rand(stream)-1);

    % Extensiones diferentes en cada direccion
    terrain.sigma_long(k) = ...
        tcfg.sigma_range(1) + ...
        diff(tcfg.sigma_range)*rand(stream);

    terrain.sigma_lat(k) = ...
        0.4 + 0.8*rand(stream);

    % Orientacion del monticulo
    terrain.theta(k) = atan2(tangent(2), tangent(1));

end

terrain.enable = true;
end
