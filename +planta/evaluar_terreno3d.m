
function Z = evaluar_terreno3d(X, Y, terrain)
%EVALUAR_TERRENO3D Evalua la altura del terreno gaussiano.
%
% Compatible con:
%   - Terrenos nuevos: gaussianas elipticas y orientables.
%   - Terrenos antiguos: gaussianas radiales.
%
% X, Y: matrices de coordenadas generadas con meshgrid.
% Z: matriz de alturas.

if ~isequal(size(X), size(Y))
    error('Terreno:Dimensiones', ...
        'Las matrices X e Y deben tener las mismas dimensiones.');
end

Z = zeros(size(X));

% Terreno desactivado o sin perturbaciones
if ~isfield(terrain, 'enable') || ...
        ~terrain.enable || ...
        isempty(terrain.amps)
    return;
end

n_bumps = numel(terrain.amps);

% Verificar si se trata del nuevo modelo eliptico
is_elliptic = all(isfield(terrain, ...
    {'sigma_long', 'sigma_lat', 'theta'}));

if ~is_elliptic && ~isfield(terrain, 'sigmas')
    error('Terreno:Campos', ...
        'Faltan campos de dispersion para evaluar el terreno.');
end

for k = 1:n_bumps

    dx = X - terrain.centers(1,k);
    dy = Y - terrain.centers(2,k);

    if is_elliptic

        % Orientacion de la perturbacion
        c = cos(terrain.theta(k));
        s = sin(terrain.theta(k));

        % Coordenadas locales
        u = c .* dx + s .* dy;
        v = -s .* dx + c .* dy;

        % Gaussianas elipticas
        sl = terrain.sigma_long(k);
        st = terrain.sigma_lat(k);

        exponent = -0.5 * ( ...
            (u ./ sl).^2 + ...
            (v ./ st).^2);

    else

        % Compatibilidad con terrenos antiguos
        sigma = terrain.sigmas(k);

        exponent = -(dx.^2 + dy.^2) ./ ...
            (2 * sigma^2);

    end

    % Acumular altura de cada perturbacion
    Z = Z + terrain.amps(k) .* exp(exponent);

end
end

