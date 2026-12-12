function fig = crear_figura(ancho, alto, fuente, grosor)
%CREAR_FIGURA Estilo local para exportar sin alterar la sesión de MATLAB.
fig = figure('Position', [60 60 ancho alto], 'Color', 'w', 'Visible', 'off');
set(fig, 'DefaultAxesFontName', fuente, 'DefaultAxesFontSize', 10, ...
    'DefaultLineLineWidth', grosor);
end
