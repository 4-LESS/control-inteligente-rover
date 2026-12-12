function res = main(modo, varargin)
%MAIN Ejecuta una etapa de la entrega. Por defecto usa la ruta 11.
startup;
if nargin == 0, modo = 'ruta'; end
switch modo
    case 'ruta'
        res = ejecutar_ruta(varargin{:});
    case 'estudio'
        res = ejecutar_estudio(varargin{:});
    case 'demo'
        res = ejecutar_demo(varargin{:});
    case 'plano'
        res = ejecutar_plano(varargin{:});
    case 'presentacion'
        exportar_presentacion(varargin{:});
        res = [];
    otherwise
        error('Rover:Modo', 'Modo desconocido. Usa ruta, estudio, demo, plano o presentacion.');
end
end
