function res = main(modo, varargin)
%MAIN Ejecuta una etapa de la entrega. Por defecto usa la ruta 11.
startup;
if nargin == 0, modo = 'ruta'; end
switch modo
    case 'ruta'
        res = simular_fis_estandar(varargin{:});
    case 'estudio'
        res = ejecutar_estudio_completo_fis(varargin{:});
    case 'demo'
        res = rover(varargin{:});
    case 'plano'
        res = ensayos_transitorios_plano(varargin{:});
    case 'presentacion'
        exportar_assets_presentacion();
        res = [];
    otherwise
        error('Rover:Modo', 'Modo desconocido. Usa ruta, estudio, demo, plano o presentacion.');
end
end
