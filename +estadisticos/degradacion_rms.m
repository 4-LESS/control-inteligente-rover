function [mu, ci] = degradacion_rms(delta_cm, tipo)
%DEGRADACION_RMS Cambio pareado del RMS en cm para las 25 rutas del estudio.
validateattributes(delta_cm, {'double'}, {'vector','numel',25,'finite','real'});
switch tipo
    case 'geometrico'
        seed = 9911;
    case 'fuzzy_fis'
        seed = 9912;
    otherwise
        error('Estudio:Controlador', 'Controlador sin comparación pareada: %s', tipo);
end
[mu, ci] = estadisticos.bootstrap_media_ic(delta_cm, 2000, seed);
end
