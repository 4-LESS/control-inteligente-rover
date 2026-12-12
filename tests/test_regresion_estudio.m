%% Regenera las 25 rutas y compara con la referencia versionada.
root = fileparts(fileparts(mfilename('fullpath')));
addpath(root);
ref = load(fullfile(root, 'resultados', 'resultados_triple_fis_25rutas.mat'), 'res');
nuevo = main('estudio', false);
for clave = fieldnames(ref.res)'
    nombre = clave{1};
    esperado = ref.res.(nombre);
    obtenido = nuevo.(nombre);
    if isstruct(esperado)
        assert(isequaln(esperado, obtenido), 'Cambió la tabla de la ruta 11.');
    elseif islogical(esperado)
        assert(isequal(esperado, obtenido), 'Cambió la máscara %s.', nombre);
    else
        assert(isequal(size(esperado), size(obtenido)), 'Dimensiones de %s.', nombre);
        assert(all(esperado == obtenido | (isnan(esperado) & isnan(obtenido)) | ...
            abs(esperado - obtenido) < 1e-9, 'all'), 'Cambió %s.', nombre);
    end
end
disp('OK: estudio reproducido frente al MAT de referencia.');
