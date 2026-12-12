%% Comprueba que la validación de GA use el Dual-TSK y el ensayo común use FIS.
root = fileparts(fileparts(mfilename('fullpath')));
addpath(root);
startup;
cfg = crear_configuracion();
cfg.simulacion.quiet = true;
opc = struct('N', 1, 'seed', 20260501, 'progress_every', 1, ...
    'max_route_attempts', 20, 'bootstrap_replicates', 100);
fis = ensayos.ejecutar_experimento_terreno(cfg, opc);
opc.tipo_fuzzy = 'fuzzy';
dual = ensayos.ejecutar_experimento_terreno(cfg, opc);
assert(fis.n_routes == 1 && dual.n_routes == 1);
assert(isequal(fis.route_seeds, dual.route_seeds));
assert(isequaln(fis.G_3d, dual.G_3d));
assert(strcmp(fis.tipo_fuzzy, 'fuzzy_fis') && strcmp(dual.tipo_fuzzy, 'fuzzy'));
assert(~isequaln(fis.F_3d, dual.F_3d));
disp('OK: variantes de control sobre una misma ruta.');
