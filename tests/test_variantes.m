%% Controladores de la ruta individual y consistencia del barrido exploratorio.
root = fileparts(fileparts(mfilename('fullpath')));
addpath(root);
datos = load(fullfile(root,'resultados','resultados_triple_fis_25rutas.mat'),'res');
ref = datos.res;
r = main('ruta', 11, false);
H = {r.H_ack, r.H_geom, r.H_fuzzy, r.H_fis};
for i = 1:numel(H)
    assert(abs(H{i}.elapsed_time - ref.single_tbl(i).time) < 1e-9);
    assert(max(abs(analisis.energia_por_rueda(H{i}) - ref.single_tbl(i).e_wheels)) < 1e-9);
end
assert(~isequal(r.H_fis.e_d, r.H_fuzzy.e_d));
cfg = crear_configuracion();
cfg.estadisticos.mc.seed = 20260501;
cfg.estadisticos.mc.N = 2;
mc = ensayos.ejecutar_monte_carlo(cfg);
assert(isequal(mc.route_seeds, ref.seeds_mc(1:2)));
assert(max(abs(mc.G_pareto - ref.G_pareto3d(1:2,1:16,:)), [], 'all') < 1e-9);
assert(max(abs(mc.F - ref.FIS_3d(1:2,1:16)), [], 'all') < 1e-9);
assert(isequal(analisis.frente_pareto([2 3; 1 4; 3 5; 2 3]), [1 4; 2 3; 2 3]));
disp('OK: ruta individual, barrido compartido y frente de Pareto.');
