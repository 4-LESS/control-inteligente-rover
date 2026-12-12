function res = ejecutar_estudio(con_figuras)
%EJECUTAR_ESTUDIO Estudio de simulacion para Triple Sugeno FIS.
%   Ejecuta:
%     1) Corrida directa 3D (seed = 11) con metricas RMS, Max, IAE, ISE, ITAE,
%        ITSE, esfuerzos mecanicos por rueda y potencia pico (Dual-TSK vs Triple FIS).
%     2) Banco Monte Carlo de 25 rutas 3D (semilla fija 20260501) comparando:
%        Double Ackermann, barrido Geometrico ICR (5 velocidades),
%        Previous Analytical Dual-TSK ('fuzzy') y Triple Sugeno FIS ('fuzzy_fis').
%     3) Experimento pareado Terreno Plano vs 3D (mismas 25 rutas) con Bootstrap 95%.
%   Usa false para guardar únicamente el MAT en build/.
if nargin == 0, con_figuras = true; end
out = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'build');
if ~isfolder(out), mkdir(out); end
cfg = crear_configuracion();
cfg.simulacion.quiet = true;
dt = cfg.simulacion.dt;

seed_single = 11;
[ruta11, ent11, cfg11] = entorno.preparar_ruta(cfg, seed_single);
[H_ack, H_geom, H_fis, H_dual] = ensayos.comparar_controladores(cfg11, ruta11, ent11);

H_list = {H_ack, H_geom, H_dual, H_fis};
single_tbl = analisis.resumir_ruta(H_list, dt, seed_single, ruta11);
res = ensayos.ejecutar_barrido_pareado(cfg);
res.single_tbl = single_tbl;
res = analisis.resumir_barrido(res, cfg.controlador.gc.s_max);
save(fullfile(out, 'resultados_triple_fis_25rutas.mat'), 'res');
if con_figuras
    visualizacion.figuras_estudio(res, H_list, ruta11, ent11, dt, fullfile(out, 'figuras'));
end
end
