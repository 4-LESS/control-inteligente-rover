function res = ejecutar_estudio_completo_fis(con_figuras)
%EJECUTAR_ESTUDIO_COMPLETO_FIS Estudio de simulacion para Triple Sugeno FIS.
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

%% =========================================================================
%% PARTE 1: CORRIDA DIRECTA 3D (seed = 11)
%% =========================================================================
seed_single = 11;
[ruta11, ent11, cfg11] = entorno.preparar_ruta(cfg, seed_single);
H_ack   = simulacion.simular('Double Ackermann',        'ackermann',  cfg11, ruta11, ent11);
H_geom  = simulacion.simular('Geometric ICR',           'geometrico', cfg11, ruta11, ent11);
H_dual  = simulacion.simular('Previous Dual-TSK',       'fuzzy',      cfg11, ruta11, ent11);
H_fis   = simulacion.simular('Triple Sugeno FIS',       'fuzzy_fis',  cfg11, ruta11, ent11);

H_list = {H_ack, H_geom, H_dual, H_fis};
single_tbl = analisis.resumen_individual(H_list, dt, seed_single, ruta11);
res = ensayos.barrido_pareado(cfg, single_tbl);
save(fullfile(out, 'resultados_triple_fis_25rutas.mat'), 'res');
if con_figuras
    visualizacion.figuras_estudio(res, H_list, ruta11, ent11, dt, fullfile(out, 'figuras'));
end
end
