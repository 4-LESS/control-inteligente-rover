%% EXPERIMENTO: ADAPTABILIDAD EN TERRENO PLANO VS RELIEVE 3D
% -------------------------------------------------------------------------
% Compara Geométrico ICR nominal y Triple Sugeno FIS en dos plantas:
%   1) Terreno plano: sin alturas, pendientes ni articulación de suspensión.
%   2) Terreno 3D: mapa gaussiano, rocker-bogie, proyección XY y normales.
%
% Condiciones controladas: cada ruta se genera una vez y se reutiliza en los
% cuatro casos (misma fricción y mismo ruido de giroscopio). Los controladores
% conservan sus entradas: no reciben alturas, articulación, posición efectiva
% de ruedas ni ángulos físicos de servo.
%
% La lógica vive en +ensayos, +analisis y +visualizacion (ejecutar_experimento_terreno,
% imprimir_resumen_terreno, graficar_resultados_terreno). Este script solo
% fija las opciones, ejecuta y guarda en ../build.
% -------------------------------------------------------------------------
clear; clc; close all;
project_root = fileparts(fileparts(mfilename('fullpath')));
addpath(project_root);
startup;

cfg = crear_configuracion();

opc.N = 25;                       % Número de rutas pareadas
opc.seed = 20261103;              % Semilla fija para reproducibilidad
opc.progress_every = 25;
opc.max_route_attempts = 20 * opc.N;
opc.bootstrap_replicates = 2000;
opc.save_results = true;
opc.output_file = 'resultados_adaptabilidad_terreno.mat';

resultados = ensayos.ejecutar_experimento_terreno(cfg, opc);
visualizacion.graficar_resultados_terreno(resultados, opc);

if opc.save_results
    out_dir = fullfile(project_root, 'build');
    if ~exist(out_dir, 'dir'), mkdir(out_dir); end
    save(fullfile(out_dir, opc.output_file), 'resultados', 'opc', '-v7.3');
    fprintf('\nResultados guardados en: %s\n', fullfile(out_dir, opc.output_file));
end
