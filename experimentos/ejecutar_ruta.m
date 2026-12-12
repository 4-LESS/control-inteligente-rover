function resultados = ejecutar_ruta(seed_ruta, exportar)
%EJECUTAR_RUTA Simulacion simple con FIS estandar.
%   resultados = ejecutar_ruta(seed_ruta)
%
%   Ejecuta una unica simulacion en terreno 3D comparando:
%     1) Double Ackermann (baseline)
%     2) Geometric ICR
%     3) Analytical Dual-TSK ('fuzzy', referencia original)
%     4) Standard Sugeno FIS ('fuzzy_fis', 3 objetos sugfis explicitos)
%
%   El segundo argumento controla la escritura de FIS, tablas y figuras en build/.
if nargin < 2, exportar = true; end
if nargin < 1 || isempty(seed_ruta)
    seed_ruta = 11;
end

cfg = crear_configuracion();
cfg.simulacion.quiet = false;
[ruta, escena, cfg] = entorno.preparar_ruta(cfg, seed_ruta);
fprintf('========================================================================\n');
fprintf(' SINGLE-RUN 3D SIMULATION — STANDARD SUGENO FIS\n');
fprintf('========================================================================\n');
fprintf('Route seed: %d | Path length: %.2f m | dt: %.3f s | T_max: %.1f s\n\n', ...
    seed_ruta, ruta.info.length, cfg.simulacion.dt, cfg.simulacion.T_max);

fis_bundle = controlador.fis.crear_sistemas(cfg.controlador.fc);
[H_ack, H_geom, H_fis, H_fuzzy] = ensayos.comparar_controladores(cfg, ruta, escena);

m_ack   = analisis.extraer_metricas(H_ack);
m_geom  = analisis.extraer_metricas(H_geom);
m_fuzzy = analisis.extraer_metricas(H_fuzzy);
m_fis   = analisis.extraer_metricas(H_fis);

fprintf('\n--- SINGLE-RUN 3D PERFORMANCE SUMMARY ---\n');
fprintf('%-22s | %-7s | %8s | %11s | %11s | %11s | %9s\n', ...
    'Controller', 'Reached', 'Time [s]', 'Lat RMS[cm]', 'Yaw RMS[deg]', 'Energy[J/m]', 'Power [W]');
fprintf('%s\n', repmat('-', 1, 95));
imprimir_fila('Double Ackermann',    m_ack);
imprimir_fila('Geometric ICR',       m_geom);
imprimir_fila('Analytical Dual-TSK', m_fuzzy);
imprimir_fila('Standard Sugeno FIS', m_fis);
fprintf('\n');

if exportar
    out = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'build');
    controlador.fis.exportar(fis_bundle, out);
    visualizacion.figuras_fis(fis_bundle, cfg, H_ack, H_geom, H_fis, ruta, escena, ...
        fullfile(out, 'figuras_fis_estandar'));
end
resultados = struct( ...
    'seed', seed_ruta, 'ruta', ruta, 'entorno', escena, ...
    'fis_bundle', fis_bundle, ...
    'H_ack', H_ack, 'H_geom', H_geom, 'H_fuzzy', H_fuzzy, 'H_fis', H_fis, ...
    'metrics', struct('ack', m_ack, 'geom', m_geom, 'fuzzy', m_fuzzy, 'fis', m_fis));
end

%% =========================================================================
%% IMPRESIÓN DE MÉTRICAS
%% =========================================================================
function imprimir_fila(nombre, m)
if m(1) > 0.5, st = 'YES'; else, st = 'NO'; end
fprintf('%-22s | %-7s | %8.2f | %11.3f | %11.3f | %11.3f | %9.3f\n', ...
    nombre, st, m(2), 100*m(3), m(5), m(8), m(9));
end
