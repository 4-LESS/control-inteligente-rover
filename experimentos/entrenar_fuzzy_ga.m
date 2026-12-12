%% SCRIPT DE ENTRENAMIENTO CON ALGORITMO GENÉTICO: FUZZY ICR DUAL-TSK
% -------------------------------------------------------------------------
% Optimiza los 16 parámetros principales del controlador Fuzzy Dual-TSK
% (en igualdad de condiciones, sin preview) sobre la planta 3D completa
% (rocker-bogie Perseverance 1/4 + reparto estático + slip con pendiente).
%
% Flujo:
%   1) Entrena con historico.entrenar_fuzzy_ga sobre rutas 3D de
%      entrenamiento (semilla disjunta a la de validación).
%   2) Evalúa el controlador optimizado en el benchmark independiente de
%      25 rutas pareadas (semilla 20261103).
%   3) Imprime el bloque de parámetros óptimos listo para copiar en
%      src/+config/parametros_controlador.m y guarda resultados en ../build.
% -------------------------------------------------------------------------
clear; clc; close all;
project_root = fileparts(fileparts(mfilename('fullpath')));
addpath(project_root);
startup;

cfg = crear_configuracion();

%% Opciones del Algoritmo Genético
opc_ga.n_train_routes = 6;        % Rutas 3D de entrenamiento
opc_ga.pop_size = 16;             % Individuos por generación
opc_ga.n_generations = 10;        % Generaciones evolutivas
opc_ga.elite_count = 2;           % Elitismo (conserva siempre los 2 mejores)
opc_ga.crossover_prob = 0.82;     % Probabilidad de cruce BLX-alpha
opc_ga.mutation_prob = 0.22;      % Probabilidad de mutación por gen
opc_ga.mutation_scale0 = 0.18;    % Escala inicial de mutación
opc_ga.tournament_k = 3;          % Tamaño del torneo
opc_ga.train_seed = 20260501;     % Semilla de entrenamiento (disjunta de validación)
opc_ga.energy_boost = 1.6;        % Énfasis en reducir energía de pelea J/m
opc_ga.plot_progress = true;

%% 1) Ejecutar entrenamiento GA
res_ga = historico.entrenar_fuzzy_ga(cfg, opc_ga);

%% 2) Validación independiente en las 25 rutas pareadas (plano vs 3D)
cfg_opt = cfg;
cfg_opt.controlador.fc = res_ga.best_fc;

opc_val.tipo_fuzzy = 'fuzzy';
opc_val.N = 25;
opc_val.seed = 20261103;
opc_val.progress_every = 25;
opc_val.max_route_attempts = 20 * opc_val.N;
opc_val.bootstrap_replicates = 2000;

fprintf('\n============================================================\n');
fprintf(' VALIDACIÓN DEL FUZZY OPTIMIZADO POR GA (25 RUTAS DISJUNTAS)\n');
fprintf('============================================================\n');
resultados_val = ensayos.ejecutar_experimento_terreno(cfg_opt, opc_val);

%% 3) Imprimir bloque listo para src/+config/parametros_controlador.m
fc = res_ga.best_fc;
fprintf('\n%% --- Bloque optimizado por GA para src/+config/parametros_controlador.m ---\n');
fprintf('fc.L_la = %.4f;\n', fc.L_la);
fprintf('fc.g_heading_small = %.4f;\n', fc.g_heading_small);
fprintf('fc.g_heading_large = %.4f;\n', fc.g_heading_large);
fprintf('fc.g_lateral_small = %.4f;\n', fc.g_lateral_small);
fprintf('fc.g_lateral_large = %.4f;\n', fc.g_lateral_large);
fprintf('fc.heading_error_scale = %.4f;\n', fc.heading_error_scale);
fprintf('fc.lateral_error_scale = %.4f;\n', fc.lateral_error_scale);
fprintf('fc.d_brake = %.4f;\n', fc.d_brake);
fprintf('fc.s_near = %.4f;\n', fc.s_near);
fprintf('fc.s_fast = %.4f;\n', fc.s_fast);
fprintf('fc.s_mid = %.4f;\n', fc.s_mid);
fprintf('fc.s_curve = %.4f;\n', fc.s_curve);
fprintf('fc.s_slow = %.4f;\n', fc.s_slow);
fprintf('fc.slip_loss_scale = %.4f;\n', fc.slip_loss_scale);
fprintf('fc.slip_ff_gain = %.4f;\n', fc.slip_ff_gain);
fprintf('fc.slip_lat_boost = %.4f;\n', fc.slip_lat_boost);
fprintf('fc.lambda_servo = %.4f;\n', fc.lambda_servo);
fprintf('fc.lambda_steer_rate = %.4f;\n', fc.lambda_steer_rate);
fprintf('fc.servo_speed_penalty = %.4f;\n', fc.servo_speed_penalty);

%% 4) Guardar resultados
out_dir = fullfile(project_root, 'build');
if ~exist(out_dir, 'dir'), mkdir(out_dir); end
out_file = fullfile(out_dir, 'entrenamiento_fuzzy_ga.mat');
save(out_file, 'res_ga', 'resultados_val', 'opc_ga', 'opc_val', '-v7.3');
fprintf('\nEntrenamiento y validación guardados en: %s\n', out_file);
