function res = entrenar_fuzzy_ga(cfg, opc)
%ENTRENAR_FUZZY_GA Optimiza los parámetros del controlador Fuzzy Dual-TSK con un Algoritmo Genético.
%   res = estadisticos.entrenar_fuzzy_ga(cfg, opc)
%
%   Implementa un Algoritmo Genético de codificación real (sin requerir
%   Global Optimization Toolbox) con:
%     - Elitismo estricto (el individuo 1 inicial es el Fuzzy actual, por lo
%       que la solución óptima nunca es peor que la calibración base).
%     - Muestreo por Hipercubo Latino (LHS) para la población inicial.
%     - Selección por torneo, cruce BLX-alpha acotado y mutación gaussiana
%       adaptativa con decaimiento por generación.
%     - Función objetivo multi-criterio sobre rutas 3D pre-generadas que
%       maximiza la tasa de éxito y la mejora relativa ponderada frente al
%       controlador Geométrico ICR (tiempo, error lateral RMS/máx, energía
%       de pelea por metro y suavidad de servos/ICR).
%
%   Entradas:
%     cfg   Configuración base (crear_configuracion()).
%     opc   Struct de opciones (todos los campos tienen valor por defecto):
%             .n_train_routes   Número de rutas 3D de entrenamiento (def: 8)
%             .pop_size         Tamaño de la población (def: 24)
%             .n_generations    Número de generaciones (def: 15)
%             .elite_count      Individuos élite por generación (def: 2)
%             .crossover_prob   Probabilidad de cruce BLX-alpha (def: 0.82)
%             .mutation_prob    Probabilidad de mutación por gen (def: 0.22)
%             .mutation_scale0  Escala inicial de mutación relativa (def: 0.18)
%             .tournament_k     Tamaño del torneo (def: 3)
%             .train_seed       Semilla de rutas de entrenamiento y GA (def: 20260501)
%             .energy_boost     Factor de peso extra para energía J/m (def: 1.6)
%             .plot_progress    Graficar convergencia al finalizar (def: true)
%
%   Salida res:
%     .best_fc          Struct fc optimizado listo para cfg.controlador.fc
%     .base_fc          Struct fc original antes del entrenamiento
%     .best_x, .base_x  Vectores de parámetros (1x16) óptimo y base
%     .param_names      Nombres de los 16 genes optimizados
%     .lb, .ub          Límites inferiores y superiores (1x16)
%     .history          Struct con evolución por generación (best_cost, mean_cost)
%     .train_metrics    Comparativa en el conjunto de entrenamiento (G, F_base, F_ga)

if nargin < 2, opc = struct(); end
opc = aplicar_opciones_defecto(opc);

rng(opc.train_seed);
fc_base = cfg.controlador.fc;
[x_base, param_names, lb, ub] = codificar_fuzzy(fc_base);
n_genes = numel(x_base);

fprintf('\n============================================================\n');
fprintf(' ENTRENAMIENTO ALGORITMO GENÉTICO — FUZZY ICR DUAL-TSK\n');
fprintf('============================================================\n');
fprintf('Rutas entrenamiento 3D : %d (semilla %d)\n', opc.n_train_routes, opc.train_seed);
fprintf('Población x Generaciones: %d x %d | Genes: %d\n', ...
    opc.pop_size, opc.n_generations, n_genes);

%% 1) Pre-generar rutas de entrenamiento 3D y línea base Geométrica / Fuzzy
[rutas_train, entornos_train, T_max_train] = generar_conjunto_entrenamiento( ...
    cfg, opc.n_train_routes, opc.train_seed);

G_train = nan(opc.n_train_routes, 16);
F_base_train = nan(opc.n_train_routes, 16);
for i = 1:opc.n_train_routes
    cfg_i = cfg;
    cfg_i.simulacion.T_max = T_max_train(i);
    H_g = simulacion.simular('Geom', 'geometrico', cfg_i, rutas_train{i}, entornos_train{i});
    H_f = simulacion.simular('FuzzyBase', 'fuzzy', cfg_i, rutas_train{i}, entornos_train{i});
    G_train(i, :) = estadisticos.extraer_metricas(H_g);
    F_base_train(i, :) = estadisticos.extraer_metricas(H_f);
end

[cost_base, score_base] = evaluar_cromosoma( ...
    x_base, cfg, rutas_train, entornos_train, T_max_train, F_base_train);

fprintf('Base inicial -> Éxito: %5.1f%% | Tiempo: %.2f s | e_lat RMS: %.3f cm | Energía: %.3f J/m | Costo: %+.4f\n', ...
    100 * mean(F_base_train(:, 1) > 0.5), mean(F_base_train(:, 2)), ...
    100 * mean(F_base_train(:, 3)), mean(F_base_train(:, 8)), cost_base);
fprintf('Geométrico   -> Éxito: %5.1f%% | Tiempo: %.2f s | e_lat RMS: %.3f cm | Energía: %.3f J/m\n\n', ...
    100 * mean(G_train(:, 1) > 0.5), mean(G_train(:, 2)), ...
    100 * mean(G_train(:, 3)), mean(G_train(:, 8)));

%% 2) Población inicial (Individuo 1 = Fuzzy base + Hipercubo Latino)
pop = inicializar_poblacion_lhs(opc.pop_size, x_base, lb, ub);
costs = inf(opc.pop_size, 1);
scores = -inf(opc.pop_size, 1);
costs(1) = cost_base;
scores(1) = score_base;

for p_idx = 2:opc.pop_size
    [costs(p_idx), scores(p_idx)] = evaluar_cromosoma( ...
        pop(p_idx, :), cfg, rutas_train, entornos_train, T_max_train, F_base_train);
end

[costs, order] = sort(costs, 'ascend');
pop = pop(order, :);
scores = scores(order);

best_x = pop(1, :);
best_cost = costs(1);
best_score = scores(1);

history.best_cost = nan(opc.n_generations + 1, 1);
history.mean_cost = nan(opc.n_generations + 1, 1);
history.best_score = nan(opc.n_generations + 1, 1);
history.best_cost(1) = best_cost;
history.mean_cost(1) = mean(costs(isfinite(costs)));
history.best_score(1) = best_score;

fprintf('Gen %2d/%2d | Mejor costo: %+8.4f (score %+6.2f%%) | Media pob: %+8.4f\n', ...
    0, opc.n_generations, best_cost, 100 * best_score, history.mean_cost(1));

%% 3) Bucle evolutivo del Algoritmo Genético
tic_ga = tic;
for gen = 1:opc.n_generations
    new_pop = zeros(size(pop));
    new_costs = inf(opc.pop_size, 1);
    new_scores = -inf(opc.pop_size, 1);

    % Elitismo
    n_elite = min(opc.elite_count, opc.pop_size);
    new_pop(1:n_elite, :) = pop(1:n_elite, :);
    new_costs(1:n_elite) = costs(1:n_elite);
    new_scores(1:n_elite) = scores(1:n_elite);

    % Escala de mutación decreciente con la generación
    mut_scale = opc.mutation_scale0 * (1 - 0.65 * ((gen - 1) / max(opc.n_generations, 1)));

    for idx = (n_elite + 1):opc.pop_size
        if idx <= n_elite + 4
            % Búsqueda local fina alrededor del mejor individuo actual (explotación)
            child = pop(1, :);
            child = mutar_individuo(child, lb, ub, 0.35, 0.45 * mut_scale);
        else
            p1 = seleccion_torneo(pop, costs, opc.tournament_k);
            p2 = seleccion_torneo(pop, costs, opc.tournament_k);

            if rand() < opc.crossover_prob
                child = cruce_blx(p1, p2, 0.30, lb, ub);
            else
                child = p1;
            end

            child = mutar_individuo(child, lb, ub, opc.mutation_prob, mut_scale);
        end
        new_pop(idx, :) = child;
        [new_costs(idx), new_scores(idx)] = evaluar_cromosoma( ...
            child, cfg, rutas_train, entornos_train, T_max_train, F_base_train);
    end

    [costs, order] = sort(new_costs, 'ascend');
    pop = new_pop(order, :);
    scores = new_scores(order);

    if costs(1) < best_cost
        best_cost = costs(1);
        best_x = pop(1, :);
        best_score = scores(1);
    end

    history.best_cost(gen + 1) = best_cost;
    history.mean_cost(gen + 1) = mean(costs(isfinite(costs)));
    history.best_score(gen + 1) = best_score;

    fprintf('Gen %2d/%2d | Mejor costo: %+8.4f (score %+6.2f%%) | Media pob: %+8.4f | %.1f s\n', ...
        gen, opc.n_generations, best_cost, 100 * best_score, ...
        history.mean_cost(gen + 1), toc(tic_ga));
end

%% 4) Evaluación detallada del mejor individuo en el conjunto de entrenamiento
best_fc = decodificar_fuzzy(best_x, fc_base);
[~, ~, F_ga_train] = evaluar_cromosoma( ...
    best_x, cfg, rutas_train, entornos_train, T_max_train, F_base_train);

fprintf('\n------------------------------------------------------------\n');
fprintf(' RESUMEN EN CONJUNTO DE ENTRENAMIENTO (%d RUTAS 3D)\n', opc.n_train_routes);
fprintf('------------------------------------------------------------\n');
fprintf('Controlador     | Éxito  | Tiempo (s) | e_lat RMS (cm) | Energía (J/m)\n');
fprintf('----------------------------------------------------------------------\n');
fprintf('Geométrico ICR  | %5.1f%% | %10.2f | %14.3f | %13.3f\n', ...
    100 * mean(G_train(:, 1) > 0.5), mean(G_train(:, 2)), ...
    100 * mean(G_train(:, 3)), mean(G_train(:, 8)));
fprintf('Fuzzy Base      | %5.1f%% | %10.2f | %14.3f | %13.3f\n', ...
    100 * mean(F_base_train(:, 1) > 0.5), mean(F_base_train(:, 2)), ...
    100 * mean(F_base_train(:, 3)), mean(F_base_train(:, 8)));
fprintf('Fuzzy GA Óptimo | %5.1f%% | %10.2f | %14.3f | %13.3f\n', ...
    100 * mean(F_ga_train(:, 1) > 0.5), mean(F_ga_train(:, 2)), ...
    100 * mean(F_ga_train(:, 3)), mean(F_ga_train(:, 8)));

fprintf('\nPARÁMETROS OPTIMIZADOS (Base -> GA):\n');
for j = 1:n_genes
    fprintf('  %-22s: %8.4f -> %8.4f  (límites [%.3f, %.3f])\n', ...
        param_names{j}, x_base(j), best_x(j), lb(j), ub(j));
end

res.best_fc = best_fc;
res.base_fc = fc_base;
res.best_x = best_x;
res.base_x = x_base;
res.param_names = param_names;
res.lb = lb;
res.ub = ub;
res.history = history;
res.opc = opc;
res.train_metrics = struct('G', G_train, 'F_base', F_base_train, 'F_ga', F_ga_train);

if opc.plot_progress
    graficar_convergencia_ga(res);
end
end


function opc = aplicar_opciones_defecto(opc)
defaults = struct( ...
    'n_train_routes', 6, ...
    'pop_size', 16, ...
    'n_generations', 10, ...
    'elite_count', 2, ...
    'crossover_prob', 0.82, ...
    'mutation_prob', 0.22, ...
    'mutation_scale0', 0.18, ...
    'tournament_k', 3, ...
    'train_seed', 20260501, ...
    'energy_boost', 1.6, ...
    'plot_progress', true);
fn = fieldnames(defaults);
for i = 1:numel(fn)
    if ~isfield(opc, fn{i}) || isempty(opc.(fn{i}))
        opc.(fn{i}) = defaults.(fn{i});
    end
end
end


function [x, names, lb, ub] = codificar_fuzzy(fc)
% Codifica 18 parámetros clave del controlador Fuzzy Dual-TSK asegurando
% monotonicidad estructural entre ganancias pequeñas/grandes y reglas de velocidad.
ratio_h = max(fc.g_heading_large / max(fc.g_heading_small, 1e-3), 1.0);
ratio_l = max(fc.g_lateral_large / max(fc.g_lateral_small, 1e-3), 1.0);

x = [ ...
    fc.L_la, ...
    fc.g_heading_small, ...
    ratio_h, ...
    fc.g_lateral_small, ...
    ratio_l, ...
    fc.heading_error_scale, ...
    fc.lateral_error_scale, ...
    fc.d_brake, ...
    fc.s_near, ...
    fc.s_slow, ...
    fc.s_curve, ...
    fc.s_mid, ...
    fc.s_fast, ...
    fc.slip_loss_scale, ...
    fc.slip_ff_gain, ...
    fc.slip_lat_boost, ...
    fc.lambda_servo, ...
    fc.servo_speed_penalty];

names = { ...
    'L_la', ...
    'g_heading_small', ...
    'ratio_heading_large', ...
    'g_lateral_small', ...
    'ratio_lateral_large', ...
    'heading_error_scale', ...
    'lateral_error_scale', ...
    'd_brake', ...
    's_near', ...
    's_slow', ...
    's_curve', ...
    's_mid', ...
    's_fast', ...
    'slip_loss_scale', ...
    'slip_ff_gain', ...
    'slip_lat_boost', ...
    'lambda_servo', ...
    'servo_speed_penalty'};

lb = [0.50, 4.0, 1.02, 5.5, 1.10, 0.08, 0.06, 0.24, 0.22, 0.30, 0.40, 0.40, 0.48, 0.12, 0.35, 0.15, 0.010, 0.01];
ub = [0.85, 8.0, 1.50, 9.5, 1.60, 0.24, 0.20, 0.48, 0.34, 0.42, 0.52, 0.52, 0.60, 0.32, 1.10, 0.85, 0.090, 0.12];
x = max(lb, min(ub, x));
end


function fc = decodificar_fuzzy(x, fc_base)
fc = fc_base;
fc.L_la = x(1);
fc.g_heading_small = x(2);
fc.g_heading_large = x(2) * x(3);
fc.g_lateral_small = x(4);
fc.g_lateral_large = x(4) * x(5);
fc.heading_error_scale = x(6);
fc.lateral_error_scale = x(7);
fc.d_brake = x(8);
fc.s_near = x(9);

% Asegurar orden coherente: s_near <= s_slow <= min(s_curve, s_mid) <= s_fast
fc.s_slow = max(fc.s_near + 0.02, x(10));
fc.s_curve = max(fc.s_slow + 0.02, x(11));
fc.s_mid = max(fc.s_slow + 0.02, x(12));
fc.s_fast = max([fc.s_curve, fc.s_mid, x(13)]);

fc.slip_loss_scale = x(14);
fc.slip_ff_gain = x(15);
fc.slip_lat_boost = x(16);
fc.lambda_servo = x(17);
fc.lambda_steer_rate = x(17);
fc.servo_speed_penalty = x(18);
end


function [rutas, entornos, T_max_list] = generar_conjunto_entrenamiento(cfg, n_routes, seed_base)
rutas = cell(n_routes, 1);
entornos = cell(n_routes, 1);
T_max_list = zeros(n_routes, 1);

route_cfg = cfg.estadisticos.route;
cs = cfg.simulacion;
R_min = cfg.planta.p.R_min;

accepted = 0;
attempt = 0;
while accepted < n_routes && attempt < 30 * n_routes
    attempt = attempt + 1;
    r_seed = mod(seed_base + attempt * 104729, 2^31 - 2) + 1;
    route_cfg.seed = r_seed;
    try
        ruta = estadisticos.generar_ruta_semialeatoria(route_cfg, cs.initial_pose, R_min);
    catch
        continue;
    end
    accepted = accepted + 1;
    rutas{accepted} = ruta;
    T_max_list(accepted) = max(cs.T_max, 2.80 * ruta.info.length / 0.25);
    cfg_t = cfg;
    cfg_t.simulacion.T_max = T_max_list(accepted);
    cfg_t.planta.terrain3d.enable = true;
    entornos{accepted} = planta.crear_entorno(ruta, r_seed, cfg_t.planta, ...
        simulacion.numero_pasos(cfg_t.simulacion));
end

if accepted < n_routes
    error('GA:SinRutas', 'No se pudieron generar las %d rutas de entrenamiento.', n_routes);
end
end


function [cost, mean_score, F_mat] = evaluar_cromosoma( ...
    x, cfg, rutas, entornos, T_max_list, F_ref_mat)
% Evalúa el cromosoma normalizando contra la referencia Fuzzy Base (F_ref_mat),
% de modo que en x = x_base el costo y el score son exactamente 0.
% Busca reducir simultáneamente error lateral RMS (m3), energía de pelea (m8)
% y tiempo (m2), penalizando cualquier degradación neta en estos 3 ejes.
n_routes = numel(rutas);
F_mat = nan(n_routes, 16);
fc_cand = decodificar_fuzzy(x, cfg.controlador.fc);

% Métricas objetivo: 2 (Tiempo), 3 (e_lat RMS), 4 (e_lat max), 5 (e_th RMS),
%                    6 (servo RMS), 8 (Energía J/m), 15 (ICR rate), 16 (steer rate)
idx_obj = [2, 3, 4, 5, 6, 8, 15, 16];
w_obj   = [0.14, 0.34, 0.10, 0.05, 0.05, 0.24, 0.04, 0.04];

scores = zeros(n_routes, 1);
penalties = zeros(n_routes, 1);

for i = 1:n_routes
    cfg_i = cfg;
    cfg_i.simulacion.T_max = T_max_list(i);
    cfg_i.controlador.fc = fc_cand;

    H = simulacion.simular('FuzzyGA', 'fuzzy', cfg_i, rutas{i}, entornos{i});
    m = estadisticos.extraer_metricas(H);
    F_mat(i, :) = m;

    ref_val = max(abs(F_ref_mat(i, idx_obj)), 1e-4);
    cand_val = m(idx_obj);
    rel_gain = (ref_val - cand_val) ./ ref_val;
    rel_gain(~isfinite(rel_gain)) = 0;
    scores(i) = sum(w_obj .* rel_gain);

    if ~H.reached
        penalties(i) = penalties(i) + 5.0 + 2.0 * H.final_distance;
    end
end

% Penalización cuadrática suave (derivada nula en 1.0) si alguna media empeora
ratio_time   = mean(F_mat(:, 2)) / max(mean(F_ref_mat(:, 2)), eps);
ratio_error  = mean(F_mat(:, 3)) / max(mean(F_ref_mat(:, 3)), eps);
ratio_energy = mean(F_mat(:, 8)) / max(mean(F_ref_mat(:, 8)), eps);

pareto_pen = 0;
if ratio_time > 1.015
    pareto_pen = pareto_pen + 8.0 * (ratio_time - 1.015)^2;
end
if ratio_error > 1.000
    pareto_pen = pareto_pen + 15.0 * (ratio_error - 1.000)^2;
end
if ratio_energy > 1.000
    pareto_pen = pareto_pen + 12.0 * (ratio_energy - 1.000)^2;
end

mean_score = mean(scores);
cost = -mean_score + mean(penalties) + pareto_pen;
end


function pop = inicializar_poblacion_lhs(pop_size, x_base, lb, ub)
n_genes = numel(x_base);
pop = zeros(pop_size, n_genes);
pop(1, :) = x_base;

if pop_size <= 1
    return;
end

n_lhs = pop_size - 1;
for j = 1:n_genes
    edges = linspace(0, 1, n_lhs + 1);
    u = edges(1:n_lhs)' + rand(n_lhs, 1) / n_lhs;
    u = u(randperm(n_lhs));
    pop(2:end, j) = lb(j) + u * (ub(j) - lb(j));
end

% Incluir algunos vecinos cercanos al individuo base para refinar localmente
n_local = min(4, n_lhs);
for k = 2:(1 + n_local)
    noise = 0.08 * (ub - lb) .* randn(1, n_genes);
    pop(k, :) = max(lb, min(ub, x_base + noise));
end
end


function parent = seleccion_torneo(pop, costs, k)
n = size(pop, 1);
idx = randi(n, k, 1);
[~, best_loc] = min(costs(idx));
parent = pop(idx(best_loc), :);
end


function child = cruce_blx(p1, p2, alpha, lb, ub)
c_min = min(p1, p2);
c_max = max(p1, p2);
span = c_max - c_min;
low = c_min - alpha * span;
high = c_max + alpha * span;
child = low + rand(size(p1)) .* (high - low);
child = max(lb, min(ub, child));
end


function child = mutar_individuo(child, lb, ub, mut_prob, mut_scale)
mask = rand(size(child)) < mut_prob;
if ~any(mask)
    idx = randi(numel(child));
    mask(idx) = true;
end
sigma = mut_scale * (ub - lb);
child(mask) = child(mask) + sigma(mask) .* randn(1, sum(mask));
child = max(lb, min(ub, child));
end


function graficar_convergencia_ga(res)
fig = figure('Name', 'Entrenamiento GA - Fuzzy Dual-TSK', 'Color', 'w', ...
    'Position', [100 100 980 420]);
tiledlayout(fig, 1, 2, 'Padding', 'compact', 'TileSpacing', 'compact');

nexttile;
gens = 0:(numel(res.history.best_cost) - 1);
plot(gens, res.history.best_cost, '-o', 'LineWidth', 1.8, ...
    'Color', [0.65 0.12 0.65], 'DisplayName', 'Mejor individuo');
hold on; grid on;
plot(gens, res.history.mean_cost, '--', 'LineWidth', 1.3, ...
    'Color', [0.25 0.25 0.30], 'DisplayName', 'Media población');
xlabel('Generación');
ylabel('Costo J (menor es mejor)');
title('Convergencia del Algoritmo Genético');
legend('Location', 'best');

nexttile;
norm_base = (res.base_x - res.lb) ./ max(res.ub - res.lb, eps);
norm_best = (res.best_x - res.lb) ./ max(res.ub - res.lb, eps);
bar([norm_base(:), norm_best(:)], 'grouped');
grid on;
set(gca, 'XTick', 1:numel(res.param_names), ...
    'XTickLabel', strrep(res.param_names, '_', '\_'));
xtickangle(35);
ylabel('Valor normalizado en [lb, ub]');
title('Parámetros Fuzzy: Base vs GA Óptimo');
legend({'Base', 'GA Óptimo'}, 'Location', 'best');
end
