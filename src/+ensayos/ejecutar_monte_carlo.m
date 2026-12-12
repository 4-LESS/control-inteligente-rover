function r = ejecutar_monte_carlo(cfg)
%EJECUTAR_MONTE_CARLO Genera rutas y evalúa los controladores sobre rutas comunes.
%   r = ensayos.ejecutar_monte_carlo(cfg)
%
%   cfg  Struct con .planta, .controlador, .simulacion y .estadisticos
%        (ver crear_configuracion).
%
%   Para cada ruta: genera la escena (fricción, relieve, ruido), simula
%   Ackermann y Triple FIS una vez y el Geométrico para cada s_max del barrido, y guarda las
%   16 métricas de analisis.extraer_metricas.
%
%   Salida r: A, G, F, G_pareto (N x 16 x n_pareto), diagnósticos Fuzzy, metadatos
%   de rutas, common_success, n_rutas y best (ruta y semilla del mejor caso
%   comparativo, usada para la animación).
mc = cfg.estadisticos.mc;
n_pareto = numel(mc.pareto_s_max_list);
n_metricas = 16;

if ischar(mc.seed) && strcmpi(mc.seed, 'shuffle')
    rng('shuffle');
    base_seed = randi(2^31 - 2);
else
    base_seed = double(mc.seed);
end

tic_total = tic;

fprintf('\n============================================================\n');
fprintf(' MONTE CARLO: GEOMÉTRICO vs FUZZY (+ TERRENO 3D)\n');
fprintf('============================================================\n');
fprintf('Rutas objetivo: %d | Niveles s_max: %d\n', mc.N, n_pareto);
fprintf('Terreno 3D: %s | Amplitud por montículo: %.2f m\n', ...
    util.si_no(cfg.planta.terrain3d.enable), cfg.planta.terrain3d.amp_max);

[rutas, route_seeds, route_attempt] = entorno.generar_rutas(cfg, base_seed, mc.N);
accepted = numel(rutas);
generation_failures = route_attempt - accepted;
% Preasignación: evita crecimiento dinámico dentro del bucle.
A = nan(accepted, n_metricas);
G = nan(accepted, n_metricas);
F = nan(accepted, n_metricas);
G_pareto = nan(accepted, n_metricas, n_pareto);
F_rules = nan(accepted, 4);
F_slip_diag = nan(accepted, 3);
G_slip_diag = nan(accepted, 1);
route_length = nan(accepted, 1);
route_turns = nan(accepted, 1);
route_radius_min = nan(accepted, 1);
route_attempts = nan(accepted, 1);
route_mu_mean = nan(accepted, 1);

% Respaldo: permite visualizar una ruta válida aunque ningún par llegue a meta.
best = struct('valid', false, 'comparison_valid', false, 'score', -inf, ...
    'dominates', false, 'index', NaN, 'seed', NaN, 'ruta', []);

for k = 1:accepted
    ruta = rutas{k};
    this_seed = route_seeds(k);
    [cfg_trial, escena] = entorno.preparar_barrido(cfg, ruta, this_seed);

    % Línea base: Doble Ackermann puro (velocidad constante y 6 ruedas iguales).
    H_ack = simulacion.simular('Doble Ackermann', 'ackermann', ...
        cfg_trial, ruta, escena);
    A(k, :) = analisis.extraer_metricas(H_ack);

    % Triple Sugeno FIS estandar: una ejecución por ruta.
    H_fuzzy = simulacion.simular('Triple Sugeno FIS', 'fuzzy_fis', ...
        cfg_trial, ruta, escena);
    F(k, :) = analisis.extraer_metricas(H_fuzzy);
    F_rules(k, :) = mean(H_fuzzy.w_speed_rules, 2, 'omitnan')';
    F_slip_diag(k, :) = [ ...
        mean(abs(rad2deg(H_fuzzy.beta_slip)), 'omitnan'), ...
        mean(H_fuzzy.rho_est, 'omitnan'), mean(H_fuzzy.mu_slip, 'omitnan')];

    [barrido, H_geom_nom] = ensayos.barrer_velocidades(cfg_trial, ruta, escena);
    G_pareto(k, :, :) = barrido(:,1:n_metricas,:);
    G(k, :) = analisis.extraer_metricas(H_geom_nom);
    G_slip_diag(k) = mean(abs(rad2deg(H_geom_nom.beta_slip)), 'omitnan');

    % Metadatos de la ruta.
    route_length(k) = ruta.info.length;
    route_turns(k) = ruta.info.num_turns;
    route_radius_min(k) = ruta.info.min_radius;
    route_attempts(k) = ruta.info.attempt;
    route_mu_mean(k) = mean(escena.mu_path);

    % Inicializa respaldo con la primera ruta válida.
    if ~best.valid
        best = guardar_candidato(best, k, this_seed, ruta);
    end

    % El mejor caso comparativo se escoge solo entre pares que llegan a meta.
    if H_geom_nom.reached && H_fuzzy.reached
        [score, fuzzy_dominates] = analisis.puntuar_comparacion( ...
            G(k, :), F(k, :), mc.score_weights, mc.pareto_tolerance);
        take = ~best.comparison_valid || ...
            (fuzzy_dominates && ~best.dominates) || ...
            (fuzzy_dominates == best.dominates && score > best.score);
        if take
            best = guardar_candidato(best, k, this_seed, ruta);
            best.score = score;
            best.dominates = fuzzy_dominates;
            best.comparison_valid = true;
        end
    end

    if mod(k, mc.progress_every) == 0 || k == mc.N
        fprintf('Progreso %4d/%4d | éxito ack %5.1f%% | geom %5.1f%% | fuzzy %5.1f%% | %.1f s\n', ...
            k, mc.N, 100 * mean(A(1:k, 1) > 0.5), ...
            100 * mean(G(1:k, 1) > 0.5), ...
            100 * mean(F(1:k, 1) > 0.5), toc(tic_total));
    end
end

r.A = A;
r.G = G;
r.F = F;
r.G_pareto = G_pareto;
r.F_rules = F_rules;
r.F_slip_diag = F_slip_diag;
r.G_slip_diag = G_slip_diag;
r.route_length = route_length;
r.route_turns = route_turns;
r.route_radius_min = route_radius_min;
r.route_seeds = route_seeds;
r.route_attempts = route_attempts;
r.route_mu_mean = route_mu_mean;
r.best = best;
r.n_rutas = accepted;
r.route_attempts_total = route_attempt;
r.generation_failures = generation_failures;
r.elapsed_s = toc(tic_total);
r.common_success = analisis.mascara_exito_comun(r.G_pareto, r.F);

if accepted < mc.N
    warning('MonteCarlo:Incompleto', ...
        'Se generaron %d de %d rutas. Intentos: %d; rutas rechazadas: %d.', ...
        accepted, mc.N, route_attempt, generation_failures);
end
if ~best.comparison_valid
    warning('MonteCarlo:SinParComparativo', ...
        ['Ninguna ruta fue completada por ambos controladores nominales. ' ...
         'La animación utilizará la primera ruta válida.']);
end
fprintf('Monte Carlo terminado en %.1f s. Rutas válidas: %d/%d.\n', ...
    r.elapsed_s, accepted, mc.N);
end

function best = guardar_candidato(best, idx, seed, ruta)
best.valid = true;
best.index = idx;
best.seed = seed;
best.ruta = ruta;
end
