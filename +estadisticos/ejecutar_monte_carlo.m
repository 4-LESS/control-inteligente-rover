function r = ejecutar_monte_carlo(cfg)
%EJECUTAR_MONTE_CARLO Genera rutas y evalúa los controladores sobre rutas comunes.
%   r = estadisticos.ejecutar_monte_carlo(cfg)
%
%   cfg  Struct con .planta, .controlador, .simulacion y .estadisticos
%        (ver crear_configuracion).
%
%   Para cada ruta: genera el entorno (fricción, relieve, ruido), simula el
%   Fuzzy una vez y el Geométrico para cada s_max del barrido, y guarda las
%   16 métricas de estadisticos.extraer_metricas.
%
%   Salida r: G, F, G_pareto (N x 16 x n_pareto), diagnósticos Fuzzy, metadatos
%   de rutas, common_success, n_rutas y best (ruta y semilla del mejor caso
%   comparativo, usada para la animación).
mc = cfg.estadisticos.mc;
route_cfg = cfg.estadisticos.route;
cs = cfg.simulacion;
gc = cfg.controlador.gc;
R_min = cfg.planta.p.R_min;
n_pareto = numel(mc.pareto_s_max_list);
n_metricas = 16;

if ischar(mc.seed) && strcmpi(mc.seed, 'shuffle')
    rng('shuffle');
    base_seed = randi(2^31 - 2);
else
    base_seed = double(mc.seed);
end

% Preasignación: evita crecimiento dinámico dentro del bucle.
A = nan(mc.N, n_metricas);
G = nan(mc.N, n_metricas);
F = nan(mc.N, n_metricas);
F_ga = nan(mc.N, n_metricas);
has_fc_ga = false; % Rama fis-estandar: se usa Triple Sugeno FIS sin GA
G_pareto = nan(mc.N, n_metricas, n_pareto);
F_rules = nan(mc.N, 4);
F_slip_diag = nan(mc.N, 3);
G_slip_diag = nan(mc.N, 1);
route_length = nan(mc.N, 1);
route_turns = nan(mc.N, 1);
route_radius_min = nan(mc.N, 1);
route_seeds = nan(mc.N, 1);
route_attempts = nan(mc.N, 1);
route_mu_mean = nan(mc.N, 1);

% Respaldo: permite visualizar una ruta válida aunque ningún par llegue a meta.
best = struct('valid', false, 'comparison_valid', false, 'score', -inf, ...
    'dominates', false, 'index', NaN, 'seed', NaN, 'ruta', []);

idx_nominal = find(abs(mc.pareto_s_max_list - gc.s_max) < 1e-9, 1);
accepted = 0;
route_attempt = 0;
generation_failures = 0;
tic_total = tic;

fprintf('\n============================================================\n');
fprintf(' MONTE CARLO: GEOMÉTRICO vs FUZZY (+ TERRENO 3D)\n');
fprintf('============================================================\n');
fprintf('Rutas objetivo: %d | Niveles s_max: %d\n', mc.N, n_pareto);
fprintf('Terreno 3D: %s | Amplitud por montículo: %.2f m\n', ...
    util.si_no(cfg.planta.terrain3d.enable), cfg.planta.terrain3d.amp_max);

while accepted < mc.N && route_attempt < mc.max_route_attempts
    route_attempt = route_attempt + 1;
    this_seed = mod(base_seed + route_attempt * 104729, 2^31 - 2) + 1;
    route_cfg.seed = this_seed;

    try
        ruta = estadisticos.generar_ruta_semialeatoria( ...
            route_cfg, cs.initial_pose, R_min);
    catch ME
        generation_failures = generation_failures + 1;
        if generation_failures == 1 && ~cs.quiet
            warning('Primera ruta rechazada: %s', ME.message);
        end
        continue;
    end

    accepted = accepted + 1;
    cfg_trial = cfg;
    cfg_trial.simulacion.T_max = max(cs.T_max, ...
        2.80 * ruta.info.length / max(min(mc.pareto_s_max_list), eps));
    entorno = planta.crear_entorno(ruta, this_seed, cfg.planta, ...
        simulacion.numero_pasos(cfg_trial.simulacion));

    % Línea base: Doble Ackermann puro (velocidad constante y 6 ruedas iguales).
    H_ack = simulacion.simular('Doble Ackermann', 'ackermann', ...
        cfg_trial, ruta, entorno);
    A(accepted, :) = estadisticos.extraer_metricas(H_ack);

    % Triple Sugeno FIS estandar: una ejecución por ruta.
    H_fuzzy = simulacion.simular('Triple Sugeno FIS', 'fuzzy_fis', ...
        cfg_trial, ruta, entorno);
    F(accepted, :) = estadisticos.extraer_metricas(H_fuzzy);
    F_rules(accepted, :) = mean(H_fuzzy.w_speed_rules, 2, 'omitnan')';
    F_slip_diag(accepted, :) = [ ...
        mean(abs(rad2deg(H_fuzzy.beta_slip)), 'omitnan'), ...
        mean(H_fuzzy.rho_est, 'omitnan'), mean(H_fuzzy.mu_slip, 'omitnan')];

    % Fuzzy calibrado (GA): si está configurado en cfg.controlador.fc_ga.
    if has_fc_ga
        cfg_ga = cfg_trial;
        cfg_ga.controlador.fc = cfg_trial.controlador.fc_ga;
        H_fuzzy_ga = simulacion.simular('Fuzzy Calibrado (GA)', 'fuzzy', ...
            cfg_ga, ruta, entorno);
        F_ga(accepted, :) = estadisticos.extraer_metricas(H_fuzzy_ga);
    end

    % Barrido geométrico. Se reutiliza el caso nominal si está en la lista.
    H_geom_nom = [];
    for ip = 1:n_pareto
        cfg_g = cfg_trial;
        cfg_g.controlador.gc.s_max = mc.pareto_s_max_list(ip);
        H_geom = simulacion.simular('Geométrico ICR', 'geometrico', ...
            cfg_g, ruta, entorno);
        G_pareto(accepted, :, ip) = estadisticos.extraer_metricas(H_geom);
        if ~isempty(idx_nominal) && ip == idx_nominal
            H_geom_nom = H_geom;
        end
    end
    if isempty(H_geom_nom)
        H_geom_nom = simulacion.simular('Geométrico ICR', 'geometrico', ...
            cfg_trial, ruta, entorno);
    end
    G(accepted, :) = estadisticos.extraer_metricas(H_geom_nom);
    G_slip_diag(accepted) = mean(abs(rad2deg(H_geom_nom.beta_slip)), 'omitnan');

    % Metadatos de la ruta.
    route_length(accepted) = ruta.info.length;
    route_turns(accepted) = ruta.info.num_turns;
    route_radius_min(accepted) = ruta.info.min_radius;
    route_seeds(accepted) = this_seed;
    route_attempts(accepted) = ruta.info.attempt;
    route_mu_mean(accepted) = mean(entorno.mu_path);

    % Inicializa respaldo con la primera ruta válida.
    if ~best.valid
        best = guardar_candidato(best, accepted, this_seed, ruta);
    end

    % El mejor caso comparativo se escoge solo entre pares que llegan a meta.
    if H_geom_nom.reached && H_fuzzy.reached
        [score, fuzzy_dominates] = estadisticos.puntuar_comparacion( ...
            G(accepted, :), F(accepted, :), mc.score_weights, mc.pareto_tolerance);
        take = ~best.comparison_valid || ...
            (fuzzy_dominates && ~best.dominates) || ...
            (fuzzy_dominates == best.dominates && score > best.score);
        if take
            best = guardar_candidato(best, accepted, this_seed, ruta);
            best.score = score;
            best.dominates = fuzzy_dominates;
            best.comparison_valid = true;
        end
    end

    if mod(accepted, mc.progress_every) == 0 || accepted == mc.N
        if has_fc_ga
            fprintf('Progreso %4d/%4d | éxito ack %5.1f%% | geom %5.1f%% | fuzzy %5.1f%% | fuzzy GA %5.1f%% | %.1f s\n', ...
                accepted, mc.N, 100 * mean(A(1:accepted, 1) > 0.5), ...
                100 * mean(G(1:accepted, 1) > 0.5), ...
                100 * mean(F(1:accepted, 1) > 0.5), ...
                100 * mean(F_ga(1:accepted, 1) > 0.5), toc(tic_total));
        else
            fprintf('Progreso %4d/%4d | éxito ack %5.1f%% | geom %5.1f%% | fuzzy %5.1f%% | %.1f s\n', ...
                accepted, mc.N, 100 * mean(A(1:accepted, 1) > 0.5), ...
                100 * mean(G(1:accepted, 1) > 0.5), ...
                100 * mean(F(1:accepted, 1) > 0.5), toc(tic_total));
        end
    end
end

% Recorta todas las matrices al número realmente obtenido.
r.A = A(1:accepted, :);
r.G = G(1:accepted, :);
r.F = F(1:accepted, :);
if has_fc_ga
    r.F_ga = F_ga(1:accepted, :);
end
r.G_pareto = G_pareto(1:accepted, :, :);
r.F_rules = F_rules(1:accepted, :);
r.F_slip_diag = F_slip_diag(1:accepted, :);
r.G_slip_diag = G_slip_diag(1:accepted, :);
r.route_length = route_length(1:accepted);
r.route_turns = route_turns(1:accepted);
r.route_radius_min = route_radius_min(1:accepted);
r.route_seeds = route_seeds(1:accepted);
r.route_attempts = route_attempts(1:accepted);
r.route_mu_mean = route_mu_mean(1:accepted);
r.best = best;
r.n_rutas = accepted;
r.route_attempts_total = route_attempt;
r.generation_failures = generation_failures;
r.elapsed_s = toc(tic_total);
r.common_success = estadisticos.mascara_exito_comun(r.G_pareto, r.F);
if has_fc_ga
    r.common_success = r.common_success & (r.F_ga(:, 1) > 0.5);
end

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
