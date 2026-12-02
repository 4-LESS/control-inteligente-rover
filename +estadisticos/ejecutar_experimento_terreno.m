function R = ejecutar_experimento_terreno(cfg, opc)
%EJECUTAR_EXPERIMENTO_TERRENO Monte Carlo pareado: terreno plano vs relieve 3D.
%   R = estadisticos.ejecutar_experimento_terreno(cfg, opc)
%
%   Compara Geométrico (gc.s_max nominal) y Fuzzy completo en dos plantas:
%   terreno plano y relieve 3D. Cada ruta se genera una vez y sus cuatro
%   simulaciones comparten ruta, fricción y ruido de giroscopio; solo cambia
%   entorno.terrain. Los controladores no reciben alturas, articulación,
%   posiciones efectivas ni ángulos físicos de servo.
%
%   cfg  Struct con .planta, .controlador, .simulacion y .estadisticos.
%   opc  N, seed, progress_every, max_route_attempts, bootstrap_replicates.
gc = cfg.controlador.gc;
fc = cfg.controlador.fc;
cs = cfg.simulacion;
route_cfg = cfg.estadisticos.route;
R_min = cfg.planta.p.R_min;
wheels = cfg.planta.wheel_pos_local;

if opc.N < 1 || opc.N ~= floor(opc.N)
    error('Experimento:N', 'opc.N debe ser un entero positivo.');
end
if opc.bootstrap_replicates < 100
    warning('Se recomienda usar al menos 1000 replicas bootstrap.');
end

if ischar(opc.seed) && strcmpi(opc.seed, 'shuffle')
    rng('shuffle');
    base_seed = randi(2^31 - 2);
else
    base_seed = double(opc.seed);
end

n_metrics = 16;
G_flat = nan(opc.N, n_metrics);
F_flat = nan(opc.N, n_metrics);
G_3d = nan(opc.N, n_metrics);
F_3d = nan(opc.N, n_metrics);

% Diagnosticos Fuzzy: [rho, mu_slip, w1..w4, desplazamiento_ruedas_cm,
%                      pitch_abs_deg, roll_abs_deg].
F_diag_flat = nan(opc.N, 9);
F_diag_3d = nan(opc.N, 9);

route_seeds = nan(opc.N, 1);
route_lengths = nan(opc.N, 1);
route_attempts = nan(opc.N, 1);
accepted = 0;
attempt = 0;
rejected = 0;
tic_total = tic;

% Ambos escenarios comparten el entorno; solo se anula el relieve en el plano.
cfg_3d = cfg;
cfg_3d.planta.terrain3d.enable = true;
terrain_cfg = cfg_3d.planta.terrain3d;

fprintf('\n============================================================\n');
fprintf(' ADAPTABILIDAD: TERRENO PLANO vs RELIEVE 3D\n');
fprintf('============================================================\n');
fprintf('Rutas objetivo: %d | Semilla base: %.0f\n', opc.N, base_seed);
fprintf('Geometrico s_max: %.2f | Fuzzy Dual-TSK: completo\n', gc.s_max);
fprintf('Relieve 3D: amplitud por monticulo %.3f m | monticulos %d\n', ...
    terrain_cfg.amp_max, terrain_cfg.n_bumps);
fprintf('Las cuatro simulaciones de cada ruta comparten ruta, friccion y ruido.\n\n');

while accepted < opc.N && attempt < opc.max_route_attempts
    attempt = attempt + 1;
    route_seed = mod(base_seed + attempt * 104729, 2^31 - 2) + 1;
    route_cfg.seed = route_seed;

    try
        ruta = estadisticos.generar_ruta_semialeatoria( ...
            route_cfg, cs.initial_pose, R_min);
    catch ME
        rejected = rejected + 1;
        if rejected == 1
            warning('Primera ruta rechazada: %s', ME.message);
        end
        continue;
    end

    accepted = accepted + 1;

    % Condiciones comunes para los cuatro ensayos de esta ruta.
    cfg_common = cfg_3d;
    min_speed = max(min([gc.s_max, fc.s_near]), 0.05);
    cfg_common.simulacion.T_max = max(cs.T_max, 2.80 * ruta.info.length / min_speed);
    entorno_3d = planta.crear_entorno(ruta, route_seed, cfg_common.planta, ...
        simulacion.numero_pasos(cfg_common.simulacion));
    entorno_flat = entorno_3d;
    entorno_flat.terrain = planta.terreno_plano();

    % 1) Geometrico sobre terreno plano.
    H = simulacion.simular('Geometrico - plano', 'geometrico', ...
        cfg_common, ruta, entorno_flat);
    G_flat(accepted, :) = estadisticos.extraer_metricas(H);

    % 2) Triple Sugeno FIS sobre terreno plano.
    H = simulacion.simular('Triple Sugeno FIS - plano', 'fuzzy_fis', ...
        cfg_common, ruta, entorno_flat);
    F_flat(accepted, :) = estadisticos.extraer_metricas(H);
    F_diag_flat(accepted, :) = extraer_diagnosticos_fuzzy(H, wheels);

    % 3) Geometrico sobre relieve 3D.
    H = simulacion.simular('Geometrico - 3D', 'geometrico', ...
        cfg_common, ruta, entorno_3d);
    G_3d(accepted, :) = estadisticos.extraer_metricas(H);

    % 4) Triple Sugeno FIS sobre el MISMO relieve 3D.
    H = simulacion.simular('Triple Sugeno FIS - 3D', 'fuzzy_fis', ...
        cfg_common, ruta, entorno_3d);
    F_3d(accepted, :) = estadisticos.extraer_metricas(H);
    F_diag_3d(accepted, :) = extraer_diagnosticos_fuzzy(H, wheels);

    route_seeds(accepted) = route_seed;
    route_lengths(accepted) = ruta.info.length;
    route_attempts(accepted) = ruta.info.attempt;

    if mod(accepted, opc.progress_every) == 0 || accepted == opc.N
        fprintf(['Progreso %4d/%4d | exito plano G/F: %5.1f/%5.1f%% | ' ...
                 'exito 3D G/F: %5.1f/%5.1f%% | %.1f s\n'], ...
            accepted, opc.N, ...
            100 * mean(G_flat(1:accepted, 1), 'omitnan'), ...
            100 * mean(F_flat(1:accepted, 1), 'omitnan'), ...
            100 * mean(G_3d(1:accepted, 1), 'omitnan'), ...
            100 * mean(F_3d(1:accepted, 1), 'omitnan'), toc(tic_total));
    end
end

% Recorte por si se agotaron los intentos de generacion.
R.G_flat = G_flat(1:accepted, :);
R.F_flat = F_flat(1:accepted, :);
R.G_3d = G_3d(1:accepted, :);
R.F_3d = F_3d(1:accepted, :);
R.F_diag_flat = F_diag_flat(1:accepted, :);
R.F_diag_3d = F_diag_3d(1:accepted, :);
R.route_seeds = route_seeds(1:accepted);
R.route_lengths = route_lengths(1:accepted);
R.route_attempts = route_attempts(1:accepted);
R.n_routes = accepted;
R.attempts_total = attempt;
R.rejected_routes = rejected;
R.elapsed_s = toc(tic_total);
R.common_success = R.G_flat(:, 1) > 0.5 & R.F_flat(:, 1) > 0.5 & ...
    R.G_3d(:, 1) > 0.5 & R.F_3d(:, 1) > 0.5;
R.bootstrap_replicates = opc.bootstrap_replicates;
R.bootstrap_seed = base_seed + 9871;
R.gc_s_max = gc.s_max;
R.terrain_cfg = terrain_cfg;

if accepted < opc.N
    warning('Solo se generaron %d de %d rutas.', accepted, opc.N);
end

estadisticos.imprimir_resumen_terreno(R);
end

function d = extraer_diagnosticos_fuzzy(H, wheel_pos_nom)
rules = mean(H.w_speed_rules, 2, 'omitnan')';
rho = mean(H.rho_est, 'omitnan');
mu_slip = mean(H.mu_slip, 'omitnan');

if isempty(H.wheel_pos_eff)
    wheel_displacement_cm = NaN;
else
    n = size(H.wheel_pos_eff, 3);
    delta_pos = H.wheel_pos_eff - repmat(wheel_pos_nom, 1, 1, n);
    displacement = sqrt(sum(delta_pos.^2, 1));
    wheel_displacement_cm = 100 * mean(displacement(:), 'omitnan');
end

if isempty(H.pitch_roll)
    mean_pitch_deg = NaN;
    mean_roll_deg = NaN;
else
    mean_pitch_deg = rad2deg(mean(abs(H.pitch_roll(1, :)), 'omitnan'));
    mean_roll_deg = rad2deg(mean(abs(H.pitch_roll(2, :)), 'omitnan'));
end

d = [rho, mu_slip, rules, wheel_displacement_cm, ...
     mean_pitch_deg, mean_roll_deg];
end
