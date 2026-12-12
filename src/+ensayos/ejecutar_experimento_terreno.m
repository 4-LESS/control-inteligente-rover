function R = ejecutar_experimento_terreno(cfg, opc)
%EJECUTAR_EXPERIMENTO_TERRENO Monte Carlo pareado: terreno plano vs relieve 3D.
%   R = ensayos.ejecutar_experimento_terreno(cfg, opc)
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
% El ajuste genético valida el mismo controlador Dual-TSK que entrena.
if ~isfield(opc, 'tipo_fuzzy'), opc.tipo_fuzzy = 'fuzzy_fis'; end
switch opc.tipo_fuzzy
    case 'fuzzy_fis'
        nombre = 'Triple Sugeno FIS';
    case 'fuzzy'
        nombre = 'Dual-TSK';
    otherwise
        error('Experimento:Controlador', 'Se requiere fuzzy o fuzzy_fis.');
end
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
fprintf('Geometrico s_max: %.2f | %s\n', gc.s_max, nombre);
fprintf('Relieve 3D: amplitud por monticulo %.3f m | monticulos %d\n', ...
    terrain_cfg.amp_max, terrain_cfg.n_bumps);
fprintf('Las cuatro simulaciones de cada ruta comparten ruta, friccion y ruido.\n\n');

while accepted < opc.N && attempt < opc.max_route_attempts
    attempt = attempt + 1;
    [ruta, route_seed] = entorno.intentar_ruta(cfg, base_seed, attempt);
    if isempty(ruta)
        rejected = rejected + 1;
        continue;
    end

    accepted = accepted + 1;

    % Condiciones comunes para los cuatro ensayos de esta ruta.
    cfg_common = cfg_3d;
    min_speed = max(min([gc.s_max, fc.s_near]), 0.05);
    cfg_common.simulacion.T_max = max(cs.T_max, 2.80 * ruta.info.length / min_speed);
    entorno_3d = entorno.crear_entorno(ruta, route_seed, cfg_common.planta, ...
        simulacion.numero_pasos(cfg_common.simulacion));
    entorno_flat = entorno_3d;
    entorno_flat.terrain = entorno.terreno_plano();

    % 1) Geometrico sobre terreno plano.
    H = simulacion.simular('Geometrico - plano', 'geometrico', ...
        cfg_common, ruta, entorno_flat);
    G_flat(accepted, :) = analisis.extraer_metricas(H);

    % 2) Control difuso sobre terreno plano.
    H = simulacion.simular([nombre ' - plano'], opc.tipo_fuzzy, ...
        cfg_common, ruta, entorno_flat);
    F_flat(accepted, :) = analisis.extraer_metricas(H);
    F_diag_flat(accepted, :) = extraer_diagnosticos_fuzzy(H, wheels);

    % 3) Geometrico sobre relieve 3D.
    H = simulacion.simular('Geometrico - 3D', 'geometrico', ...
        cfg_common, ruta, entorno_3d);
    G_3d(accepted, :) = analisis.extraer_metricas(H);

    % 4) Control difuso sobre el MISMO relieve 3D.
    H = simulacion.simular([nombre ' - 3D'], opc.tipo_fuzzy, ...
        cfg_common, ruta, entorno_3d);
    F_3d(accepted, :) = analisis.extraer_metricas(H);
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
R.tipo_fuzzy = opc.tipo_fuzzy;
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

analisis.imprimir_resumen_terreno(R);
end

function d = extraer_diagnosticos_fuzzy(H, wheel_pos_nom)
rules = mean(H.w_speed_rules, 2, 'omitnan')';
diag = analisis.extraer_diag_terreno(H, wheel_pos_nom);
d = [diag(1:2), rules, diag(3:5)];
end
