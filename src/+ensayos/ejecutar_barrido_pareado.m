function res = ejecutar_barrido_pareado(cfg)
%EJECUTAR_BARRIDO_PAREADO Usa la misma ruta, fricción y ruido en ambos terrenos.
dt = cfg.simulacion.dt;
N_mc = 25;
base_seed = 20260501;
s_list = cfg.estadisticos.mc.pareto_s_max_list; % [0.30, 0.35, 0.40, 0.45, 0.55]
n_pareto = numel(s_list);
[rutas_mc, seeds_mc, attempt] = entorno.generar_rutas(cfg, base_seed, N_mc);
accepted = numel(rutas_mc);
assert(accepted == N_mc, 'Estudio:RutasInsuficientes', ...
    'Se obtuvieron %d de %d rutas en %d intentos.', accepted, N_mc, attempt);

fprintf('\n=== PART 2 & 3: RUNNING 25-ROUTE 3D MONTE CARLO + FLAT vs 3D PAIRED ===\n');
tic_mc = tic;

% Preasignar salidas (16 metricas + 3 extras: [ITSE, P_peak, E_total])
A_3d       = nan(N_mc, 19);
G_pareto3d = nan(N_mc, 19, n_pareto);
Dual_3d    = nan(N_mc, 19);
FIS_3d     = nan(N_mc, 19);

G_flat     = nan(N_mc, 19);
FIS_flat   = nan(N_mc, 19);
FIS_diag_flat = nan(N_mc, 5); % [rho, mu_slip, wheel_disp_cm, pitch_deg, roll_deg]
FIS_diag_3d   = nan(N_mc, 5);

wheels_nom = cfg.planta.wheel_pos_local;

parfor k = 1:N_mc
    ruta = rutas_mc{k};
    [cfg_t, ent_3d] = entorno.preparar_barrido(cfg, ruta, seeds_mc(k));
    ent_fl = ent_3d;
    ent_fl.terrain = entorno.terreno_plano();

    % 1) Double Ackermann (3D)
    H = simulacion.simular('Ack', 'ackermann', cfg_t, ruta, ent_3d);
    A_3d(k, :) = analisis.extraer_metricas_estudio(H, dt);

    % 2) Geometric ICR Pareto sweep (3D)
    G_pareto3d(k, :, :) = ensayos.barrer_velocidades(cfg_t, ruta, ent_3d);

    % 3) Previous Analytical Dual-TSK (3D)
    H = simulacion.simular('DualTSK', 'fuzzy', cfg_t, ruta, ent_3d);
    Dual_3d(k, :) = analisis.extraer_metricas_estudio(H, dt);

    % 4) Triple Sugeno FIS (3D)
    H_f3 = simulacion.simular('TripleFIS', 'fuzzy_fis', cfg_t, ruta, ent_3d);
    FIS_3d(k, :) = analisis.extraer_metricas_estudio(H_f3, dt);
    FIS_diag_3d(k, :) = analisis.extraer_diagnostico_terreno(H_f3, wheels_nom);

    % 5) Geometric ICR Nominal (Flat)
    H = simulacion.simular('GeomFlat', 'geometrico', cfg_t, ruta, ent_fl);
    G_flat(k, :) = analisis.extraer_metricas_estudio(H, dt);

    % 6) Triple Sugeno FIS (Flat)
    H_ff = simulacion.simular('FISFlat', 'fuzzy_fis', cfg_t, ruta, ent_fl);
    FIS_flat(k, :) = analisis.extraer_metricas_estudio(H_ff, dt);
    FIS_diag_flat(k, :) = analisis.extraer_diagnostico_terreno(H_ff, wheels_nom);
end
elapsed_mc = toc(tic_mc);
fprintf('Completed 25 routes in %.1f s.\n\n', elapsed_mc);

res = struct('A_3d', A_3d, 'G_pareto3d', G_pareto3d, 'Dual_3d', Dual_3d, ...
    'FIS_3d', FIS_3d, 'G_flat', G_flat, 'FIS_flat', FIS_flat, ...
    'FIS_diag_flat', FIS_diag_flat, 'FIS_diag_3d', FIS_diag_3d, ...
    's_list', s_list, 'seeds_mc', seeds_mc);
end
