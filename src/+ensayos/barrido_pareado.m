function res = barrido_pareado(cfg, single_tbl)
dt = cfg.simulacion.dt;
N_mc = 25;
base_seed = 20260501;
s_list = cfg.estadisticos.mc.pareto_s_max_list; % [0.30, 0.35, 0.40, 0.45, 0.55]
n_pareto = numel(s_list);
idx_nom = find(abs(s_list - cfg.controlador.gc.s_max) < 1e-9);
assert(isscalar(idx_nom), 'Estudio:VelocidadNominal', ...
    'El barrido debe incluir exactamente una vez la velocidad nominal.');

% Pre-generar las 25 rutas validas deterministicamente
rutas_mc = cell(N_mc, 1);
seeds_mc = zeros(N_mc, 1);
accepted = 0; attempt = 0;
while accepted < N_mc && attempt < cfg.estadisticos.mc.max_route_attempts
    attempt = attempt + 1;
    [r_tmp, this_seed] = entorno.intentar_ruta(cfg, base_seed, attempt);
    if isempty(r_tmp)
        continue;
    end
    accepted = accepted + 1;
    rutas_mc{accepted} = r_tmp;
    seeds_mc(accepted) = this_seed;
end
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
    sd   = seeds_mc(k);
    cfg_t = cfg;
    cfg_t.simulacion.T_max = simulacion.horizonte_barrido(cfg, ruta.info.length);
    n_st = simulacion.numero_pasos(cfg_t.simulacion);
    ent_3d = entorno.crear_entorno(ruta, sd, cfg_t.planta, n_st);
    ent_fl = ent_3d;
    ent_fl.terrain = entorno.terreno_plano();

    % 1) Double Ackermann (3D)
    H = simulacion.simular('Ack', 'ackermann', cfg_t, ruta, ent_3d);
    A_3d(k, :) = analisis.extraer_con_extras(H, dt);

    % 2) Geometric ICR Pareto sweep (3D)
    gp_k = nan(1, 19, n_pareto);
    for ip = 1:n_pareto
        cfg_g = cfg_t;
        cfg_g.controlador.gc.s_max = s_list(ip);
        H = simulacion.simular('Geom', 'geometrico', cfg_g, ruta, ent_3d);
        gp_k(1, :, ip) = analisis.extraer_con_extras(H, dt);
    end
    G_pareto3d(k, :, :) = gp_k;

    % 3) Previous Analytical Dual-TSK (3D)
    H = simulacion.simular('DualTSK', 'fuzzy', cfg_t, ruta, ent_3d);
    Dual_3d(k, :) = analisis.extraer_con_extras(H, dt);

    % 4) Triple Sugeno FIS (3D)
    H_f3 = simulacion.simular('TripleFIS', 'fuzzy_fis', cfg_t, ruta, ent_3d);
    FIS_3d(k, :) = analisis.extraer_con_extras(H_f3, dt);
    FIS_diag_3d(k, :) = analisis.extraer_diag_terreno(H_f3, wheels_nom);

    % 5) Geometric ICR Nominal (Flat)
    H = simulacion.simular('GeomFlat', 'geometrico', cfg_t, ruta, ent_fl);
    G_flat(k, :) = analisis.extraer_con_extras(H, dt);

    % 6) Triple Sugeno FIS (Flat)
    H_ff = simulacion.simular('FISFlat', 'fuzzy_fis', cfg_t, ruta, ent_fl);
    FIS_flat(k, :) = analisis.extraer_con_extras(H_ff, dt);
    FIS_diag_flat(k, :) = analisis.extraer_diag_terreno(H_ff, wheels_nom);
end
elapsed_mc = toc(tic_mc);
fprintf('Completed 25 routes in %.1f s.\n\n', elapsed_mc);

res = analisis.resumir_barrido(single_tbl, A_3d, G_pareto3d, Dual_3d, FIS_3d, ...
    G_flat, FIS_flat, FIS_diag_flat, FIS_diag_3d, s_list, seeds_mc, idx_nom);
end
