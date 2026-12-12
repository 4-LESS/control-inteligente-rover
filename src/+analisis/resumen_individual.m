function single_tbl = resumen_individual(H_list, dt, seed_single, ruta11)
names  = {'Double Ackermann', 'Geometric ICR', 'Previous Dual-TSK', 'Triple Sugeno FIS'};

fprintf('\n=== PART 1: SINGLE-RUN 3D METRICS (seed = %d, L = %.2f m) ===\n', seed_single, ruta11.info.length);
fprintf('%-20s | %6s | %7s | %7s | %6s | %6s | %7s | %7s | %7s | %6s | %7s | %6s\n', ...
    'Controller', 'T[s]', 'RMS[cm]', 'Max[cm]', 'IAE', 'ISE', 'ITAE', 'ITSE', 'E[J/m]', 'P[W]', 'Ppk[W]', 'Srv[deg]');
fprintf('%s\n', repmat('-', 1, 122));

single_tbl = struct();
for i = 1:numel(H_list)
    H = H_list{i};
    n = H.n_steps;
    t = (0:n-1) * dt;
    ed = H.e_d(1:n);
    m = analisis.extraer_metricas(H);
    p_pk = max(H.P_fight(1:n));
    iae = sum(abs(ed))*dt; ise = sum(ed.^2)*dt;
    itae = sum(t.*abs(ed))*dt; itse = sum(t.*(ed.^2))*dt;

    fprintf('%-20s | %6.2f | %7.3f | %7.2f | %6.3f | %6.4f | %7.2f | %7.3f | %7.3f | %6.3f | %7.2f | %6.3f\n', ...
        names{i}, H.elapsed_time, 100*m(3), 100*m(4), iae, ise, itae, itse, m(8), m(9), p_pk, m(6));

    single_tbl(i).name = names{i};
    single_tbl(i).time = H.elapsed_time;
    single_tbl(i).rms_cm = 100*m(3);
    single_tbl(i).max_cm = 100*m(4);
    single_tbl(i).yaw_rms = m(5);
    single_tbl(i).iae = iae;
    single_tbl(i).ise = ise;
    single_tbl(i).itae = itae;
    single_tbl(i).itse = itse;
    single_tbl(i).e_total = H.E_fight(n);
    single_tbl(i).e_per_m = m(8);
    single_tbl(i).p_mean = m(9);
    single_tbl(i).p_peak = p_pk;
    single_tbl(i).srv_rms = m(6);
    single_tbl(i).e_wheels = sum(H.P_wheel_fight(:, 1:n), 2) * dt;
end

fprintf('\n--- Per-Wheel Fight Energy [J] (FL, FR, ML, MR, RL, RR) ---\n');
for i = 1:numel(H_list)
    ew = single_tbl(i).e_wheels;
    fprintf('%-20s: [%.2f, %.2f, %.2f, %.2f, %.2f, %.2f] | Total = %.2f J\n', ...
        names{i}, ew(1), ew(2), ew(3), ew(4), ew(5), ew(6), sum(ew));
end

end
