function imprimir_resumen_terreno(R)
%IMPRIMIR_RESUMEN_TERRENO Tablas del experimento plano vs relieve 3D.
%   estadisticos.imprimir_resumen_terreno(R)
%   R es la salida de estadisticos.ejecutar_experimento_terreno. Imprime éxito,
%   métricas medias, ventaja del Fuzzy, efecto del relieve con IC bootstrap,
%   interacción y diagnósticos del Fuzzy.
fprintf('\n============================================================\n');
fprintf(' RESULTADOS: PLANO vs TERRENO 3D (%d RUTAS)\n', R.n_routes);
fprintf('============================================================\n');
fprintf('Tiempo total: %.1f s | Intentos: %d | Rechazos: %d\n', ...
    R.elapsed_s, R.attempts_total, R.rejected_routes);

imprimir_condicion('TERRENO PLANO', R.G_flat, R.F_flat);
imprimir_condicion('TERRENO 3D', R.G_3d, R.F_3d);

fprintf('\nVENTAJA DEL FUZZY SOBRE GEOMETRICO (porcentaje positivo = Fuzzy menor):\n');
print_paired_advantage('Plano', R.G_flat, R.F_flat);
print_paired_advantage('3D', R.G_3d, R.F_3d);

mask = R.common_success;
fprintf('\nEFECTO DEL RELIEVE (3D - plano; mismas rutas exitosas en los cuatro casos):\n');
fprintf('Rutas comunes: %d/%d\n', sum(mask), R.n_routes);
if sum(mask) >= 3
    B = R.bootstrap_replicates;
    seed = R.bootstrap_seed;
    print_terrain_delta('Geometrico', R.G_flat(mask, :), R.G_3d(mask, :), B, seed);
    print_terrain_delta('Fuzzy', R.F_flat(mask, :), R.F_3d(mask, :), B, seed + 1);
    print_interaccion_terreno(R.G_flat(mask, :), R.G_3d(mask, :), ...
        R.F_flat(mask, :), R.F_3d(mask, :), B, seed + 2);
else
    fprintf('Muestra insuficiente para cuantificar el efecto pareado del relieve.\n');
end

if sum(mask) >= 3
    fprintf('\nDIAGNOSTICOS DEL FUZZY (media sobre rutas comunes):\n');
    d0 = mean(R.F_diag_flat(mask, :), 1, 'omitnan');
    d3 = mean(R.F_diag_3d(mask, :), 1, 'omitnan');
    fprintf('rho estimado             | plano %.3f | 3D %.3f\n', d0(1), d3(1));
    fprintf('mu_slip                  | plano %.3f | 3D %.3f\n', d0(2), d3(2));
    fprintf('Desplazamiento ruedas    | plano %.3f cm | 3D %.3f cm\n', d0(7), d3(7));
    fprintf('Pitch absoluto medio     | plano %.3f deg | 3D %.3f deg\n', d0(8), d3(8));
    fprintf('Roll absoluto medio      | plano %.3f deg | 3D %.3f deg\n', d0(9), d3(9));
    fprintf('Activacion reglas [R1 R2 R3 R4]:\n');
    fprintf('  Plano: %.3f  %.3f  %.3f  %.3f\n', d0(3:6));
    fprintf('  3D:    %.3f  %.3f  %.3f  %.3f\n', d3(3:6));
end
end

function imprimir_condicion(label, G, F)
mask = G(:, 1) > 0.5 & F(:, 1) > 0.5;
fprintf('\n%s\n', label);
fprintf('Exito Geometrico: %d/%d (%.1f%%) | Fuzzy: %d/%d (%.1f%%)\n', ...
    sum(G(:, 1) > 0.5), numel(G(:, 1)), 100 * mean(G(:, 1) > 0.5), ...
    sum(F(:, 1) > 0.5), numel(F(:, 1)), 100 * mean(F(:, 1) > 0.5));
if sum(mask) == 0
    fprintf('No hay rutas completadas por ambos controladores.\n');
    return;
end
fprintf('Metricas sobre rutas completadas por ambos (n=%d):\n', sum(mask));
fprintf('Controlador  | Tiempo (s) | Error RMS (cm) | Energia (J/m)\n');
fprintf('----------------------------------------------------------\n');
fprintf('Geometrico   | %10.2f | %14.3f | %13.3f\n', ...
    mean(G(mask, 2)), 100 * mean(G(mask, 3)), mean(G(mask, 8)));
fprintf('Fuzzy DualTSK| %10.2f | %14.3f | %13.3f\n', ...
    mean(F(mask, 2)), 100 * mean(F(mask, 3)), mean(F(mask, 8)));
end

function print_paired_advantage(label, G, F)
mask = G(:, 1) > 0.5 & F(:, 1) > 0.5;
if sum(mask) < 2
    fprintf('%-8s: muestra insuficiente.\n', label);
    return;
end
idx = [2, 3, 8];
unit = {'tiempo', 'error RMS', 'energia'};
fprintf('%-8s | ', label);
for k = 1:numel(idx)
    gain = 100 * mean((G(mask, idx(k)) - F(mask, idx(k))) ./ ...
        max(abs(G(mask, idx(k))), eps), 'omitnan');
    fprintf('%s: %+6.2f%%', unit{k}, gain);
    if k < numel(idx), fprintf(' | '); end
end
fprintf('\n');
end

function print_terrain_delta(label, M_flat, M_3d, nboot, seed)
% Diferencias pareadas; positivo significa que la métrica aumenta en 3D.
delta_time = M_3d(:, 2) - M_flat(:, 2);
delta_error_cm = 100 * (M_3d(:, 3) - M_flat(:, 3));
delta_energy = M_3d(:, 8) - M_flat(:, 8);

fprintf('\n%s:\n', label);
print_delta_ci('Tiempo', delta_time, 's', nboot, seed);
print_delta_ci('Error lateral RMS', delta_error_cm, 'cm', nboot, seed + 1);
print_delta_ci('Energia por metro', delta_energy, 'J/m', nboot, seed + 2);
end

function print_delta_ci(label, x, unit, nboot, seed)
[mu, ci] = estadisticos.bootstrap_media_ic(x, nboot, seed);
fprintf('  %-20s: %+8.3f %s (IC95%% [%+.3f, %+.3f])\n', ...
    label, mu, unit, ci(1), ci(2));
end

function print_interaccion_terreno(G0, G3, F0, F3, nboot, seed)
% Diferencia de diferencias: (Fuzzy_3D-Fuzzy_plano) - (Geom_3D-Geom_plano).
% Un resultado negativo indica que el Fuzzy sufre un incremento menor al
% pasar a terreno 3D respecto del incremento observado en el Geometrico.
d_time = (F3(:, 2) - F0(:, 2)) - (G3(:, 2) - G0(:, 2));
d_error = 100 * ((F3(:, 3) - F0(:, 3)) - (G3(:, 3) - G0(:, 3)));
d_energy = (F3(:, 8) - F0(:, 8)) - (G3(:, 8) - G0(:, 8));

fprintf('\nINTERACCION (penalizacion Fuzzy menos penalizacion Geometrica):\n');
print_delta_ci('Tiempo', d_time, 's', nboot, seed);
print_delta_ci('Error lateral RMS', d_error, 'cm', nboot, seed + 1);
print_delta_ci('Energia por metro', d_energy, 'J/m', nboot, seed + 2);
fprintf('  Interpretacion: valores negativos favorecen la robustez relativa del Fuzzy.\n');
end
