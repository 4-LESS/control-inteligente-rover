function analizar_resultados(r, mc)
%ANALIZAR_RESULTADOS Resumen estadístico y frente no dominado tiempo-error.
%   analisis.analizar_resultados(resultados, cfg.estadisticos.mc)
%   Imprime tasas de éxito y la tabla comparativa sobre la muestra común, y
%   grafica el compromiso tiempo-error con el frente no dominado.
G = r.G;
F = r.F;
Gp = r.G_pareto;
has_a = isfield(r, 'A') && ~isempty(r.A);

fprintf('\n============================================================\n');
fprintf(' ESTADÍSTICA MONTE CARLO (%d RUTAS)\n', r.n_rutas);
fprintf('============================================================\n');
if has_a
    imprimir_tasa_exito('Doble Ackermann', r.A(:, 1));
end
imprimir_tasa_exito('Geométrico ICR', G(:, 1));
imprimir_tasa_exito('Triple Sugeno FIS', F(:, 1));
fprintf('Intentos de generación: %d | Rechazos: %d\n', ...
    r.route_attempts_total, r.generation_failures);

fprintf('\nBARRIDO GEOMÉTRICO Y COMPARACIÓN (solo rutas completadas por todos):\n');
mask = r.common_success;
if sum(mask) < 3
    fprintf('Muestra común insuficiente (%d rutas).\n', sum(mask));
    return;
end

fprintf('Controlador          | Tiempo (s) | e_lat RMS (cm) | Energía (J/m)\n');
fprintf('-----------------------------------------------------------------\n');
if has_a
    mask_a = mask & (r.A(:, 1) > 0.5);
    if any(mask_a)
        Ma = r.A(mask_a, :);
        fprintf('Doble Ackermann Base | %10.2f | %14.3f | %13.3f\n', ...
            mean(Ma(:, 2)), 100 * mean(Ma(:, 3)), mean(Ma(:, 8)));
    end
end
for ip = 1:numel(mc.pareto_s_max_list)
    M = Gp(mask, :, ip);
    fprintf('Geom (s_max=%.2f)    | %10.2f | %14.3f | %13.3f\n', ...
        mc.pareto_s_max_list(ip), mean(M(:, 2)), ...
        100 * mean(M(:, 3)), mean(M(:, 8)));
end
Mf = F(mask, :);
fprintf('Triple Sugeno FIS    | %10.2f | %14.3f | %13.3f\n', ...
    mean(Mf(:, 2)), 100 * mean(Mf(:, 3)), mean(Mf(:, 8)));

% La máscara común evita comparar controladores sobre conjuntos de rutas distintos.
n = numel(mc.pareto_s_max_list);
[t_geom, e_geom] = analisis.tiempo_error_barrido(Gp, mask);
t_fuzzy = mean(F(mask, 2));
e_fuzzy = 100 * mean(F(mask, 3));

points = [t_geom, e_geom; t_fuzzy, e_fuzzy];
has_ack_pt = has_a && any(mask & (r.A(:, 1) > 0.5));
if has_ack_pt
    mask_a = mask & (r.A(:, 1) > 0.5);
    t_ack = mean(r.A(mask_a, 2));
    e_ack = 100 * mean(r.A(mask_a, 3));
    points = [t_ack, e_ack; points];
end
front = analisis.frente_pareto(points);

figure('Name', 'Compromiso tiempo-error / Pareto', 'Color', 'w', ...
    'Position', [120 120 760 500]);
hold on; grid on;
if has_ack_pt
    plot(t_ack, e_ack, 's', 'Color', [0.85 0.35 0.10], ...
        'MarkerSize', 10, 'MarkerFaceColor', [0.85 0.35 0.10], ...
        'DisplayName', 'Doble Ackermann Base');
end
plot(t_geom, e_geom, 'o', 'Color', [0.05 0.30 0.80], ...
    'MarkerFaceColor', [0.05 0.30 0.80], 'DisplayName', 'Geométrico ICR');
plot(t_fuzzy, e_fuzzy, 'p', 'Color', [0.75 0.10 0.65], ...
    'MarkerSize', 13, 'MarkerFaceColor', [0.75 0.10 0.65], ...
    'DisplayName', 'Triple Sugeno FIS');
if size(front, 1) > 1
    plot(front(:, 1), front(:, 2), '-k', 'LineWidth', 1.5, ...
        'DisplayName', 'Frente no dominado');
end
for ip = 1:n
    text(t_geom(ip), e_geom(ip), sprintf('  %.2f', mc.pareto_s_max_list(ip)), ...
        'FontSize', 8, 'VerticalAlignment', 'bottom');
end
xlabel('Tiempo medio (s)');
ylabel('Error lateral RMS medio (cm)');
title('Compromiso tiempo-precisión sobre terreno 3D');
legend('Location', 'best');
end

function imprimir_tasa_exito(label, reached)
if isempty(reached)
    fprintf('%-18s: sin datos\n', label);
else
    fprintf('%-18s: %4d/%4d (%.2f%%)\n', label, ...
        sum(reached > 0.5), numel(reached), 100 * mean(reached > 0.5));
end
end
