function graficar_resultados_terreno(R, opc)
%GRAFICAR_RESULTADOS_TERRENO Figuras del experimento plano vs relieve 3D.
%   estadisticos.graficar_resultados_terreno(R, opc)
%   opc.bootstrap_replicates controla las réplicas de los intervalos.
% Figura 1: medias de los controladores en cada tipo de terreno.
mask_flat = R.G_flat(:, 1) > 0.5 & R.F_flat(:, 1) > 0.5;
mask_3d = R.G_3d(:, 1) > 0.5 & R.F_3d(:, 1) > 0.5;

if ~any(mask_flat) || ~any(mask_3d)
    warning('No hay suficientes rutas exitosas para generar los graficos de resumen.');
    return;
end

figure('Name', 'Adaptabilidad: plano vs 3D', 'Color', 'w', ...
    'Position', [80 80 1200 430]);
tiledlayout(1, 3, 'Padding', 'compact', 'TileSpacing', 'compact');

plot_metric_tile(2, R, mask_flat, mask_3d, 'Tiempo medio (s)', 1);
plot_metric_tile(3, R, mask_flat, mask_3d, 'Error lateral RMS (cm)', 100);
plot_metric_tile(8, R, mask_flat, mask_3d, 'Energia por distancia (J/m)', 1);
sgtitle('Comparacion pareada: terreno plano y relieve 3D');

% Figura 2: efecto del relieve calculado por ruta, usando solo la interseccion
% de rutas completadas por los cuatro ensayos.
mask = R.common_success;
if sum(mask) >= 3
    figure('Name', 'Sensibilidad al relieve', 'Color', 'w', ...
        'Position', [100 100 1100 400]);
    tiledlayout(1, 3, 'Padding', 'compact', 'TileSpacing', 'compact');

    delta_g = [R.G_3d(mask, 2) - R.G_flat(mask, 2), ...
        100 * (R.G_3d(mask, 3) - R.G_flat(mask, 3)), ...
        R.G_3d(mask, 8) - R.G_flat(mask, 8)];
    delta_f = [R.F_3d(mask, 2) - R.F_flat(mask, 2), ...
        100 * (R.F_3d(mask, 3) - R.F_flat(mask, 3)), ...
        R.F_3d(mask, 8) - R.F_flat(mask, 8)];

    plot_delta_tile(delta_g(:, 1), delta_f(:, 1), 'Delta tiempo (s)', opc, R.bootstrap_seed, 11);
    plot_delta_tile(delta_g(:, 2), delta_f(:, 2), 'Delta error RMS (cm)', opc, R.bootstrap_seed, 12);
    plot_delta_tile(delta_g(:, 3), delta_f(:, 3), 'Delta energia (J/m)', opc, R.bootstrap_seed, 13);
    sgtitle(sprintf('Efecto del relieve: 3D - plano (n = %d rutas)', sum(mask)));
end

% Figura 3: evidencia de actividad de la adaptacion Fuzzy y desplazamiento
% fisico de las ruedas. Las reglas se describen en el controlador Dual-TSK.
if sum(mask) >= 3
    d0 = mean(R.F_diag_flat(mask, :), 1, 'omitnan');
    d3 = mean(R.F_diag_3d(mask, :), 1, 'omitnan');
    figure('Name', 'Diagnosticos de adaptacion Fuzzy', 'Color', 'w', ...
        'Position', [120 120 1100 400]);
    tiledlayout(1, 3, 'Padding', 'compact', 'TileSpacing', 'compact');

    nexttile;
    bar([d0(2), d3(2)]);
    set(gca, 'XTickLabel', {'Fuzzy'});
    legend({'Plano', '3D'}, 'Location', 'best');
    ylabel('mu_{slip} medio');
    title('Adaptacion estimada al deslizamiento');
    grid on;

    nexttile;
    bar([d0(3:6); d3(3:6)]', 'grouped');
    set(gca, 'XTickLabel', {'R1 rapida', 'R2 estres', ...
        'R3 curva', 'R4 curva/estres'});
    xtickangle(15);
    legend({'Plano', '3D'}, 'Location', 'best');
    ylabel('Activacion media');
    title('Activacion de reglas Dual-TSK');
    grid on;

    nexttile;
    bar([d0(7), d3(7)]);
    set(gca, 'XTickLabel', {'Fuzzy'});
    legend({'Plano', '3D'}, 'Location', 'best');
    ylabel('Desplazamiento medio (cm)');
    title('Proyeccion XY de las ruedas');
    grid on;
end
end

function plot_metric_tile(metric_idx, R, mask_flat, mask_3d, label, scale)
nexttile;
values = [ ...
    mean(R.G_flat(mask_flat, metric_idx)) * scale, ...
    mean(R.F_flat(mask_flat, metric_idx)) * scale; ...
    mean(R.G_3d(mask_3d, metric_idx)) * scale, ...
    mean(R.F_3d(mask_3d, metric_idx)) * scale];
bar(values, 'grouped');
grid on;
set(gca, 'XTickLabel', {sprintf('Plano (n=%d)', sum(mask_flat)), ...
    sprintf('3D (n=%d)', sum(mask_3d))});
ylabel(label);
legend({'Geometrico', 'Fuzzy Dual-TSK'}, 'Location', 'best');
end

function plot_delta_tile(delta_g, delta_f, label, opc, seed_base, seed_offset)
nexttile;
[mg, cig] = estadisticos.bootstrap_media_ic(delta_g, opc.bootstrap_replicates, seed_base + seed_offset);
[mf, cif] = estadisticos.bootstrap_media_ic(delta_f, opc.bootstrap_replicates, seed_base + seed_offset + 1);
means = [mg, mf];
lo = means - [cig(1), cif(1)];
hi = [cig(2), cif(2)] - means;
errorbar(1:2, means, lo, hi, 'o', 'LineWidth', 1.5, 'MarkerSize', 7);
hold on;
yline(0, '--k');
xlim([0.5, 2.5]);
set(gca, 'XTick', 1:2, 'XTickLabel', {'Geometrico', 'Fuzzy'});
ylabel(label);
grid on;
end
