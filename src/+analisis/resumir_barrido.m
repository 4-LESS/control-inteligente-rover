function res = resumir_barrido(res, velocidad_nominal)
%RESUMIR_BARRIDO Compara todos los intentos, incluidos los que agotan el tiempo.
n = numel(res.seeds_mc);
idx = find(abs(res.s_list - velocidad_nominal) < 1e-9);
assert(isscalar(idx), 'Estudio:VelocidadNominal', 'Se requiere una velocidad nominal única.');
G = res.G_pareto3d(:,:,idx);
res.mask_common_3d = true(n,1);
res.mask_pair = true(n,1);

fprintf('\n=== 3D MONTE CARLO (all %d routes) ===\n', n);
fprintf('%-26s | %6s | %7s | %9s | %7s | %8s | %7s | %7s\n', ...
    'Controller', 'Succ%', 'T [s]', 'RMS [cm]', 'ITSE', 'E [J/m]', 'Ppk[W]', 'Srv[deg]');
imprimir_fila('Double Ackermann', res.A_3d);
for i = 1:numel(res.s_list)
    etiqueta = sprintf('Geometric ICR (%.2f m/s)', res.s_list(i));
    if i == idx, etiqueta = [etiqueta ' *']; end
    imprimir_fila(etiqueta, res.G_pareto3d(:,:,i));
end
imprimir_fila('Previous Dual-TSK', res.Dual_3d);
imprimir_fila('Triple Sugeno FIS', res.FIS_3d);
fprintf('* Nominal speed. Flat runs below use the same routes.\n');
imprimir_fila('Geometric ICR (flat)', res.G_flat);
imprimir_fila('Triple Sugeno FIS (flat)', res.FIS_flat);

res.d_geom_rms = cambio_rms(G, res.G_flat, 'geometrico');
res.d_fis_rms = cambio_rms(res.FIS_3d, res.FIS_flat, 'fuzzy_fis');
formato = 'FIS %s: rho=%.3f | mu_slip=%.3f | wheel_disp=%.3fcm | pitch=%.2fdeg | roll=%.2fdeg\n';
fprintf(formato, 'flat', mean(res.FIS_diag_flat,1));
fprintf(formato, '3D', mean(res.FIS_diag_3d,1));
end

function cambio = cambio_rms(relieve, plano, tipo)
% Restar por semilla antes de remuestrear preserva el emparejamiento.
[media, ic] = analisis.degradacion_rms(100 * (relieve(:,3) - plano(:,3)), tipo);
cambio = [media, ic(1), ic(2)];
fprintf('Delta RMS (3D-flat) %s: %+.3f cm [95%% CI %+.2f, %+.2f]\n', tipo, cambio);
end

function imprimir_fila(nombre, M)
fprintf('%-26s | %5.1f%% | %7.2f | %9.3f | %7.3f | %8.3f | %7.2f | %7.3f\n', ...
    nombre, 100*mean(M(:,1)>0.5), mean(M(:,2)), 100*mean(M(:,3)), ...
    mean(M(:,17)), mean(M(:,8)), mean(M(:,18)), mean(M(:,6)));
end
