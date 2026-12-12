function mu_path = generar_perfil_mu(n_path, ds, seed, slip)
%GENERAR_PERFIL_MU Construye parches de fricción suavizados sobre el arco de ruta.
%   mu_path = entorno.generar_perfil_mu(n_path, ds, seed, slip)
%   Devuelve un vector 1xn_path con la fricción local indexada por muestra de
%   ruta. Determinista para una semilla dada.
stream = RandStream('mt19937ar', ...
    'Seed', double(mod(seed + 7919, 2^31 - 2)));
total_length = (n_path - 1) * ds;
s_edges = 0;
mu_values = [];

while s_edges(end) < total_length
    patch_length = util.uniforme_en_rango(slip.patch_len_range, stream);
    mu_values(end + 1) = util.uniforme_en_rango(slip.mu_range, stream); %#ok<AGROW>
    s_edges(end + 1) = s_edges(end) + patch_length; %#ok<AGROW>
end

s = (0:n_path - 1) * ds;
mu_path = zeros(1, n_path);
for k = 1:numel(mu_values)
    idx = s >= s_edges(k) & s < s_edges(k + 1);
    mu_path(idx) = mu_values(k);
end
mu_path(mu_path == 0) = mu_values(end);
window = max(1, round(slip.smooth_len / ds));
if window > 1
    mu_path = movmean(mu_path, window);
end
mu_path = util.limitar(mu_path, slip.mu_range(1), slip.mu_range(2));
end
