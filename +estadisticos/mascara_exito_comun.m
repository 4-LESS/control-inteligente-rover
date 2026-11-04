function mask = mascara_exito_comun(Gp, F)
%MASCARA_EXITO_COMUN Rutas completadas por el Fuzzy y por todo el barrido.
%   mask = estadisticos.mascara_exito_comun(G_pareto, F)
%   Gp: N x 16 x n_pareto. F: N x 16. Compara métodos sobre las mismas rutas.
mask = F(:, 1) > 0.5;
for ip = 1:size(Gp, 3)
    mask = mask & (Gp(:, 1, ip) > 0.5);
end
end
