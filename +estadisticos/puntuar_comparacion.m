function [score, fuzzy_dominates] = puntuar_comparacion(G, F, weights, tolerance)
%PUNTUAR_COMPARACION Compara métricas a minimizar entre Geométrico y Fuzzy.
%   [score, fuzzy_dominates] = estadisticos.puntuar_comparacion(G, F, weights, tol)
%   G, F: vectores de 16 métricas (extraer_metricas). score es la mejora
%   relativa ponderada (positiva si el Fuzzy mejora). Dominancia aproximada:
%   no empeorar más que tol en ninguna métrica y mejorar al menos una por
%   encima de tol.
idx = [2 3 4 5 6 8 12 13 14 15 16];
g = G(idx);
f = F(idx);
relative_gain = (g - f) ./ max(abs(g), 1e-9);
relative_gain(~isfinite(relative_gain)) = 0;
score = sum(weights(:)' .* relative_gain);
fuzzy_dominates = all(relative_gain >= -tolerance) && ...
    any(relative_gain > tolerance);
end
