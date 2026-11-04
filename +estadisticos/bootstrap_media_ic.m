function [mu, ci] = bootstrap_media_ic(x, nboot, seed)
%BOOTSTRAP_MEDIA_IC Media e intervalo de confianza 95% por bootstrap percentil.
%   [mu, ci] = estadisticos.bootstrap_media_ic(x, nboot, seed)
%   Ignora valores no finitos. Reproducible dada la semilla.
x = x(isfinite(x));
if isempty(x)
    mu = NaN;
    ci = [NaN, NaN];
    return;
end
mu = mean(x);
if numel(x) == 1
    ci = [mu, mu];
    return;
end
stream = RandStream('mt19937ar', 'Seed', double(mod(seed, 2^31 - 2) + 1));
boot_means = zeros(1, nboot);
n = numel(x);
for b = 1:nboot
    idx = randi(stream, n, [n, 1]);
    boot_means(b) = mean(x(idx));
end
boot_means = sort(boot_means);
i_low = max(1, min(nboot, ceil(0.025 * nboot)));
i_high = max(1, min(nboot, ceil(0.975 * nboot)));
ci = [boot_means(i_low), boot_means(i_high)];
end
