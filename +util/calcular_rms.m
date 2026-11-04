function value = calcular_rms(x)
if isempty(x)
    value = NaN;
else
    value = sqrt(mean(x(:).^2, 'omitnan'));
end
end
