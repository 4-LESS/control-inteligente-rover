function value = calcular_max_abs(x)
if isempty(x)
    value = NaN;
else
    value = max(abs(x(:)), [], 'omitnan');
end
end
