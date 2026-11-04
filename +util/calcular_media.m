function value = calcular_media(x)
if isempty(x)
    value = NaN;
else
    value = mean(x(:), 'omitnan');
end
end
