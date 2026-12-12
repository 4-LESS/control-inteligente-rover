function y = limitar(x, xmin, xmax)
%LIMITAR Limita valores escalares o matriciales al intervalo indicado.
y = min(max(x, xmin), xmax);
end
