function y = smoothstep(x)
%SMOOTHSTEP Transición cúbica suave entre 0 y 1.
x = min(max(x, 0), 1);
y = x.^2 .* (3 - 2*x);
end
