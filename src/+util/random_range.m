function value = random_range(limits, stream)
%RANDOM_RANGE Muestra uniforme en [limits(1), limits(2)].
if nargin < 2 || isempty(stream)
    u = rand;
else
    u = rand(stream);
end
value = limits(1) + (limits(2) - limits(1)) * u;
end
