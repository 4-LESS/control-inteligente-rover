function frente = frente_pareto(puntos)
%FRENTE_PARETO Minimiza tiempo y error, conservando los empates.
activo = true(size(puntos,1),1);
for i = 1:size(puntos,1)
    domina = all(puntos <= puntos(i,:), 2) & any(puntos < puntos(i,:), 2);
    activo(i) = ~any(domina);
end
frente = sortrows(puntos(activo,:), 1);
end
