function [tiempo, error_cm] = tiempo_error_barrido(G, mascara)
%TIEMPO_ERROR_BARRIDO Promedios por velocidad en la muestra seleccionada.
tiempo = reshape(mean(G(mascara,2,:),1), [], 1);
error_cm = 100 * reshape(mean(G(mascara,3,:),1), [], 1);
end
