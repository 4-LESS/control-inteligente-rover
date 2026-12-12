function [idx, e_d, e_th, theta_ref] = localizar_en_ruta(pose, ruta, idx_prev, search_ahead)
%LOCALIZAR_EN_RUTA Punto de ruta más cercano y errores de seguimiento.
%   [idx, e_d, e_th, theta_ref] = simulacion.localizar_en_ruta(pose, ruta, ...
%       idx_prev, search_ahead)
%
%   Busca el punto más cercano en la ventana [idx_prev, idx_prev + search_ahead]
%   (avance monótono) y calcula el error lateral e_d (con signo, respecto de la
%   normal de la ruta) y el error de rumbo e_th envuelto a [-pi, pi].
%   Usa la pose recibida tal cual (pose ideal, sin estimador).
n_path = size(ruta.path, 2);
idx_end = min(n_path, idx_prev + search_ahead);
indices = idx_prev:idx_end;
distances = hypot(ruta.path(1, indices) - pose(1), ruta.path(2, indices) - pose(2));
[~, relative_idx] = min(distances);
idx = indices(relative_idx);

theta_ref = ruta.theta(idx);
normal_ref = [-sin(theta_ref); cos(theta_ref)];
e_d = (pose(1:2) - ruta.path(:, idx))' * normal_ref;
e_th = atan2(sin(pose(3) - theta_ref), cos(pose(3) - theta_ref));
end
