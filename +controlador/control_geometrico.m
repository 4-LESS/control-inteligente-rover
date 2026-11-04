function [v, w, dbg] = control_geometrico(e_d, e_th, kappa_p, d_vert, gc)
%CONTROL_GEOMETRICO Controlador geométrico ICR de referencia.
%   [v, w, dbg] = controlador.control_geometrico(e_d, e_th, kappa_p, d_vert, gc)
%   Feedforward de curvatura + corrección por error de rumbo y lateral sobre el
%   ángulo del ICR; velocidad según la distancia al próximo evento de curvatura.
%   Sin estado interno.
eta_ff = atan(gc.ell * kappa_p);
e_comp = -(e_th + atan(e_d / gc.L_la));
eta = util.limitar(eta_ff + gc.g * e_comp, -pi/2, pi/2);
s = gc.s_min + (gc.s_max - gc.s_min) * ...
    min(1, sqrt(max(0, d_vert) / gc.d_b));
v = s * cos(eta);
w = s * sin(eta) / gc.ell;
dbg = struct('eta', eta, 's', s, 'e_comp', e_comp);
end
