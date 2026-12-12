function row = extraer_metricas_estudio(H, dt)
m = analisis.extraer_metricas(H);
n = max(1, H.n_steps);
t = (0:n-1) * dt;
ed = H.e_d(1:n);
itse = sum(t .* (ed.^2)) * dt;
p_pk = max(H.P_fight(1:n));
if numel(H.E_fight) >= n
    e_tot = H.E_fight(n);
else
    e_tot = H.E_fight(end);
end
row = [m(:)', itse, p_pk, e_tot];
end
