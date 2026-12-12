function d = extraer_diagnostico_terreno(H, wheel_pos_nom)
rho = mean(H.rho_est, 'omitnan');
mu_s = mean(H.mu_slip, 'omitnan');
n = size(H.wheel_pos_eff, 3);
delta_pos = H.wheel_pos_eff - repmat(wheel_pos_nom, 1, 1, n);
disp_cm = 100 * mean(sqrt(sum(delta_pos.^2, 1)), 'all', 'omitnan');
pitch_d = rad2deg(mean(abs(H.pitch_roll(1, :)), 'omitnan'));
roll_d  = rad2deg(mean(abs(H.pitch_roll(2, :)), 'omitnan'));
d = [rho, mu_s, disp_cm, pitch_d, roll_d];
end
