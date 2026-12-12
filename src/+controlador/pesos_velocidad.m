function pesos = pesos_velocidad(mu_curve, mu_stress, mu_slip)
%PESOS_VELOCIDAD Cuatro pesos comunes al registro FIS y a la inferencia Dual-TSK.
w1 = (1 - mu_curve) * (1 - mu_stress);
w2 = (1 - mu_curve) * mu_stress;
w3 = mu_curve * (1 - mu_stress) * (1 - mu_slip);
w4 = mu_curve * (mu_stress + (1 - mu_stress) * mu_slip);

pesos = [w1; w2; w3; w4];
end
