%% TEST DE VALIDACIÓN DEL MODELO ROCKER-BOGIE (PERSEVERANCE ESCALA 1/4)
% Ejecutar desde cualquier carpeta: run('tests/test_rocker_bogie.m')
% Valida los 4 criterios físicos y geométricos del modelo 3D de suspensión:
%   1) Terreno plano devuelve exactamente la geometría nominal.
%   2) Montículo bajo una sola rueda delantera: pitch ~ mitad del giro del
%      balancín y simetría diferencial alpha_L + alpha_R = 0.
%   3) Acoplamiento del bogie: si la rueda trasera sube delta respecto del
%      pivote del bogie, la rueda media baja según la relación de brazos.
%   4) Estática de cargas: suma exacta m*g*cos(pitch)*cos(roll) y reparto
%      cercano a 1/6 por rueda en terreno suave.

root = fileparts(fileparts(mfilename('fullpath')));
addpath(root);
startup;

cfg = crear_configuracion();
p = cfg.planta.p;
wheel_nom = cfg.planta.wheel_pos_local;
pose0 = [0; 0; 0];

fprintf('=== Validación Rocker-Bogie (Perseverance 1/4) ===\n');

%% 1) Terreno plano debe devolver exactamente la geometría nominal
terrain_flat_3d = struct('enable', true, ...
    'centers', [0; 0], 'amps', 0, ...
    'sigma_long', 0.3, 'sigma_lat', 0.3, 'theta', 0);

[w_eff, Fn, grad, pitch, roll, z_c, art, q_flat] = ...
    planta.resolver_rocker_bogie(pose0, wheel_nom, p, terrain_flat_3d);

assert(max(abs(w_eff(:) - wheel_nom(:))) < 1e-12, ...
    'Test 1 falló: wheel_pos_eff no coincide con wheel_pos_nom en plano.');
assert(abs(pitch) < 1e-12 && abs(roll) < 1e-12, ...
    'Test 1 falló: pitch y roll deben ser 0 en terreno plano.');
assert(max(abs(art)) < 1e-12, ...
    'Test 1 falló: articulaciones deben ser 0 en terreno plano.');
assert(max(abs(z_c)) < 1e-12 && max(abs(grad(:))) < 1e-12, ...
    'Test 1 falló: altura y gradiente deben ser 0 en terreno plano.');
assert(max(abs(Fn - (p.masa * 9.81 / 6))) < 1e-12, ...
    'Test 1 falló: cargas normales deben ser exactamente m*g/6 en plano.');
fprintf('[OK] Test 1: Terreno plano recupera exactamente la geometría y cargas nominales.\n');

%% 2) Montículo bajo una sola rueda delantera (FL)
% Montículo localizado únicamente bajo FL (x = Lf, y = Wc)
h_bump = 0.05;
terrain_fl = struct('enable', true, ...
    'centers', [p.Lf; p.Wc], ...
    'amps', h_bump, ...
    'sigma_long', 0.07, ...
    'sigma_lat', 0.07, ...
    'theta', 0);

[~, ~, ~, pitch_fl, roll_fl, z_fl, art_fl, q_fl] = ...
    planta.resolver_rocker_bogie(pose0, wheel_nom, p, terrain_fl);

alpha_L = art_fl(1);
alpha_R = art_fl(2);

% Simetría exacta del diferencial: alpha_L + alpha_R = 0
assert(abs(alpha_L + alpha_R) < 1e-14, ...
    'Test 2 falló: el diferencial debe cumplir alpha_L + alpha_R = 0.');

% Giro total del balancín izquierdo respecto del suelo (o entre ambos balancines)
giro_balancin_mundo = pitch_fl + alpha_L;
giro_relativo_balancines = alpha_L - alpha_R; % = 2 * alpha_L
ratio_pitch_balancin = pitch_fl / giro_balancin_mundo;

assert(alpha_L > 0 && pitch_fl > 0, ...
    'Test 2 falló: FL elevada debe producir alpha_L > 0 y pitch > 0.');
assert(abs(ratio_pitch_balancin - 0.5) < 0.05, ...
    'Test 2 falló: pitch (%.4f rad) debe ser ~mitad del giro del balancín (%.4f rad).', ...
    pitch_fl, giro_balancin_mundo);

fprintf(['[OK] Test 2: Montículo en FL -> pitch = %+.2f deg, giro balancín L (mundo) = %+.2f deg ' ...
         '(ratio = %.3f), alpha_L + alpha_R = %.1e\n'], ...
    rad2deg(pitch_fl), rad2deg(giro_balancin_mundo), ratio_pitch_balancin, alpha_L + alpha_R);

%% 3) Acoplamiento del bogie: si la rueda trasera sube delta, la media baja según d_M / d_R
delta_rear = 0.04;
terrain_rl = struct('enable', true, ...
    'centers', [-p.Lr; p.Wc], ...
    'amps', delta_rear, ...
    'sigma_long', 0.07, ...
    'sigma_lat', 0.07, ...
    'theta', 0);

[w_eff_rl, ~, ~, pitch_rl, roll_rl, z_rl, art_rl, q_rl] = ...
    planta.resolver_rocker_bogie(pose0, wheel_nom, p, terrain_rl);

alpha_L_rl = art_rl(1);
beta_L_rl  = art_rl(3);
theta_bogie_L = art_rl(5); % alpha_L + beta_L

% Posiciones verticales en el chasis del pivote del bogie B_L y ruedas M_L, R_L
c_a = cos(alpha_L_rl); s_a = sin(alpha_L_rl);
B_L_z = p.rb.P_L(3) + s_a * p.rb.r_B_L(1) + c_a * p.rb.r_B_L(3);

c_ab = cos(theta_bogie_L); s_ab = sin(theta_bogie_L);
dz_M_rel_B = (s_ab * p.rb.r_M_L(1) + c_ab * p.rb.r_M_L(3)) - p.rb.r_M_L(3);
dz_R_rel_B = (s_ab * p.rb.r_R_L(1) + c_ab * p.rb.r_R_L(3)) - p.rb.r_R_L(3);

ratio_brazos_nom = abs(p.rb.r_M_L(1)) / abs(p.rb.r_R_L(1));
ratio_medido = -dz_M_rel_B / dz_R_rel_B;

assert(dz_R_rel_B > 0 && dz_M_rel_B < 0, ...
    'Test 3 falló: al subir la rueda trasera respecto del bogie, la media debe bajar.');
assert(abs(ratio_medido - ratio_brazos_nom) < 0.05, ...
    'Test 3 falló: relación -dz_M/dz_R (%.3f) no coincide con d_M/d_R (%.3f).', ...
    ratio_medido, ratio_brazos_nom);
assert(abs(w_eff_rl(1, 3) - wheel_nom(1, 3)) > 1e-4, ...
    'Test 3 falló: la rueda media debe cambiar su proyección longitudinal X al articular el bogie.');

fprintf(['[OK] Test 3: Subida en RL -> respecto al pivote del bogie: dz_R = %+.2f cm, ' ...
         'dz_M = %+.2f cm (relación -dz_M/dz_R = %.3f vs nominal %.3f)\n'], ...
    100 * dz_R_rel_B, 100 * dz_M_rel_B, ratio_medido, ratio_brazos_nom);

%% 4) Suma de cargas = m*g*cos(pitch)*cos(roll) y reparto ~1/6 en terreno suave
terrain_suave = struct('enable', true, ...
    'centers', [0.2, 0.8, 1.4, -0.3; 0.1, -0.2, 0.25, -0.15], ...
    'amps', [0.04, -0.03, 0.05, 0.03], ...
    'sigma_long', [0.35, 0.40, 0.35, 0.30], ...
    'sigma_lat', [0.35, 0.35, 0.40, 0.30], ...
    'theta', [0.1, -0.3, 0.2, 0.0]);

poses_test = [0.0, 0.3, 0.6, 1.0;
              0.0, 0.05, -0.05, 0.1;
              0.0, 0.15, -0.10, 0.25];

q_prev = [];
max_err_suma = 0;
max_desv_sexto = 0;
for k = 1:size(poses_test, 2)
    [~, Fn_k, ~, pitch_k, roll_k, ~, ~, q_prev] = ...
        planta.resolver_rocker_bogie(poses_test(:, k), wheel_nom, p, terrain_suave, q_prev);
    peso_normal = p.masa * 9.81 * cos(pitch_k) * cos(roll_k);
    err_suma = abs(sum(Fn_k) - peso_normal);
    desv_sexto = max(abs(Fn_k / peso_normal - 1/6));
    max_err_suma = max(max_err_suma, err_suma);
    max_desv_sexto = max(max_desv_sexto, desv_sexto);

    assert(err_suma < 1e-10, ...
        'Test 4 falló: la suma de cargas no coincide con m*g*cos(pitch)*cos(roll).');
    assert(desv_sexto < 0.035, ...
        'Test 4 falló: carga por rueda se desvía demasiado de 1/6 en terreno suave (%.3f).', ...
        desv_sexto);
end

fprintf(['[OK] Test 4: Suma de cargas exacta (error máx = %.1e N) y fracción por rueda ' ...
         'en terreno suave = 1/6 +- %.2f%%\n'], ...
    max_err_suma, 100 * max_desv_sexto);

fprintf('=== Todos los tests de validación del rocker-bogie pasaron correctamente ===\n');
