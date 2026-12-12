function [wheel_pos_eff, Fn_wheels, terrain_grad, pitch, roll, z_contact, articulation, q] = ...
    resolver_rocker_bogie(pose, wheel_pos_nom, p, terrain, q0)
%RESOLVER_ROCKER_BOGIE Resuelve la cinemática 3D y estática del rocker-bogie.
%
% Modelo cuasiestático de cadena cerrada (escala 1/4 Perseverance):
%   1) Cadena cinemática de dos articulaciones por lado:
%        - El balancín (rocker) pivota en P_s sobre el chasis y porta la
%          rueda delantera (F) y el pivote del bogie (B).
%        - El bogie pivota en B y porta las ruedas media (M) y trasera (Rr).
%   2) Simetría del diferencial: obliga a que el balancín derecho gire lo
%      opuesto al izquierdo (alpha_R = -alpha_L).
%   3) Vector de 6 grados de libertad:
%        q = [z0; pitch; roll; alpha_L; beta_L; beta_R]
%      resuelto por Newton 6x6 imponiendo contacto de las 6 ruedas con el
%      relieve evaluado en las posiciones XY proyectadas:
%        residuo_i(q) = z_i(q) - r_w - terreno(xy_i(q)) = 0.
%   4) Proyección 3D -> XY completa: incluye la coordenada vertical z de
%      las ruedas en el marco del chasis al aplicar Ry(pitch)*Rx(roll).
%   5) Reparto estático de cargas normales mediante equilibrio de momentos
%      en bogie, balancín y diferencial (con transferencia lateral por h_cg).
%
% IMPORTANTE: esta función pertenece a la PLANTA. Sus salidas no deben
% entregarse a los controladores. El controlador sigue usando wheel_pos_nom.
%
% Entradas:
%   pose          [x; y; yaw] del rover en el mundo (3x1).
%   wheel_pos_nom Posiciones nominales XY (2x6): FL, FR, ML, MR, RL, RR.
%   p             Parámetros físicos de la planta (config.parametros_planta).
%   terrain       Estructura del mapa de relieve 3D.
%   q0            (Opcional) Estado q (6x1) del paso anterior para warm-start.
%
% Salidas:
%   wheel_pos_eff Posiciones proyectadas XY en el marco horizontal del rover (2x6).
%   Fn_wheels     Cargas normales estáticas por rueda (6x1) [N].
%   terrain_grad  Gradiente [dz/dx; dz/dy] en cada contacto (2x6).
%   pitch, roll   Inclinación del chasis [rad].
%   z_contact     Altura del terreno bajo cada rueda (6x1) [m].
%   articulation  Ángulos de articulación (1x6) [rad]:
%                 [alpha_L, alpha_R, beta_L, beta_R, alpha_L+beta_L, alpha_R+beta_R].
%   q             Vector de configuración resuelto [z0; pitch; roll; alpha_L; beta_L; beta_R].

if ~isfield(p, 'h_pivote') || p.h_pivote <= 0
    error('RockerBogie:Geometria', 'p.h_pivote debe ser positivo.');
end

rb = obtener_parametros_rb(wheel_pos_nom, p);
q_nom = [rb.h_pivote + rb.r_w; 0; 0; 0; 0; 0];

wheel_pos_eff = wheel_pos_nom;
Fn_wheels = p.Fn_rueda * ones(6, 1);
terrain_grad = zeros(2, 6);
pitch = 0;
roll = 0;
z_contact = zeros(6, 1);
articulation = zeros(1, 6);
q = q_nom;

if ~isfield(terrain, 'enable') || ~terrain.enable
    return;
end

heading = pose(3);
R_yaw = [cos(heading), -sin(heading); sin(heading), cos(heading)];

% Inicialización del método de Newton 6x6 (warm-start si hay q0 válido)
if nargin >= 5 && numel(q0) == 6 && all(isfinite(q0(:)))
    q = q0(:);
    max_iter = 3;
else
    q = q_nom;
    max_iter = 4;
end

eps_fd = 1e-6;
max_ang = deg2rad(60);

for iter = 1:max_iter
    res = evaluar_residuo(q, pose, R_yaw, rb, terrain);
    if max(abs(res)) < 1e-10
        break;
    end

    J = zeros(6, 6);
    for j = 1:6
        q_pert = q;
        q_pert(j) = q_pert(j) + eps_fd;
        res_pert = evaluar_residuo(q_pert, pose, R_yaw, rb, terrain);
        J(:, j) = (res_pert - res) / eps_fd;
    end

    dq = -J \ res;
    if all(isfinite(dq))
        q = q + dq;
        q(2:6) = util.limitar(q(2:6), -max_ang, max_ang);
    else
        break;
    end
end

% Evaluación final de posiciones, contacto y gradientes en la solución q
[wheel_pos_eff, ~, joints] = cinematica_directa(q, rb);
wheel_world = R_yaw * wheel_pos_eff + pose(1:2);
[z_contact, terrain_grad] = muestrear_terreno(wheel_world, terrain);

pitch = q(2);
roll = q(3);
alpha_L = q(4);
alpha_R = -alpha_L;
beta_L = q(5);
beta_R = q(6);

articulation = [alpha_L, alpha_R, beta_L, beta_R, ...
                alpha_L + beta_L, alpha_R + beta_R];

% Reparto estático de cargas normales (reemplaza compliance_load)
Fn_wheels = calcular_cargas_estaticas(q, joints, p, rb);
end


function rb = obtener_parametros_rb(wheel_pos_nom, p)
% Construye los vectores CAD por lado coherentes con wheel_pos_nom y p.
rb.h_pivote = p.h_pivote;
if isfield(p, 'r_w') && p.r_w > 0
    rb.r_w = p.r_w;
elseif isfield(p, 'w_len') && p.w_len > 0
    rb.r_w = 0.5 * p.w_len;
else
    rb.r_w = 0.07;
end

if isfield(p, 'h_bogie') && p.h_bogie > 0
    h_bogie = p.h_bogie;
else
    h_bogie = 0.5 * p.h_pivote;
end

if isfield(p, 'x_pivote')
    x_piv = p.x_pivote;
else
    x_piv = 0.0;
end

% Posición longitudinal de cada pivote de bogie a mitad entre rueda M y Rr
x_bog_L = 0.5 * (wheel_pos_nom(1, 3) + wheel_pos_nom(1, 5));
x_bog_R = 0.5 * (wheel_pos_nom(1, 4) + wheel_pos_nom(1, 6));

rb.P_L = [x_piv; wheel_pos_nom(2, 1); 0];
rb.P_R = [x_piv; wheel_pos_nom(2, 2); 0];

rb.r_F_L = [wheel_pos_nom(1, 1) - x_piv; 0; -rb.h_pivote];
rb.r_F_R = [wheel_pos_nom(1, 2) - x_piv; 0; -rb.h_pivote];

rb.r_B_L = [x_bog_L - x_piv; 0; -(rb.h_pivote - h_bogie)];
rb.r_B_R = [x_bog_R - x_piv; 0; -(rb.h_pivote - h_bogie)];

rb.r_M_L = [wheel_pos_nom(1, 3) - x_bog_L; ...
            wheel_pos_nom(2, 3) - wheel_pos_nom(2, 1); -h_bogie];
rb.r_M_R = [wheel_pos_nom(1, 4) - x_bog_R; ...
            wheel_pos_nom(2, 4) - wheel_pos_nom(2, 2); -h_bogie];

rb.r_R_L = [wheel_pos_nom(1, 5) - x_bog_L; ...
            wheel_pos_nom(2, 5) - wheel_pos_nom(2, 1); -h_bogie];
rb.r_R_R = [wheel_pos_nom(1, 6) - x_bog_R; ...
            wheel_pos_nom(2, 6) - wheel_pos_nom(2, 2); -h_bogie];
end


function [wheel_pos_eff, z_wheels, joints] = cinematica_directa(q, rb)
% Cinemática directa 3D del mecanismo rocker-bogie con diferencial.
% Convención coherente con la planta:
%   - pitch > 0 eleva el frente (+x);
%   - roll  > 0 eleva el lado izquierdo (+y);
%   - alpha_s > 0 eleva la rueda delantera del lado s respecto del chasis;
%   - alpha_R = -alpha_L por el eje diferencial.
z0 = q(1);
pitch = q(2);
roll = q(3);
alpha_L = q(4);
alpha_R = -alpha_L;
beta_L = q(5);
beta_R = q(6);

% Lado izquierdo (s = L)
F_L = rb.P_L + rot_xz(alpha_L, rb.r_F_L);
B_L = rb.P_L + rot_xz(alpha_L, rb.r_B_L);
M_L = B_L + rot_xz(alpha_L + beta_L, rb.r_M_L);
R_L = B_L + rot_xz(alpha_L + beta_L, rb.r_R_L);

% Lado derecho (s = R)
F_R = rb.P_R + rot_xz(alpha_R, rb.r_F_R);
B_R = rb.P_R + rot_xz(alpha_R, rb.r_B_R);
M_R = B_R + rot_xz(alpha_R + beta_R, rb.r_M_R);
R_R = B_R + rot_xz(alpha_R + beta_R, rb.r_R_R);

% Orden de ruedas: FL, FR, ML, MR, RL, RR
P_chasis = [F_L, F_R, M_L, M_R, R_L, R_R];

% Rotación global del chasis: Ry(pitch) * Rx(roll) incluyendo componente z
cp = cos(pitch); sp = sin(pitch);
cr = cos(roll);  sr = sin(roll);
R_pr = [ cp, -sp * sr, -sp * cr;
          0,       cr,      -sr;
         sp,  cp * sr,  cp * cr ];

P_mundo = R_pr * P_chasis;
P_mundo(3, :) = P_mundo(3, :) + z0;

wheel_pos_eff = P_mundo(1:2, :);
z_wheels = P_mundo(3, :)';

if nargout >= 3
    joints.F_L = F_L; joints.B_L = B_L; joints.M_L = M_L; joints.R_L = R_L;
    joints.F_R = F_R; joints.B_R = B_R; joints.M_R = M_R; joints.R_R = R_R;
end
end


function v_rot = rot_xz(ang, v)
% Rotación en el plano sagital XZ que eleva +x cuando ang > 0.
c = cos(ang);
s = sin(ang);
v_rot = [c * v(1) - s * v(3);
         v(2);
         s * v(1) + c * v(3)];
end


function res = evaluar_residuo(q, pose, R_yaw, rb, terrain)
% Residuo de contacto de las 6 ruedas: z_i(q) - r_w - terreno(xy_i(q)).
[wheel_pos_eff, z_wheels] = cinematica_directa(q, rb);
wheel_world = R_yaw * wheel_pos_eff + pose(1:2);
z_terreno = muestrear_altura_terreno(wheel_world, terrain);
res = z_wheels - rb.r_w - z_terreno;
end


function Fn_wheels = calcular_cargas_estaticas(q, joints, p, rb)
% Equilibrio estático de momentos en diferencial, balancín y bogie:
%   - Diferencial: reparte por igual en los pivotes + transferencia por roll con h_cg.
%   - Balancín:    N_F * l_F = N_b * l_B,   N_F + N_b = F_lado.
%   - Bogie:       N_M * d_M = N_R * d_R,   N_M + N_R = N_b.
pitch = q(2);
roll = q(3);

weight_normal = p.masa * 9.81 * cos(pitch) * cos(roll);
W_piv = max(0.5 * abs(rb.P_L(2) - rb.P_R(2)), 1e-3);
dF_roll = p.masa * 9.81 * cos(pitch) * sin(roll) * p.h_cg / (2 * W_piv);

min_side = 3 * 0.15 * p.Fn_rueda;
max_transfer = max(0.5 * weight_normal - min_side, 0);
dF_roll = util.limitar(dF_roll, -max_transfer, max_transfer);

F_L = 0.5 * weight_normal - dF_roll;
F_R = 0.5 * weight_normal + dF_roll;

% Lado izquierdo
l_F_L = max(joints.F_L(1) - rb.P_L(1), 1e-3);
l_B_L = max(rb.P_L(1) - joints.B_L(1), 1e-3);
N_F_L = F_L * (l_B_L / (l_F_L + l_B_L));
N_b_L = F_L * (l_F_L / (l_F_L + l_B_L));

d_M_L = max(joints.M_L(1) - joints.B_L(1), 1e-3);
d_R_L = max(joints.B_L(1) - joints.R_L(1), 1e-3);
N_M_L = N_b_L * (d_R_L / (d_M_L + d_R_L));
N_R_L = N_b_L * (d_M_L / (d_M_L + d_R_L));

% Lado derecho
l_F_R = max(joints.F_R(1) - rb.P_R(1), 1e-3);
l_B_R = max(rb.P_R(1) - joints.B_R(1), 1e-3);
N_F_R = F_R * (l_B_R / (l_F_R + l_B_R));
N_b_R = F_R * (l_F_R / (l_F_R + l_B_R));

d_M_R = max(joints.M_R(1) - joints.B_R(1), 1e-3);
d_R_R = max(joints.B_R(1) - joints.R_R(1), 1e-3);
N_M_R = N_b_R * (d_R_R / (d_M_R + d_R_R));
N_R_R = N_b_R * (d_M_R / (d_M_R + d_R_R));

% Orden: FL, FR, ML, MR, RL, RR
Fn_wheels = [N_F_L; N_F_R; N_M_L; N_M_R; N_R_L; N_R_R];
end


function z = muestrear_altura_terreno(wheel_world, terrain)
% Evaluación rápida de solo alturas z del mapa de gaussianas elípticas.
n_wheels = size(wheel_world, 2);
z = zeros(n_wheels, 1);

if isempty(terrain.amps)
    return;
end

c = cos(terrain.theta);
s = sin(terrain.theta);
sl = terrain.sigma_long;
st = terrain.sigma_lat;

for i = 1:n_wheels
    dx = wheel_world(1, i) - terrain.centers(1, :);
    dy = wheel_world(2, i) - terrain.centers(2, :);
    u =  c .* dx + s .* dy;
    v = -s .* dx + c .* dy;
    g = terrain.amps .* exp(-0.5 * ((u ./ sl).^2 + (v ./ st).^2));
    z(i) = sum(g);
end
end


function [z, grad] = muestrear_terreno(wheel_world, terrain)
% Evalúa el mapa de gaussianas elípticas y su gradiente
% en las posiciones XY de las ruedas.
%
% terrain.centers:    2xN, centros de las perturbaciones
% terrain.amps:       1xN, amplitudes
% terrain.sigma_long: 1xN, dispersión longitudinal
% terrain.sigma_lat:  1xN, dispersión lateral
% terrain.theta:      1xN, orientación de cada perturbación

n_wheels = size(wheel_world, 2);

z = zeros(n_wheels, 1);
grad = zeros(2, n_wheels);

if isempty(terrain.amps)
    return;
end

c = cos(terrain.theta);
s = sin(terrain.theta);
sl = terrain.sigma_long;
st = terrain.sigma_lat;

for i = 1:n_wheels
    % Distancia entre la rueda y cada centro de perturbación
    dx = wheel_world(1, i) - terrain.centers(1, :);
    dy = wheel_world(2, i) - terrain.centers(2, :);

    % Coordenadas locales del montículo
    u =  c .* dx + s .* dy;
    v = -s .* dx + c .* dy;

    % Evaluación de la gaussiana elíptica
    g = terrain.amps .* exp(-0.5 * ( ...
        (u ./ sl).^2 + ...
        (v ./ st).^2));

    % Altura total
    z(i) = sum(g);

    % Gradientes en coordenadas locales
    du = -g .* u ./ (sl.^2);
    dv = -g .* v ./ (st.^2);

    % Transformación del gradiente a coordenadas globales
    grad(1, i) = sum(c .* du - s .* dv);
    grad(2, i) = sum(s .* du + c .* dv);
end
end
