function estado = inicializar(pose0)
%INICIALIZAR Estado inicial de la planta.
%   estado = planta.inicializar(pose0)
%   estado.pose          [x; y; yaw] real del rover (3x1).
%   estado.delta_actual  Ángulos físicos de los 4 servos [FL; FR; RL; RR] (4x1).
%   estado.q_rb          Estado previo [z0; pitch; roll; alpha_L; beta_L; beta_R]
%                        de la suspensión rocker-bogie (6x1, vacío al inicio).
estado.pose = pose0(:);
estado.delta_actual = zeros(4, 1);
estado.q_rb = [];
end
