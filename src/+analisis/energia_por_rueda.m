function energia = energia_por_rueda(H)
%ENERGIA_POR_RUEDA Integra la potencia de cada intervalo de control en julios.
energia = sum(H.P_wheel_fight(:, 1:H.n_steps), 2) * H.dt;
end
