%% Semillas, rechazos y horizonte de simulación. No ejecuta los controladores.
root = fileparts(fileparts(mfilename('fullpath')));
addpath(root);
cfg = crear_configuracion();
cfg.estadisticos.route.max_attempts = 0;
[ruta, seed] = estadisticos.intentar_ruta(cfg, 20260501, 1);
assert(isempty(ruta) && seed == 20365231);
cfg.estadisticos.route.radius_range = [0 0];
try
    estadisticos.intentar_ruta(cfg, 20260501, 1);
    error('Test:SinError', 'Se esperaba un error de configuración.');
catch ME
    assert(strcmp(ME.identifier, 'Ruta:RadioInvalido'));
end
cfg.estadisticos.mc.pareto_s_max_list = [0.45 0.30];
cfg.simulacion.T_max = 38;
assert(simulacion.horizonte_barrido(cfg, 1) == 38);
assert(abs(simulacion.horizonte_barrido(cfg, 9) - 84) < 1e-10);
disp('OK: semillas, rechazos y horizonte.');
