%% TEST DE INTERFACES Y AISLAMIENTO planta / controlador
% Ejecutar desde cualquier carpeta: run('tests/test_interfaces.m')
% Requiere Fuzzy Logic Toolbox para fuzzy_fis. Falla con assert si algo se rompe.
root = fileparts(fileparts(mfilename('fullpath')));
addpath(root);
startup;

%% 1) Aislamiento estático: ningún módulo mira dentro del otro
prohibido_en_controlador = {'planta.', 'wheel_pos_eff', 'delta_actual', ...
    'terrain', 'resolver_rocker_bogie', 'entorno'};
archivos = dir(fullfile(root, 'src', '+controlador', '**', '*.m'));
for i = 1:numel(archivos)
    txt = fileread(fullfile(archivos(i).folder, archivos(i).name));
    txt = regexprep(txt, '%[^\n]*', '');          % ignora comentarios
    for j = 1:numel(prohibido_en_controlador)
        assert(isempty(strfind(txt, prohibido_en_controlador{j})), ...
            '%s referencia "%s" (acceso a la planta).', ...
            archivos(i).name, prohibido_en_controlador{j});
    end
end
archivos = dir(fullfile(root, 'src', '+planta', '*.m'));
for i = 1:numel(archivos)
    txt = regexprep(fileread(fullfile(archivos(i).folder, archivos(i).name)), '%[^\n]*', '');
    assert(isempty(strfind(txt, 'controlador.')) && isempty(strfind(txt, 'simulacion.')), ...
        '%s referencia al controlador o a la simulación.', archivos(i).name);
end

%% 2) Configuración y contrato de la geometría nominal
cfg = crear_configuracion();
geo = cfg.controlador.geometria;
assert(isequal(sort(fieldnames(geo)), sort({'Lf';'Lr';'Wc';'Wm';'max_steer'; ...
    'R_min';'max_servo_speed';'wheel_pos_local'})), ...
    'La geometría nominal debe contener solo datos de hoja de datos.');

%% 3) Contrato del controlador con datos sintéticos
for tipo = {'ackermann', 'geometrico', 'fuzzy', 'fuzzy_fis'}
    ctrl = controlador.crear(tipo{1}, cfg.controlador, cfg.simulacion.dt);
    y = struct('e_d', 0.05, 'e_th', 0.02, 'kappa', 0.5, 'd_vert', 0.4, ...
        'preview', struct('kappa', 0.5 * ones(1, 50), 'idx', 1, 'ds', 0.04), ...
        'w_odo', 0, 'w_gyro', 0);
    [u, ctrl] = controlador.paso(ctrl, y); %#ok<ASGLU>
    assert(isequal(size(u.delta_target), [4 1]) && isequal(size(u.v_wheels), [6 1]));
    assert(all(isfinite(u.delta_target)) && all(isfinite(u.v_wheels)));
end

%% 4) Contrato de la planta con una orden sintética
ruta = entorno.generar_ruta_semialeatoria( ...
    setfield(cfg.estadisticos.route, 'seed', 11), ...
    cfg.simulacion.initial_pose, cfg.planta.p.R_min); %#ok<SFLD>
escena = entorno.crear_entorno(ruta, 11, cfg.planta, 10);
estado = planta.inicializar(cfg.simulacion.initial_pose);
u = struct('delta_target', zeros(4, 1), 'v_wheels', 0.3 * ones(6, 1));
[estado, medidas, diag] = planta.paso(estado, u, escena, 1, 1, cfg.planta, cfg.simulacion.dt);
assert(estado.pose(1) > 0, 'La planta debe avanzar con v > 0.');
assert(all(isfield(medidas, {'w_odo', 'w_gyro'})));
assert(isfield(diag, 'wheel_pos_eff') && isequal(size(diag.wheel_pos_eff), [2 6]));

%% 5) Lazo cerrado completo (relieve 3D y plano) con ambos controladores
cfg.simulacion.T_max = max(cfg.simulacion.T_max, 2.8 * ruta.info.length / 0.30);
escena = entorno.crear_entorno(ruta, 11, cfg.planta, simulacion.numero_pasos(cfg.simulacion));
entorno_plano = escena;
entorno_plano.terrain = entorno.terreno_plano();
for e = {escena, entorno_plano}
    for tipo = {'geometrico', 'fuzzy_fis'}
        H = simulacion.simular(tipo{1}, tipo{1}, cfg, ruta, e{1});
        m = analisis.extraer_metricas(H);
        assert(numel(m) == 16 && all(isfinite(m)), 'Métricas no finitas.');
        assert(H.reached, 'El %s no llegó a la meta en la ruta de prueba.', tipo{1});
    end
end
fprintf('test_interfaces: OK\n');
