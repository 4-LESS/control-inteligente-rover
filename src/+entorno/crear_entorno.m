function escena = crear_entorno(ruta, seed, cfg, n_pasos)
%CREAR_ENTORNO Genera el escena aleatorio (pero reproducible) de una ruta.
%   escena = entorno.crear_entorno(ruta, seed, cfg_planta, n_pasos)
%
%   Entradas
%     ruta     Struct de entorno.generar_ruta_semialeatoria (path, ds).
%     seed     Semilla; la misma semilla reproduce el mismo escena.
%     cfg      config.parametros_planta().
%     n_pasos  Número máximo de pasos de simulación (longitud del ruido).
%   Salida escena
%     mu_path     1xN fricción local indexada por muestra de ruta.
%     terrain     Mapa de relieve (entorno.terreno_plano() si está desactivado).
%     gyro_noise  1xn_pasos ruido aditivo del giroscopio [rad/s].
%     seed        Semilla usada.
%
%   Para comparar plano vs relieve con el mismo escena:
%     entorno_plano = escena;  entorno_plano.terrain = entorno.terreno_plano();
escena.seed = seed;
escena.mu_path = entorno.generar_perfil_mu( ...
    size(ruta.path, 2), ruta.ds, seed, cfg.slip);
escena.terrain = entorno.generar_mapa_terreno3d(ruta.path, seed, cfg.terrain3d);
stream = RandStream('mt19937ar', 'Seed', double(seed));
escena.gyro_noise = cfg.sensores.gyro_noise_std * randn(stream, 1, n_pasos);
end
