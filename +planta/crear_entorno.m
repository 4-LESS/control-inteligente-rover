function entorno = crear_entorno(ruta, seed, cfg, n_pasos)
%CREAR_ENTORNO Genera el entorno aleatorio (pero reproducible) de una ruta.
%   entorno = planta.crear_entorno(ruta, seed, cfg_planta, n_pasos)
%
%   Entradas
%     ruta     Struct de estadisticos.generar_ruta_semialeatoria (path, ds).
%     seed     Semilla; la misma semilla reproduce el mismo entorno.
%     cfg      planta.configuracion().
%     n_pasos  Número máximo de pasos de simulación (longitud del ruido).
%   Salida entorno
%     mu_path     1xN fricción local indexada por muestra de ruta.
%     terrain     Mapa de relieve (planta.terreno_plano() si está desactivado).
%     gyro_noise  1xn_pasos ruido aditivo del giroscopio [rad/s].
%     seed        Semilla usada.
%
%   Para comparar plano vs relieve con el mismo entorno:
%     entorno_plano = entorno;  entorno_plano.terrain = planta.terreno_plano();
entorno.seed = seed;
entorno.mu_path = planta.generar_perfil_mu( ...
    size(ruta.path, 2), ruta.ds, seed, cfg.slip);
entorno.terrain = planta.generar_mapa_terreno3d(ruta.path, seed, cfg.terrain3d);
stream = RandStream('mt19937ar', 'Seed', double(seed));
entorno.gyro_noise = cfg.sensores.gyro_noise_std * randn(stream, 1, n_pasos);
end
