# +planta

Todo lo físico: el rover, sus actuadores, el contacto con el terreno y los sensores. Es lo que en un robot real **no se puede cambiar** salvo con hardware, y por eso el controlador no puede mirar dentro.

## API

| Función | Qué hace |
|---|---|
| `config.parametros_planta()` | Parámetros físicos, servos reales, slip, relieve y ruido de sensores |
| `geometria_nominal(cfg)` | Hoja de datos que se entrega al controlador (único canal de parámetros) |
| `entorno.crear_entorno(ruta, seed, cfg, n_pasos)` | Fricción `mu_path`, relieve `terrain` y ruido `gyro_noise`, reproducibles por semilla |
| `entorno.terreno_plano()` | Mapa desactivado (para comparar plano vs relieve con el mismo entorno) |
| `inicializar(pose0)` | Estado inicial: pose y ángulos físicos de servo |
| `paso(estado, u, entorno, idx_ruta, k, cfg, dt)` | Avanza un paso; devuelve estado, `medidas` y `diag` |

Internas: `resolver_rocker_bogie`, `proyectar_velocidades_ruedas`, `evaluar_energia_y_pelea`, `aplicar_deslizamiento`, `entorno.generar_mapa_terreno3d`, `entorno.generar_perfil_mu`, `entorno.evaluar_terreno3d`.

## Contrato de `planta.paso`

- **Entra** `u.delta_target` (4x1, servos FL, FR, RL, RR) y `u.v_wheels` (6x1, orden FL, FR, ML, MR, RL, RR).
- **Sale** `medidas.w_odo`, `medidas.w_gyro`: lo único que ve el controlador. `diag` es solo registro/animación; no debe realimentarse.
- Los servos físicos siguen la orden con límite de velocidad `cfg.servo.max_speed`.
- El motor sigue su consigna ideal; la desalineación de dirección aparece como scrub en el twist reconstruido.

## Modelo (resumen)

Aproximación cuasiestática de cadena cerrada (escala 1/4 Perseverance), no una simulación multibody:

1. Se resuelve la cadena cinemática 3D del mecanismo rocker-bogie con eje diferencial (`resolver_rocker_bogie`) sobre el vector de 6 grados de libertad `q = [z0, pitch, roll, alpha_L, beta_L, beta_R]` con la restricción diferencial `alpha_R = -alpha_L`.
2. En cada lado, el balancín pivota en `P_s` sobre el chasis y porta la rueda delantera (`F`) y el pivote del bogie (`B`); el bogie pivota en `B` y porta las ruedas media (`M`) y trasera (`Rr`).
3. Las posiciones 3D en el chasis se transforman con `Ry(pitch)*Rx(roll)` incluyendo la altura `z` bajo el chasis, proyectando las seis ruedas al plano XY e integrando el re-muestreo del relieve dentro de un método de Newton 6×6 con warm-start desde el paso previo.
4. `proyectar_velocidades_ruedas` calcula la pendiente en la dirección real de rodadura de cada rueda y proyecta su velocidad sobre XY.
5. Las cargas normales se obtienen por equilibrio estático de momentos en el bogie (`N_M*d_M = N_R*d_R`), en el balancín (`N_F*l_F = N_b*l_B`) y en el diferencial (reparto igualitario más transferencia lateral por `roll` con `h_cg`), conservando exactamente `m*g*cos(pitch)*cos(roll)`.
6. `evaluar_energia_y_pelea` reconstruye el twist ponderando cada rueda por su carga normal `Fn_wheels` y escala el esfuerzo de pelea longitudinal con `Fn_wheels / Fn_rueda`.
7. `aplicar_deslizamiento` combina la aceleración centrífuga con las componentes gravitatorias de inclinación (`g*sin(roll)` lateral y `g*sin(pitch)` longitudinal) y modula la capacidad de tracción efectiva según la carga normal total y la asimetría izquierda/derecha de `Fn_wheels`.
8. La pose integrada es planar `(x, y, yaw)`; `pitch`, `roll` y la articulación proyectan posiciones 3D a XY, determinan el reparto estático de cargas e inducen deslizamiento por pendiente.

## Límites del modelo

No hay deformación de neumático, pérdida de contacto, impactos ni dinámica vertical inercial del chasis. `amp_max` limita cada montículo, no la suma, así que la elevación total puede superarlo localmente.

## Acoplamiento conocido

`idx_ruta` solo se usa para leer `mu_path`, que está muestreado sobre la ruta. Al cambiar de ruta hay que regenerar el entorno para que el perfil de fricción coincida con sus muestras.
