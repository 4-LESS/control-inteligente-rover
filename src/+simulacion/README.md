# +simulacion

Cierra el lazo entre planta y controlador. Es el único módulo que conoce a ambos.

## API

| Función | Qué hace |
|---|---|
| `config.parametros_simulacion()` | `dt`, `T_max`, `goal_tol`, `search_ahead`, `initial_pose`, `quiet`, parámetros de animación |
| `horizonte_barrido(cfg, longitud)` | Límite en segundos compartido por el barrido y su repetición animada |
| `numero_pasos(cfg_sim)` | `ceil(T_max / dt)` |
| `localizar_en_ruta(pose, ruta, idx_prev, search_ahead)` | Punto de ruta más cercano y errores `e_d`, `e_th` |
| `simular(nombre, tipo, cfg, ruta, entorno)` | Lazo completo; devuelve el historial `H` |
| `visualizacion.animar_comparacion(H_geom, H_fuzzy, ruta, cfg, entorno, H_fuzzy_ga, H_ack)` | Animación sincronizada y curvas temporales |

## Ciclo por paso

```
pose real ─► localizar_en_ruta ─► y ─► controlador.paso ─► u
   ▲                                                       │
   └────── planta.paso ◄───────────────────────────────────┘
                 └─► medidas (w_odo, w_gyro) ─► y del paso siguiente
```

`cfg` es un struct con `.planta`, `.controlador` y `.simulacion`. `entorno.gyro_noise` debe tener al menos `numero_pasos(cfg.simulacion)` elementos; si cambias `T_max`, recrea el entorno con `entorno.crear_entorno`.

La simulación termina al entrar a menos de 0,14 m de la meta o al consumir los pasos disponibles. El tiempo registrado corresponde a `n_steps * dt`. Para animar los tres controladores del artículo se pasa `[]` en la posición de `H_fuzzy_ga`.

## Historial `H`

Señales por paso (`e_d`, `e_th`, `v_cmd`, `P_fight`, `delta_real`, `wheel_pos_eff`, `pitch_roll`, …), `pose` (3x(n+1)), y resultados globales: `reached`, `n_steps`, `elapsed_time`, `final_distance`, `E_fight`, `E_util`, `dt`, `t_ctrl`, `t_pose`. Las métricas derivadas **no** están aquí: se calculan con `analisis.extraer_metricas(H)`.

Los campos que provienen de la planta (`delta_real`, `wheel_pos_eff`, `pitch_roll`, `wheel_articulation`, `mu_eff`, `beta_slip`) son diagnóstico; el controlador nunca los recibe.
