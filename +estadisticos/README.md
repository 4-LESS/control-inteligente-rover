# +estadisticos

Generación de escenarios aleatorios, ejecución repetida, métricas y análisis. No contiene física ni control: llama a `simulacion.simular`.

## API

| Función | Qué hace |
|---|---|
| `configuracion(geometria)` | `mc` (N, semilla, barrido de `s_max`, pesos) y `route` (generador de rutas) |
| `generar_ruta_semialeatoria(rcfg, pose0, R_min)` | Ruta suave sin autocruces: `path, theta, kappa, d_vert, ds, info` |
| `intentar_ruta(cfg, base_seed, intento)` | Genera la ruta y la semilla. Solo descarta casos sin solución geométrica. |
| `ejecutar_monte_carlo(cfg)` | Ackermann y Triple FIS una vez por ruta, más el geométrico por cada `s_max` del barrido sobre rutas comunes |
| `calcular_metricas(H)` / `extraer_metricas(H)` | Métricas derivadas (struct) / vector de 16 |
| `puntuar_comparacion`, `mascara_exito_comun` | Puntuación y dominancia; rutas completadas por todos |
| `analizar_resultados(r, mc)` | Tasas de éxito, tabla y gráfico de compromiso tiempo-error |
| `ejecutar_experimento_terreno(cfg, opc)` | Experimento pareado plano vs relieve 3D |
| `imprimir_resumen_terreno`, `graficar_resultados_terreno` | Resumen y figuras de ese experimento |
| `entrenar_fuzzy_ga(cfg, opc)` | Optimización evolutiva (Algoritmo Genético) de los 16 parámetros del Fuzzy Dual-TSK |
| `bootstrap_media_ic(x, nboot, seed)` | Media e IC 95% por bootstrap percentil |

## Vector de métricas (`extraer_metricas`)

1 reached · 2 tiempo · 3 rms lateral · 4 max lateral · 5 rms rumbo [deg] · 6 rms servo [deg] · 7 energía de pelea · 8 energía por metro · 9 potencia media de pelea · 10 longitud recorrida · 11 distancia final · 12 saturación máx [deg] · 13 saturación rms [deg] · 14 muestras saturadas [%] · 15 variación ICR [deg/s] · 16 variación de orden de servo [deg/s].

La puntuación usa las métricas 2, 3, 4, 5, 6, 8, 12, 13, 14, 15 y 16 (11 costes). Dominancia del Fuzzy: no empeorar ninguna más que `pareto_tolerance` y mejorar al menos una por encima de ella.

## Estudio reproducible de 25 rutas

`ejecutar_estudio_completo_fis` evalúa las 25 rutas, incluidos los intentos fallidos. Añade ITSE, potencia pico y energía acumulada en las columnas 17 a 19. Las máscaras `mask_common_3d` y `mask_pair` incluyen las 25 observaciones. Para cada ruta se resta el RMS plano al RMS 3D antes de calcular el intervalo con `degradacion_rms`.

## Análisis exploratorio de rover.m

- **Comparabilidad.** La tabla y el gráfico de compromiso usan la **intersección** de rutas completadas por el Fuzzy y por todos los niveles del barrido geométrico. Compara sobre las mismas rutas, pero puede reducir la muestra y sesgarla hacia rutas fáciles. Ackermann se filtra adicionalmente por su propio éxito. Las tasas globales se imprimen por separado.
- **Frente de Pareto.** Se calcula explícitamente sobre el plano tiempo-error; no se conectan los puntos del barrido.
- **Reproducibilidad.** Con `mc.seed` numérico (y `opc.seed` en el experimento) cada ruta y su entorno se reproducen exactamente. Con `'shuffle'` no.
- **Experimento plano vs 3D.** Las cuatro simulaciones de una ruta comparten ruta, fricción y ruido; solo cambia `entorno.terrain`. El efecto del relieve y la interacción se reportan con IC bootstrap pareado.

## Cómo añadir un experimento

Escribe `ejecutar_experimento_<x>.m` aquí y un script delgado en `experimentos/` que cree la configuración, fije las opciones, ejecute y guarde en `resultados/`. Para variar un parámetro por condición, copia `cfg` y modifícalo (p. ej. `cfg_g.controlador.gc.s_max`) en lugar de editar los módulos.
