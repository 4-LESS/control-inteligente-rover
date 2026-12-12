# +analisis

Las funciones de este paquete reciben historiales o matrices de resultados. `analisis.calcular_metricas(H)` devuelve campos con nombre y `analisis.extraer_metricas(H)` mantiene el orden de columnas de los experimentos. `analisis.resumir_barrido` reúne el estudio pareado y llama a `analisis.degradacion_rms` para estimar sus intervalos de confianza.

## Vector de métricas (`extraer_metricas`)

1 reached · 2 tiempo · 3 rms lateral · 4 max lateral · 5 rms rumbo [deg] · 6 rms servo [deg] · 7 energía de pelea · 8 energía por metro · 9 potencia media de pelea · 10 longitud recorrida · 11 distancia final · 12 saturación máx [deg] · 13 saturación rms [deg] · 14 muestras saturadas [%] · 15 variación ICR [deg/s] · 16 variación de orden de servo [deg/s].

La puntuación usa las métricas 2, 3, 4, 5, 6, 8, 12, 13, 14, 15 y 16 (11 costes). Dominancia del Fuzzy: no empeorar ninguna más que `pareto_tolerance` y mejorar al menos una por encima de ella.

## Estudio reproducible de 25 rutas

`ejecutar_estudio_completo_fis` evalúa las 25 rutas, incluidos los intentos fallidos. Añade ITSE, potencia pico y energía acumulada en las columnas 17 a 19. Por compatibilidad con el MAT, la columna 19 usa `H.E_fight(n_steps)`, que excluye el último intervalo. Para la energía completa usa la columna 7. Las máscaras `mask_common_3d` y `mask_pair` incluyen las 25 observaciones. Para cada ruta se resta el RMS plano al RMS 3D antes de calcular el intervalo con `degradacion_rms`.

## Análisis exploratorio de rover.m

- **Comparabilidad.** La tabla y el gráfico de compromiso usan la **intersección** de rutas completadas por el Fuzzy y por todos los niveles del barrido geométrico. Compara sobre las mismas rutas, pero puede reducir la muestra y sesgarla hacia rutas fáciles. Ackermann se filtra adicionalmente por su propio éxito. Las tasas globales se imprimen por separado.
- **Frente de Pareto.** Se calcula explícitamente sobre el plano tiempo-error; no se conectan los puntos del barrido.
- **Reproducibilidad.** Con `mc.seed` numérico (y `opc.seed` en el experimento) cada ruta y su entorno se reproducen exactamente. Con `'shuffle'` no.
- **Experimento plano vs 3D.** Las cuatro simulaciones de una ruta comparten ruta, fricción y ruido; solo cambia `entorno.terrain`. El efecto del relieve y la interacción se reportan con IC bootstrap pareado.
