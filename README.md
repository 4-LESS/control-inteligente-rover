# Control inteligente de un rover rocker-bogie

Simulación en MATLAB de un rover a escala 1:4 con seis ruedas motrices y cuatro directrices. El objetivo es evaluar cómo cambian el seguimiento, la tasa de llegada y el esfuerzo mecánico al pasar de terreno plano a relieve 3D.

El modelo resuelve la suspensión y las cargas por rueda, proyecta la geometría sobre XY e integra la pose planar. Los controladores reciben la geometría nominal, los errores de seguimiento, la curvatura de la ruta y medidas de guiñada. La topografía y la articulación real quedan dentro de la planta.

## Inicio rápido

Abre la raíz del repositorio en MATLAB. El Triple FIS requiere Fuzzy Logic Toolbox (`sugfis` y `evalfis`). El estudio completo utiliza `parfor` para aprovechar Parallel Computing Toolbox cuando está disponible.

Ejecuta `r = main('ruta', 11, false)` para simular una ruta sin exportar archivos. Con `main('demo')` se generan 25 rutas con semilla aleatoria y se anima un caso favorable seleccionado por puntuación. La animación ilustra ese caso, mientras que las tablas del estudio resumen todos los intentos.

Para consultar los resultados guardados sin lanzar simulaciones ni escribir archivos, ejecuta lo siguiente.

```matlab
datos = load('resultados/resultados_triple_fis_25rutas.mat','res');
r = datos.res;
idx = find(abs(r.s_list - 0.45) < 1e-9);
g = r.G_pareto3d(:,:,idx);
exito_pct = 100 * mean([r.A_3d(:,1), g(:,1), r.FIS_3d(:,1)])
```

Las columnas del resultado corresponden a Doble Ackermann, CIR nominal y Triple FIS, en ese orden.

## Ejecución reproducible

Ejecuta cada etapa desde la raíz. `main` carga `src/` y `experimentos/` mediante `startup.m`. Si llamas a los paquetes directamente, ejecuta primero `startup`. Las salidas nuevas van a `build/`, que Git ignora. En `resultados/` quedan el MAT de referencia y las figuras originales de respuesta al escalón. Los archivos FIS, tablas y gráficos de la ruta se regeneran con `main('ruta', 11)`.

| Comando MATLAB | Resultado |
|---|---|
| `main('plano')` | Escalón lateral y salida de curva en plano ideal. Guarda una figura en `build/figuras/`. |
| `r = main('ruta', 11)` | Una ruta con cuatro controladores. Exporta tres sistemas FIS, sus tablas y siete figuras. |
| `r = main('estudio')` | Ruta 11, 25 rutas 3D y comparación pareada en plano. Guarda el MAT y cinco figuras sin depender de otras etapas. |
| `r = main('estudio', false)` | Repite el estudio y guarda solo el MAT. |
| `main('presentacion')` | Usa el MAT de referencia y construye los FIS desde la configuración para generar imágenes, video y verificación en `build/presentacion_assets/`. |

Para regenerar solo las láminas y la verificación numérica, ejecuta `main('presentacion', false)`. El esquema del rover viene incluido en `experimentos/recursos/`. El video requiere un entorno gráfico compatible con MATLAB.

Para repetir la selección de rutas del estudio con el flujo exploratorio, usa la misma semilla base.

```matlab
cfg = crear_configuracion();
cfg.estadisticos.mc.seed = 20260501;
r = main('demo', cfg);
```

## Controladores

| Identificador | Estrategia |
|---|---|
| `ackermann` | Doble Ackermann con velocidad uniforme en las seis ruedas. |
| `geometrico` | Centro instantáneo de rotación (CIR) y velocidades por rueda. El barrido evalúa 0,30, 0,35, 0,40, 0,45 y 0,55 m/s. |
| `fuzzy_fis` | Tres sistemas Sugeno de ocho reglas cada uno para dirección, regularización del CIR y velocidad. |
| `fuzzy` | Dual-TSK analítico, usado como referencia en la ruta individual, el estudio y la respuesta al escalón. |

## Interpretación de los resultados

El estudio fijo da el mismo peso a los 25 intentos. La llegada se registra al entrar a menos de 0,14 m de la meta. Si se agotan los pasos se conservan el tiempo simulado y los errores observados hasta el final. La energía por metro mide el esfuerzo de oposición entre ruedas por distancia recorrida. No estima el consumo eléctrico total.

| Controlador | Llegadas | Tiempo por intento [s] | RMS lateral [cm] |
|---|---:|---:|---:|
| Doble Ackermann | 17/25 | 58,29 | 17,54 |
| CIR a 0,45 m/s | 20/25 | 44,68 | 11,39 |
| Triple FIS | 25/25 | 29,86 | 7,41 |

En las 20 rutas completadas por CIR nominal y Triple FIS, las medias son 30,027 y 29,736 s. La diferencia entre los promedios globales incluye el efecto de los cinco intentos fallidos del CIR.

El análisis exploratorio de `main('demo')` filtra por éxito común en el barrido. Sus tablas pueden usar menos rutas. El estudio fijo compara plano y 3D por semilla y calcula intervalos percentiles del 95 % con 2000 remuestreos de las diferencias de RMS en centímetros.

## Organización del código

| Ubicación | Responsabilidad |
|---|---|
| [Configuración](src/+config/) | `crear_configuracion.m` reúne los parámetros físicos, de control, simulación y experimentos. |
| [Entorno](src/+entorno/) | Rutas, topografía, fricción y ruido reproducibles por semilla. |
| [Planta](src/+planta/README.md) | Suspensión, actuadores, contacto y sensores. |
| [Controlador](src/+controlador/README.md) | Cinemática y estrategias de control. El subpaquete `+fis` construye, evalúa y exporta los sistemas Sugeno. |
| [Simulación](src/+simulacion/README.md) | Integración temporal e historial. |
| [Ensayos](src/+ensayos/) | Barrido fijo, Monte Carlo exploratorio y comparación de terrenos. |
| [Análisis](src/+analisis/README.md) | Métricas, resúmenes, máscaras e intervalos de confianza. |
| [Visualización](src/+visualizacion/) | Animaciones y figuras de los experimentos. |
| [Utilidades](src/+util/README.md) | Operaciones numéricas compartidas. |

### Entradas de los experimentos

| Modo de `main` | Función |
|---|---|
| `ruta` | [ejecutar_ruta](experimentos/ejecutar_ruta.m) |
| `estudio` | [ejecutar_estudio](experimentos/ejecutar_estudio.m) |
| `demo` | [ejecutar_demo](experimentos/ejecutar_demo.m) |
| `plano` | [ejecutar_plano](experimentos/ejecutar_plano.m) |
| `presentacion` | [exportar_presentacion](experimentos/exportar_presentacion.m) |

La comparación plano–3D se ejecuta dentro del estudio. La demo y el estudio usan el mismo barrido de velocidades, con distintas muestras para el resumen estadístico. Los nombres de los campos del MAT y los identificadores de los controladores se mantienen para poder comparar las corridas.

El script [respuesta_escalon.m](experimentos/respuesta_escalon.m) conserva los parámetros calibrados `fc_ga` y escribe en `resultados/figuras_escalon/`.

## Pruebas

```matlab
run('tests/test_escenarios.m')
run('tests/test_rocker_bogie.m')
run('tests/test_interfaces.m')
run('tests/test_resultados_entrega.m')
```

La cuarta prueba comprueba el MAT guardado. Para validar ambos controladores difusos y volver a simular el estudio completo, ejecuta también las pruebas de integración.

```matlab
run('tests/test_variantes.m')
run('tests/test_regresion_estudio.m')
```

La regresión compara la tabla individual, las máscaras, las semillas y las matrices del estudio con la referencia. Admite diferencias absolutas menores que `1e-9` en los arreglos numéricos.
