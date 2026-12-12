# Control inteligente de un rover rocker-bogie

Simulación en MATLAB de un rover a escala 1:4 con seis ruedas motrices y cuatro directrices. El objetivo es evaluar cómo cambian el seguimiento, la tasa de llegada y el esfuerzo mecánico al pasar de terreno plano a relieve 3D.

El modelo resuelve la suspensión y las cargas por rueda, proyecta la geometría sobre XY e integra la pose planar. Los controladores reciben la geometría nominal, los errores de seguimiento, la curvatura de la ruta y medidas de guiñada. La topografía y la articulación real quedan dentro de la planta.

## Inicio rápido

Abre la raíz del repositorio en MATLAB. El Triple FIS requiere Fuzzy Logic Toolbox (`sugfis` y `evalfis`). El estudio completo utiliza `parfor` para aprovechar Parallel Computing Toolbox cuando está disponible.

Para ver una comparación animada, ejecuta `rover`. El programa genera 25 rutas con semilla aleatoria por defecto y repite un caso seleccionado por puntuación. Esa animación ilustra un caso favorable y no representa el promedio.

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

Ejecuta cada etapa desde la raíz. Estas funciones regeneran archivos y pueden sobrescribir salidas locales.

| Comando MATLAB | Alcance y salidas |
|---|---|
| `addpath('experimentos'); ensayos_transitorios_plano()` | Desplazamiento lateral inicial y salida de curva en plano ideal. Exporta una figura. |
| `simular_fis_estandar(11)` | Una ruta 3D con los cuatro controladores. Genera los archivos FIS, tablas y figuras en `resultados/`. |
| `res = ejecutar_estudio_completo_fis()` | Ruta 11, barrido en 25 rutas y comparación pareada con plano. Lee las figuras FIS de la etapa anterior, actualiza el MAT y escribe figuras en `paper_ieee/figuras/`. |
| `exportar_assets_presentacion()` | Exportación opcional de imágenes, video y verificación numérica en `presentacion_assets/`. Requiere resultados previos. |

El estudio usa la semilla base 20260501. Para repetir la selección de rutas del estudio con el flujo exploratorio, usa `cfg = crear_configuracion(); cfg.estadisticos.mc.seed = 20260501; r = estadisticos.ejecutar_monte_carlo(cfg);`.

## Controladores

| Identificador | Estrategia |
|---|---|
| `ackermann` | Doble Ackermann con velocidad uniforme en las seis ruedas. |
| `geometrico` | Centro instantáneo de rotación (CIR) y velocidades por rueda. El barrido evalúa 0,30, 0,35, 0,40, 0,45 y 0,55 m/s. |
| `fuzzy_fis` | Tres sistemas Sugeno de ocho reglas cada uno para dirección, regularización del CIR y velocidad. |
| `fuzzy` | Dual-TSK analítico, conservado como referencia y para los experimentos de optimización genética. |

## Interpretación de los resultados

El estudio fijo da el mismo peso a los 25 intentos. La llegada se registra al entrar a menos de 0,14 m de la meta. Si se agotan los pasos se conservan el tiempo simulado y los errores observados hasta el final. La energía por metro mide el esfuerzo de oposición entre ruedas por distancia recorrida. No estima el consumo eléctrico total.

| Controlador | Llegadas | Tiempo por intento [s] | RMS lateral [cm] |
|---|---:|---:|---:|
| Doble Ackermann | 17/25 | 58,29 | 17,54 |
| CIR a 0,45 m/s | 20/25 | 44,68 | 11,39 |
| Triple FIS | 25/25 | 29,86 | 7,41 |

En las 20 rutas completadas por CIR nominal y Triple FIS, las medias son 30,027 y 29,736 s. La diferencia entre los promedios globales incluye el efecto de los cinco intentos fallidos del CIR.

El análisis exploratorio de `rover` filtra por éxito común en el barrido. Sus tablas pueden usar menos rutas. El estudio fijo compara plano y 3D por semilla y calcula intervalos percentiles del 95 % con 2000 remuestreos de las diferencias de RMS en centímetros.

## Módulos

`crear_configuracion.m` reúne los parámetros de cada paquete. Para un ensayo aislado, modifica una copia de la configuración.

- [Planta](+planta/README.md) — suspensión, entorno, actuadores y sensores.
- [Controlador](+controlador/README.md) — inferencia difusa y cinemática inversa.
- [Simulación](+simulacion/README.md) — lazo cerrado, historial y animación.
- [Estadísticos](+estadisticos/README.md) — rutas, métricas, Monte Carlo y bootstrap.
- [Utilidades](+util/README.md) — operaciones numéricas compartidas.

## Pruebas

```matlab
run('tests/test_escenarios.m')
run('tests/test_rocker_bogie.m')
run('tests/test_interfaces.m')
run('tests/test_resultados_entrega.m')
```

La última prueba verifica el MAT de referencia sin repetir el Monte Carlo. Si se cambian parámetros, compara los resultados nuevos con la referencia antes de actualizar los valores esperados.
