# +controlador

El estudio compara Doble Ackermann, CIR geométrico y Triple FIS Sugeno (`fuzzy_fis`). El Dual-TSK analítico (`fuzzy`) se conserva como referencia en el estudio y el escalón. Ambos controladores difusos comparten la estimación de guiñada, la predicción de servos, el esfuerzo normalizado, los pesos de velocidad y el frenado. La inferencia y los límites de dirección son específicos de cada controlador.

`controlador.fis.crear_sistemas(fc)` construye tres objetos Sugeno. El primero adapta las ganancias de dirección, el segundo suaviza los cambios del CIR y el tercero regula la velocidad. `controlador.fis.control_triple_fis` los evalúa en ese orden y estima el deslizamiento a partir de la diferencia de guiñada entre odometría y giroscopio.

## API

| Función | Qué hace |
|---|---|
| `config.parametros_controlador(geometria)` | Parámetros `ac`, `gc`, `fc`, `fc_ga`, `cmd_blend` y copia de la geometría nominal |
| `crear(tipo, cfg, dt)` | Instancia `'ackermann'`, `'geometrico'`, `'fuzzy'` o `'fuzzy_fis'` con su estado inicial |
| `paso(ctrl, y)` | Un ciclo: `[u, ctrl] = controlador.paso(ctrl, y)` |

Internas: `control_doble_ackermann`, `cinematica_inversa_doble_ackermann`, `control_geometrico`, `controlador.control_dual_tsk`, `cinematica_inversa_icr_unica`.

## Contrato de `controlador.paso`

**Entrada `y`** (todo lo que el controlador puede saber):

| Campo | Significado |
|---|---|
| `e_d`, `e_th` | Error lateral [m] y de rumbo [rad] respecto de la ruta |
| `kappa`, `d_vert` | Curvatura en el punto de referencia y distancia al próximo evento de curvatura |
| `preview` | `struct(kappa, idx, ds)`: curvatura de la ruta |
| `w_odo`, `w_gyro` | Guiñada por odometría y por giroscopio del ciclo anterior |

**Salida `u`:** `delta_target` (4x1), `v_wheels` (6x1), `v_cmd`, `w_cmd`, `eta_cmd`, `s_virtual`, `sat` y `diag` (señales internas con valores neutros si el controlador no las usa).

## Qué sabe y qué no sabe

- Sabe: errores de seguimiento, curvatura/preview, sensores de guiñada, su historial de comandos y la geometría **nominal**.
- No sabe: alturas, pitch/roll, articulación, posiciones efectivas de ruedas, ángulos físicos de servo, fricción local ni masa. Debe corregir esas diferencias a través de los errores que observa.
- `estado.delta_est` es una predicción open-loop del servo calculada desde los comandos previos y `geometria.max_servo_speed`. Es un modelo interno, no una lectura de sensor.
- La cinemática inversa usa siempre `geometria.wheel_pos_local` (geometría nominal).

## Cómo añadir un controlador

1. Crea `control_<nombre>.m` con la firma `[v, w, dbg(, state)] = ...(e_d, e_th, kappa, d_vert, ...)`; `dbg.s` es obligatorio.
2. Añade un `case` en `controlador.crear` (validación) y en `controlador.paso` (`switch`).
3. Si usa estado propio, inicialízalo en `crear`.

`paso` aplica el filtro `cmd_blend`, la cinemática inversa y el modelo de servo a cualquier controlador, así que el nuevo no los reimplementa.

## Desajuste de modelo

Para estudiar qué pasa si el controlador asume un servo distinto del real, cambia solo `cfg.controlador.geometria.max_servo_speed` (la planta conserva `cfg.planta.servo.max_speed`).
