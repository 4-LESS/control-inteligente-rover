# Control de Seguimiento de Trayectorias para un Rover Rocker-Bogie (Escala 1/4 Perseverance): Comparación entre Cinemática Geométrica por CIR y Control Difuso Adaptativo Dual-TSK

Este repositorio contiene el entorno de simulación, análisis estadístico Monte Carlo y optimización evolutiva (`roverV3`) para estudiar bajo qué condiciones físicas de terreno 3D y contacto rueda-suelo se justifica el uso de un controlador difuso adaptativo (**Fuzzy Dual-TSK**) por sobre el control cinemático geométrico clásico basado en el **Centro Instantáneo de Rotación (CIR / ICR)**.

El documento resume el **estado actual del prototipo**, las **decisiones de diseño adoptadas**, los **resultados preliminares** y la **auditoría técnica / hoja de ruta** para formalizar cada subsistema con rigor de publicación científica (*paper-ready*).

---

## 1. Hipótesis Central y Planteamiento del Problema

En un rover planetario de 6 ruedas con dirección en las 4 esquinas (*4WS6WD*) y suspensión pasiva **rocker-bogie con diferencial** (basado en el rover *Perseverance* a escala $1/4$), el control cinemático clásico calcula el ángulo de dirección $\delta_i$ y la velocidad de rodadura $v_i$ de cada rueda imponiendo un único **Centro Instantáneo de Rotación (CIR)** sobre la geometría plana nominal $(x_{i,\text{nom}}, y_{i,\text{nom}})$.

Bajo la hipótesis ideal de terreno plano y rodadura sin deslizamiento, el modelo geométrico por CIR es exacto. Sin embargo, sobre terreno 3D irregular y deformable esta hipótesis se rompe por tres fenómenos acoplados:

1. **Cinemática 3D del Rocker-Bogie y proyección en el plano XY:** Al elevarse o descender las ruedas sobre obstáculos, la rotación del balancín ($\alpha_s$), del bogie ($\beta_s$) y la inclinación global del chasis ($\text{pitch }\theta, \text{roll }\phi$) —sumadas a la altura vertical $z_{\text{chasis}} \approx -0.18\text{ m}$ a la que cuelgan las ruedas bajo el eje diferencial— modifican dinámicamente la huella proyectada $(x_{i,\text{eff}}, y_{i,\text{eff}})$ y las velocidades horizontales de avance.
2. **Redistribución estática de fuerzas normales ($F_{n,i}$):** Los brazos de palanca del bogie, del balancín y la transferencia lateral por el centro de masa ($h_{\text{cg}}$) alteran las cargas normales por rueda, modificando qué ruedas dominan el equilibrio de tracción del chasis y el *scrub* mecánico (*pelea entre ruedas*).
3. **Deslizamiento inducido por gravedad en ladera (*side-hill / camber slip*):** Mientras que la aceleración centrífuga $v_x \omega$ disminuye cuadráticamente al reducir la velocidad, las componentes gravitatorias transversal ($g\sin\phi$) y longitudinal ($g\sin\theta$) dependen únicamente de la topografía. Por ello, **reducir la velocidad del controlador geométrico no elimina la deriva lateral ni la pérdida de guiñada en laderas**.

---

## 2. Arquitectura del Repositorio y Aislamiento Experimental

El código está dividido en cuatro paquetes desacoplados para garantizar que **ningún controlador tenga acceso a variables internas de la planta** (alturas del terreno, ángulos de articulación del rocker-bogie, posiciones efectivas proyectadas `wheel_pos_eff`, cargas normales `Fn_wheels`, fricción local `mu_eff` ni ángulos físicos de los servos `delta_actual`).

```text
roverV3/
├── rover.m                                      Script principal: Monte Carlo + animación triple + Pareto
├── crear_configuracion.m                        Raíz de composición de parámetros de los 4 módulos
├── +planta/                  [README.md]        Física del rover, rocker-bogie 3D, estática, contacto y sensores
│   ├── configuracion.m                          Parámetros físicos y vectores CAD 1/4 Perseverance
│   ├── geometria_nominal.m                      Único canal de diseño planta -> controlador (hoja de datos)
│   ├── resolver_rocker_bogie.m                  Cinemática directa 3D, solver Newton 6x6 y cargas estáticas
│   ├── proyectar_velocidades_ruedas.m           Proyección de rodadura según pendiente local por rueda
│   ├── evaluar_energia_y_pelea.m                Reconstrucción de twist ponderado por Fn y potencia de scrub
│   ├── aplicar_deslizamiento.m                  Círculo de fricción con pendiente (pitch/roll) y carga Fn
│   ├── crear_entorno.m / generar_mapa_terreno3d.m / generar_perfil_mu.m / evaluar_terreno3d.m
│   └── inicializar.m / paso.m
├── +controlador/             [README.md]        Leyes de control a bordo (ciegas al estado interno de la planta)
│   ├── configuracion.m                          Parámetros del Geométrico (gc), Fuzzy Base (fc) y Fuzzy GA (fc_ga)
│   ├── control_geometrico.m                     Ley de seguimiento ICR geométrica clásica
│   ├── control_fuzzy_icr_dualtsk.m              Controlador Fuzzy Dual-TSK con adaptación al deslizamiento
│   ├── cinematica_inversa_icr_unica.m           Reparto Ackerman/ICR a los 4 servos y 6 motores sobre geo nominal
│   └── crear.m / paso.m
├── +simulacion/              [README.md]        Lazo cerrado planta <-> controlador y visualización
│   ├── simular.m                                Integración paso a paso y registro de historiales H
│   ├── localizar_en_ruta.m                      Cálculo de errores de seguimiento (e_d, e_th)
│   └── animar_comparacion.m                     Animación sincronizada (2 o 3 rovers) y curvas temporales
├── +estadisticos/            [README.md]        Generación de rutas, Monte Carlo, bootstrap y Algoritmo Genético
│   ├── ejecutar_monte_carlo.m                   Evaluación multi-ruta + barrido de velocidad geométrico (Pareto)
│   ├── ejecutar_experimento_terreno.m           Experimento pareado controlado: Terreno Plano vs. Terreno 3D
│   ├── entrenar_fuzzy_ga.m                      Optimización evolutiva (GA) de los 18 parámetros del Fuzzy
│   └── analizar_resultados.m / calcular_metricas.m / extraer_metricas.m / puntuar_comparacion.m
├── experimentos/
│   ├── experimento_adaptabilidad_terreno.m      Ejecuta y grafica el estudio pareado Plano vs. 3D
│   └── entrenar_fuzzy_ga.m                      Entrena el Fuzzy con GA y valida en 25 rutas disjuntas
└── tests/
    ├── test_interfaces.m                        Verifica aislamiento estático planta/controlador y contratos
    └── test_rocker_bogie.m                      Valida las 4 propiedades físicas del rocker-bogie 3D
```

### Contrato de Interfaz Planta $\leftrightarrow$ Controlador

| Dirección | Señales permitidas | Origen |
|---|---|---|
| **Planta $\to$ Controlador (diseño)** | `Lf, Lr, Wc, Wm, max_steer, R_min, max_servo_speed, wheel_pos_local` | `planta.geometria_nominal` |
| **Planta $\to$ Controlador (cada $dt$)** | Errores $(e_d, e_\theta)$, curvatura local $(\kappa, d_{\text{vert}})$ y sensores $(\omega_{\text{odo}}, \omega_{\text{gyro}})$ | `simulacion.localizar_en_ruta` y `planta.paso` |
| **Controlador $\to$ Planta (cada $dt$)** | Consignas de dirección $\boldsymbol{\delta}_{\text{target}} \in \mathbb{R}^4$ y velocidades $\mathbf{v}_{\text{wheels}} \in \mathbb{R}^6$ | `controlador.paso` |

---

## 3. Avances Implementados y Decisiones de Diseño

### 3.1. Modelo Cinemático 3D del Rocker-Bogie con Diferencial (`+planta/resolver_rocker_bogie.m`)
Se reemplazó el modelo simplificado de brazos independientes por la cadena cinemática cerrada real del *Perseverance* a escala $1/4$:

- **Geometría CAD por lado ($s \in \{L, R\}$):**
  - El origen del marco del chasis se sitúa en el eje diferencial ($z = 0$).
  - El balancín (*rocker*) pivota en $\mathbf{P}_s = [0, \pm W_c, 0]^T$ y conecta rígidamente con la rueda delantera ($\mathbf{r}_F = [L_f, 0, -h_{\text{pivote}}]^T$) y con el pivote del bogie ($\mathbf{r}_B = [-L_r/2, 0, -(h_{\text{pivote}} - h_{\text{bogie}})]^T$).
  - El bogie pivota en $\mathbf{B}_s$ y porta la rueda media ($\mathbf{r}_{M,s} = [+L_r/2, \pm(W_m - W_c), -h_{\text{bogie}}]^T$) y la rueda trasera ($\mathbf{r}_{R,s} = [-L_r/2, 0, -h_{\text{bogie}}]^T$).
- **Grados de libertad y restricción diferencial:**
  El mecanismo tiene 6 grados de libertad agrupados en $\mathbf{q} = [z_0, \theta, \phi, \alpha_L, \beta_L, \beta_R]^T \in \mathbb{R}^6$, donde el mecanismo diferencial obliga a que los balancines giren en sentido opuesto respecto del chasis:
  $$\alpha_R = -\alpha_L$$
- **Cinemática directa y proyección 3D $\to$ XY con altura $z$:**
  Para cada lado $s$, las posiciones en el chasis son:
  $$\mathbf{F}_s = \mathbf{P}_s + R_{xz}(\alpha_s)\mathbf{r}_{F,s}, \quad \mathbf{B}_s = \mathbf{P}_s + R_{xz}(\alpha_s)\mathbf{r}_{B,s}, \quad \mathbf{M}_s = \mathbf{B}_s + R_{xz}(\alpha_s + \beta_s)\mathbf{r}_{M,s}, \quad \mathbf{R}_s = \mathbf{B}_s + R_{xz}(\alpha_s + \beta_s)\mathbf{r}_{R,s}$$
  Al rotar el chasis por cabeceo ($\theta$) y alabeo ($\phi$):
  $$\mathbf{p}_{i,\text{nivelado}}(\mathbf{q}) = \begin{bmatrix} 0 \\ 0 \\ z_0 \end{bmatrix} + R_y(\theta) R_x(\phi) \, \mathbf{p}_{i,\text{chasis}}(\alpha_s, \beta_s)$$
  Dado que las ruedas cuelgan a $z_{\text{chasis}} \approx -0.18\text{ m}$, esta transformación incorpora explícitamente el desplazamiento proyectado $-z_{\text{chasis}}\sin\theta \cos\phi$ y $-z_{\text{chasis}}\sin\phi$ que antes se omitía, elevando el desplazamiento medio proyectado en XY de $0.63\text{ cm}$ a **$2.22\text{ cm}$**.
- **Resolución por Newton-Raphson $6\times 6$:**
  Se imponen las 6 ecuaciones de contacto rueda-terreno re-muestreando el relieve en la posición XY proyectada:
  $$r_i(\mathbf{q}) = z_i(\mathbf{q}) - r_w - h_{\text{terreno}}\!\left(x_i(\mathbf{q}), y_i(\mathbf{q})\right) = 0, \quad i = 1,\dots,6$$
  El sistema se resuelve en 3–4 iteraciones con Jacobiano numérico y *warm-start* desde el estado $\mathbf{q}_{k-1}$ del paso anterior.

### 3.2. Reparto Estático de Cargas Normales
Se eliminó la heurística artificial `compliance_load = 160 * (dz - mean(dz))` y se implementó el equilibrio de momentos estático del mecanismo rocker-bogie:
- **Diferencial + transferencia lateral por centro de masa ($h_{\text{cg}}$):**
  $$W_n = m g \cos\theta \cos\phi, \qquad F_{L,R} = \frac{W_n}{2} \mp \frac{m g \cos\theta \sin\phi \, h_{\text{cg}}}{2 W_c}$$
- **Balancín y Bogie por lado $s \in \{L, R\}$:**
  $$N_{F,s} \, l_{F,s} = N_{b,s} \, l_{B,s} \quad (N_{F,s} + N_{b,s} = F_s), \qquad N_{M,s} \, d_{M,s} = N_{R,s} \, d_{R,s} \quad (N_{M,s} + N_{R,s} = N_{b,s})$$
  En terreno plano o suave, como $l_F = 2 l_B = 0.35\text{ m}$ y $d_M = d_R = 0.175\text{ m}$, cada rueda recibe cerca de $1/6$ de $W_n$ y la suma conserva exactamente $\sum_{i=1}^6 F_{n,i} = m g \cos\theta \cos\phi$.

### 3.3. Acoplamiento de Fuerzas Normales, Inclinación y Deslizamiento
- En `evaluar_energia_y_pelea.m`, la reconstrucción cinemática del *twist* pondera cada rueda según su carga normal $w_i = F_{n,i}/\bar{F}_n$, y la fuerza longitudinal de pelea se escala con $F_{n,i}/F_{n,\text{nom}}$.
- En `aplicar_deslizamiento.m`, la demanda sobre el círculo de fricción combina la aceleración centrífuga con las componentes gravitatorias de inclinación ($g\sin\phi$ y $g\sin\theta$) y modula la tracción disponible según la asimetría lateral de carga $|F_L - F_R|$.

### 3.4. Línea Base desde Cero (Doble Ackermann), Igualdad de Condiciones y Calibración por Algoritmo Genético
- **Línea base desde cero (`+controlador/control_doble_ackermann.m` y `cinematica_inversa_doble_ackermann.m`):** Se implementó un controlador `'ackermann'` puramente geométrico de línea base que:
  1. Avanza a velocidad longitudinal constante (`ac.v_ref = 0.36 m/s`) intentando únicamente seguir la línea mediante una ley tipo Stanley sobre el ángulo central virtual $\delta_c$.
  2. Aplica geometría **Doble Ackermann simétrica** ($\delta_{RL} = -\delta_{FL}$, $\delta_{RR} = -\delta_{FR}$ con semibatalla media $L_{\text{ack}} = (L_f + L_r)/2$).
  3. **No coordina velocidades diferenciales por radio de giro ni se preocupa por la energía de los motores centrales**: comanda la misma velocidad lineal $v_{\text{wheels},i} = v$ en las 6 ruedas. Esto demuestra cuantitativamente el costo energético ($\sim 31.2\text{ J/m}$ vs $\sim 4.7\text{ J/m}$, **6.5× más energía de pelea mecánica**) de no coordinar las ruedas mediante el CIR único.
- **Eliminación del *preview* en el Fuzzy:** Se desactivó toda anticipación de curvatura futura (`fc.use_preview = false`, `fc.speed_horizon = 0.0`). Tanto el Doble Ackermann, el Geométrico ICR como el Fuzzy reciben exactamente las mismas entradas locales instantáneas $(e_d, e_\theta, \kappa, d_{\text{vert}})$.
- **Entrenamiento con Algoritmo Genético (`+estadisticos/entrenar_fuzzy_ga.m`):** Se implementó un optimizador evolutivo de codificación real (Hipercubo Latino, elitismo anclado a la calibración base, cruce BLX-$\alpha$, mutación adaptativa y explotación local) sobre 18 parámetros del Fuzzy con restricciones de monotonicidad estructural ($g_{\text{large}} \ge g_{\text{small}}$ y $s_{\text{near}} < s_{\text{slow}} < \min(s_{\text{curve}}, s_{\text{mid}}) \le s_{\text{fast}}$).

---

## 4. Resultados Preliminares del Prototipo en Terreno 3D

Al evaluar los 4 niveles de control en igualdad de condiciones (sin *preview*) sobre rutas semialeatorias con relieve 3D y parches de fricción variable:

| Controlador | Tasas de Éxito (3D) | Tiempo medio (s) | Error lateral RMS (cm) | Energía de pelea ($\text{J/m}$) |
|---|---|---|---|---|
| **Doble Ackermann Base (6 ruedas a igual $v$, $\delta_R = -\delta_F$)** | **$70.0\%$** | **$36.12$** | **$17.221$** | **$31.161$** |
| Geométrico ICR ($s_{\max}=0.30\text{ m/s}$) | $88.0\%$ | $42.85$ | $10.145$ | $3.853$ |
| Geométrico ICR ($s_{\max}=0.35\text{ m/s}$) | $88.0\%$ | $37.24$ | $10.248$ | $4.237$ |
| Geométrico ICR ($s_{\max}=0.40\text{ m/s}$) | $88.0\%$ | $32.99$ | $10.388$ | $4.606$ |
| **Geométrico ICR ($s_{\max}=0.45\text{ m/s}$, nominal)** | **$88.0\%$** | **$29.72$** | **$10.552$** | **$4.997$** |
| Geométrico ICR ($s_{\max}=0.55\text{ m/s}$) | $88.0\%$ | $24.93$ | $11.220$ | $6.077$ |
| **Fuzzy Dual-TSK (Base, sin *preview*)** | **$100.0\%$** | **$29.19$** | **$6.952$** | $5.752$ |
| **Fuzzy Calibrado (GA, sin *preview*)** | **$100.0\%$** | **$29.82$** | **$6.790$** | **$5.659$** |

**Conclusión experimental del prototipo:** En terreno 3D con deslizamiento por pendiente, ningún ajuste de velocidad $s_{\max}$ del controlador geométrico logra bajar de $10.14\text{ cm}$ de error RMS ni evitar el $12\%$ de fallos de llegada a la meta, mientras que el Fuzzy completa el $100\%$ de las rutas con un error $\sim 35\%$ menor ($6.79\text{ cm}$) gracias a la detección de pérdida de guiñada ($\hat{\rho} = \omega_{\text{gyro}}/\omega_{\text{odo}}$ cae de $0.88$ en plano a $0.81$ en 3D).

---

## 5. Auditoría Crítica: Qué sigue "Vibecodeado" y Hoja de Ruta hacia Nivel Paper

Aunque la arquitectura modular y la cinemática 3D del rocker-bogie ya son sólidas, **varios bloques internos de contacto y del controlador contienen heurísticas empíricas (*ad-hoc*)** que un revisor de revista/congreso cuestionaría. A continuación se detalla qué debe reemplazarse y cómo formularlo rigurosamente en las próximas semanas.

### 5.1. Modelado Físico del Rover y Contacto Rueda-Suelo (`+planta/`)

1. **Unificar `evaluar_energia_y_pelea.m` y `aplicar_deslizamiento.m` en un modelo físico de contacto neumático/rueda-suelo:**
   - *Estado actual (heurístico):* Primero se calcula un `twist_odo` por mínimos cuadrados ponderados y luego, en `aplicar_deslizamiento.m`, se altera el *twist* mediante fórmulas empíricas con coeficientes arbitrarios (`tanh(abs(v_lat)*15)`, `k_long = 85`, `slope_lat_gain = 0.40`, `slope_long_gain = 0.35`, `load_imb_gain = 0.50`).
   - *Formulación nivel paper:* Resolver en cada paso el **equilibrio cuasiestático de fuerzas y momentos en el marco del chasis** para la velocidad del cuerpo $\boldsymbol{\nu} = [v_x, v_y, \omega]^T$:
     $$\sum_{i=1}^6 F_{x,i}(\boldsymbol{\nu}) - m g \sin\theta = 0, \qquad \sum_{i=1}^6 F_{y,i}(\boldsymbol{\nu}) + m g \cos\theta \sin\phi = 0, \qquad \sum_{i=1}^6 \left(x_{i,\text{eff}} F_{y,i}(\boldsymbol{\nu}) - y_{i,\text{eff}} F_{x,i}(\boldsymbol{\nu})\right) = 0$$
     donde cada rueda $i$ genera fuerzas $(F_{x,i}, F_{y,i})$ en función de su velocidad de deslizamiento local $\Delta \mathbf{v}_i = \mathbf{v}_{\text{rueda},i} - \mathbf{v}_{\text{suelo},i}(\boldsymbol{\nu})$ usando un **modelo de fricción de Dugoff o Pacejka isotrópico** acotado por el cono de Coulomb $\sqrt{F_{x,i}^2 + F_{y,i}^2} \le \mu_i F_{n,i}$ (o terramecánica simplificada de Bekker-Wong para suelo granular). Con esto:
     - El deslizamiento lateral $\beta$, la pérdida de guiñada y la pérdida longitudinal emergen directamente de $\boldsymbol{\nu}$ sin constantes mágicas.
     - La potencia de pelea mecánica queda definida rigurosamente por la disipación interfacial $P_{\text{fight}} = \sum_{i=1}^6 \mathbf{F}_i \cdot \Delta \mathbf{v}_i + \sum_{i=1}^6 R_a I_i^2$.

2. **Estática 3D completa del Rocker-Bogie (transferencia longitudinal por $\theta$ y normales locales):**
   - *Estado actual:* `calcular_cargas_estaticas` incluye transferencia lateral por `roll` ($h_{\text{cg}}$) y momentos de eslabón, pero omite la transferencia longitudinal por `pitch` ($m g \sin\theta \, h_{\text{cg}}$) sobre el chasis y asume fuerzas de contacto paralelas al eje $z$ del chasis en vez de normales a la pendiente local $\nabla h(x_i, y_i)$.
   - *Formulación nivel paper:* Usar el principio de trabajos virtuales con el mismo Jacobiano geométrico $J_{\mathbf{q}}$ del solver de Newton o añadir el par de cabeceo gravitatorio y la reacción del diferencial en el equilibrio cuasiestático 3D.

3. **Separar la odometría medida (`medidas.w_odo`) del *twist* físico de la planta:**
   - *Estado actual:* `medidas.w_odo = twist_odo(3)` se calcula usando `wheel_pos_eff` y `v_wheels_horizontal` (que ya contienen la proyección 3D del terreno).
   - *Formulación nivel paper:* En un rover real, el estimador odométrico interno calcula $\omega_{\text{odo}}$ usando únicamente los encoders de rueda $(\mathbf{v}_{\text{enc}}, \boldsymbol{\delta}_{\text{enc}})$ y la matriz pseudoinversa constante de la **geometría nominal** (`wheel_pos_local`). Separar ambas variables hará que $\omega_{\text{odo}}$ refleje fielmente la ceguera geométrica del computador de a bordo.

4. **Cinemática de integración 3D en `planta.paso.m`:**
   - *Estado actual:* Se integra la pose en 2D como $\dot{\mathbf{p}}_{xy} = R_z(\psi)[v_x; v_y]$ y $\dot{\psi} = \omega$.
   - *Formulación nivel paper:* Proyectar la velocidad del cuerpo al marco inercial mediante las dos primeras filas de la matriz de rotación 3D completa $R_z(\psi)R_y(\theta)R_x(\phi)\,[v_x, v_y, 0]^T$ y relacionar la tasa de guiñada con la velocidad angular del cuerpo $\dot{\psi} = \omega \cos\phi / \cos\theta$.

### 5.2. Modelado del Ambiente (`+planta/generar_mapa_terreno3d.m` y `generar_perfil_mu.m`)

1. **Campo espacial de fricción $\mu(x, y)$ y escenarios *split-$\mu$* (fricción asimétrica izquierda/derecha):**
   - *Estado actual:* `mu_path` es un vector 1D muestreado sobre la curva de referencia (`idx_ruta`), lo que obliga a pasar `idx_ruta` a `planta.paso` y hace que las 6 ruedas tengan siempre exactamente el mismo $\mu$ en cada instante.
   - *Formulación nivel paper:* Definir $\mu(x, y)$ como un campo espacial 2D en coordenadas del mundo (p. ej. parches de regolito blando / roca, o correlacionado con la pendiente local). Esto elimina la deuda técnica de `idx_ruta` en `planta.paso` y permite evaluar maniobras sobre **fricción asimétrica ($\mu_L \neq \mu_R$)**, donde las ruedas izquierdas y derechas tienen distinta tracción y generan un momento de guiñada perturbador que el controlador geométrico no puede rechazar.

2. **Parametrización espectral y controlada de la topografía 3D:**
   - *Estado actual:* Suma de $N=30$ gaussianas elípticas con amplitudes individuales hasta `amp_max = 0.16 m` que pueden superponerse sin cota global.
   - *Formulación nivel paper:* Normalizar el mapa de alturas generado para fijar de forma controlada la rugosidad RMS $\sigma_h$ [m] y la pendiente máxima $\theta_{\max}$ [deg], o emplear campos aleatorios gaussianos con densidad espectral de potencia (PSD tipo ley de potencias estándar en topografía planetaria). Esto permitirá presentar curvas de desempeño en función de un parámetro físico limpio de rugosidad $\sigma_h \in [0, 0.15]\text{ m}$.

### 5.3. Formalización del Controlador Difuso (`+controlador/control_fuzzy_icr_dualtsk.m`)

1. **Depuración de factores heurísticos hacia una estructura Takagi-Sugeno-Kang (Dual-TSK) canónica:**
   - *Estado actual:* `control_fuzzy_icr_dualtsk.m` combina dos sistemas de inferencia con varias cascadas ad-hoc (`regularization_context = 0.15 + 0.85*(1 - urgency)`, `1 + slip_ff_gain*(1/max(rho,0.5) - 1)`, `servo_speed_penalty * mu_servo * (1 - urgency)`). Aunque funciona bien en simulación, en un paper es difícil justificar por qué existen tantos parches algebraicos fuera de la base de reglas difusas.
   - *Formulación nivel paper:* Consolidar toda la ley de control en **dos tablas de reglas TSK de orden cero/uno limpias y explícitas** (que puedan escribirse en dos tablas en el artículo):
     - **FIS-1 (Dirección / Ley de guiñada y compensación de deslizamiento):**
       - Entradas normalizadas: error compuesto $e_c = e_\theta + \arctan(e_d / L_{\text{la}})$, índice de deslizamiento estimado $\hat{\sigma}_{\text{slip}} = 1 - \hat{\rho}$, y tasa de cambio de dirección $|\Delta \eta|$.
       - Salidas TSK (partición de unidad $\sum_{r} w_r = 1$): ganancia efectiva de corrección $K_e$, factor de prealimentación de curvatura $K_{ff}$ y coeficiente de filtrado $\lambda_{\eta}$.
     - **FIS-2 (Supervisor de velocidad longitudinal):**
       - Entradas normalizadas: demanda de curvatura $|\eta_{\text{raw}}|$, índice de deslizamiento $\hat{\sigma}_{\text{slip}}$ y desfase de actuador $e_{\text{servo}}$.
       - Salida TSK: velocidad longitudinal objetivo $s_{\text{fuzzy}} = \sum_{r=1}^4 w_r s_r$.
   - Esto reduce el número de hiperparámetros de $\sim 25$ a $\sim 10\text{–}12$ parámetros con significado físico transparente, facilitando tanto la demostración de estabilidad (Lyapunov / pasividad de ganancias interpoladas) como la optimización por Algoritmo Genético.

2. **Estudio de Ablación para el Paper:**
   Para que la contribución sea irrefutable frente a revisores, el experimento final del paper debe reportar una tabla de ablación con 5 variantes sobre el mismo banco de rutas:
   1. **Geométrico ICR nominal** ($s_{\max}$ fijo + barrido de Pareto).
   2. **Geométrico ICR + supervisor de velocidad por curvatura** (para aislar el efecto de frenar en curvas).
   3. **Fuzzy Dual-TSK sin adaptación de slip** ($\hat{\rho} \equiv 1$, solo ganancias no lineales y amortiguamiento de servos).
   4. **Fuzzy Dual-TSK completo (Base)** (con estimador $\hat{\rho} = \omega_{\text{gyro}}/\omega_{\text{odo}}$).
   5. **Fuzzy Dual-TSK optimizado por GA** (`entrenar_fuzzy_ga`).

---

## 6. Ejecución Rápida

Desde MATLAB (con la carpeta raíz `roverV3` como directorio de trabajo):

```matlab
% 1) Ejecutar pruebas unitarias de física rocker-bogie y aislamiento de módulos
run('tests/test_rocker_bogie.m')
run('tests/test_interfaces.m')

% 2) Ejecutar Monte Carlo completo + animación triple (Geométrico, Fuzzy Base, Fuzzy GA) + Pareto
rover

% 3) Ejecutar estudio estadístico pareado (Terreno Plano vs. Relieve 3D con IC 95% bootstrap)
run('experimentos/experimento_adaptabilidad_terreno.m')

% 4) Re-entrenar los parámetros del controlador Fuzzy con Algoritmo Genético
run('experimentos/entrenar_fuzzy_ga.m')
```
