#set text(lang: "es")
#set math.equation(numbering: "(1)")

= Memoria de diseño - Filtro de Kalman

== Vector de estados y marco de referencia

La orientación se describe con los ángulos roll-pitch-yaw (RPY):

$ eta = vec(phi, theta, psi) $

donde $phi$ es el roll (rotación alrededor de $x_b$), $theta$ el pitch (alrededor de $y_b$) y $psi$ el yaw (alrededor de $z_b$). Como el giróscopo tiene un sesgo que cambia lentamente, se agrega un estado de sesgo por eje, $bold(b) = [b_phi, b_theta, b_psi]^T$. El vector de estados a estimar es entonces

$ bold(x) = vec(eta, bold(b)) = [phi, theta, psi, b_phi, b_theta, b_psi]^T in RR^6. $

Como marco inercial se usa la convención NED (North-East-Down): $x_n$ hacia el norte, $y_n$ hacia el este y $z_n$ hacia abajo.

== De la velocidad angular medida a las tasas de Euler

El giróscopo mide $omega_b = [p, q, r]^T$ en el marco del cuerpo, que se relaciona con las tasas de Euler mediante $dot(eta) = T(phi, theta) omega_b$ (ec. 10 de la guía). Como el filtro de Kalman clásico requiere un modelo lineal, se usa la aproximación para inclinaciones pequeñas $T approx I$, con lo cual $dot(eta) approx omega_b$.

=== Error de la aproximación $T approx I$

Se comparan las tasas de Euler reales, $dot(eta) = T omega_b$, con las aproximadas, $dot(eta) approx omega_b$, mediante el error relativo

$ e = (norm((T - I) omega_b)) / (norm(T omega_b)). $ <eq-error>

El error es lineal en $omega_b$, así que solo depende de su dirección. Se tomó $omega_b = [1, 1, 1]^T$ rad/s (igual rotación en los tres ejes).

#figure(
  table(
    columns: 6,
    align: center,
    table.header([$phi = theta$], [$T omega_b$ (rad/s)], [Error $dot(phi)$], [Error $dot(theta)$], [Error $dot(psi)$], [Error $e$]),
    [$10 degree$], [$[1.204, 0.811, 1.176]^T$], [17.0 %], [23.3 %], [15.0 %], [17.6 %],
    [$30 degree$], [$[1.789, 0.366, 1.577]^T$], [44.1 %], [173.2 %], [36.6 %], [48.3 %],
  ),
  caption: [Error de la aproximación $T approx I$ con $omega_b = [1, 1, 1]^T$ rad/s.],
) <tab-error>

El error por componente no es una buena medida: a $30 degree$ el de $dot(theta)$ es 173 % porque la tasa real es pequeña ($0.366$ rad/s). Por eso se usa el error vectorial $e$. La @fig-vectores muestra la diferencia entre ambos vectores en magnitud y dirección.

#figure(
  image("images/fig3_vectores_3d.pdf", width: 90%),
  caption: [Vector de tasas de Euler real y aproximado en el espacio $(dot(phi), dot(theta), dot(psi))$.],
) <fig-vectores>

Como $e$ depende de la dirección de $omega_b$, el valor obtenido con $[1,1,1]^T$ no es necesariamente el máximo. Para encontrar el peor caso se evaluó $e$ en 20 000 direcciones unitarias distribuidas uniformemente sobre la esfera (malla de Fibonacci) y se tomó el máximo para cada ángulo. El resultado se puede verificar analíticamente: si $E = T^(-1)$ es la matriz de la ec. 9 de la guía,

$ E(phi, theta) = mat(1, 0, -sin theta; 0, cos phi, sin phi cos theta; 0, -sin phi, cos phi cos theta), $

y se toma $bold(v) = T omega_b$ (luego $omega_b = E bold(v)$), la @eq-error queda

$ e = (norm((I - E) bold(v))) / (norm(bold(v))), $

cuyo máximo sobre todas las direcciones es el mayor valor singular de $I - E(phi, theta)$. Ambos métodos coinciden: el peor caso es 24.6 % a $10 degree$ y 72 % a $30 degree$. La @fig-error muestra $e$ en función del ángulo para $omega_b = [1,1,1]^T$, para el promedio sobre todas las direcciones y para el peor caso.

#figure(
  image("images/fig2_error_vs_angulo.pdf", width: 75%),
  caption: [Error relativo de la aproximación $T approx I$ en función de $phi = theta$.],
) <fig-error>

La aproximación tiene un error del orden de 18 % a $10 degree$ y de 48 % a $30 degree$. Este error se incluye en la covarianza de proceso $bold(Q)$.

== Modelo discreto: matrices $bold(F)$ y $bold(G)$

Con integración de Euler hacia adelante a $f_s = 1$ kHz ($Delta t = 1$ ms) y el sesgo modelado como caminata aleatoria, el modelo discreto es

$ eta_(k+1) = eta_k + (omega_k - bold(b)_k) Delta t + bold(w)_(eta,k) $ <eq-eta>
$ bold(b)_(k+1) = bold(b)_k + bold(w)_(b,k) $ <eq-b>

Tomando como entrada la velocidad angular medida, $bold(u)_k = omega_k$, el sistema queda $bold(x)_(k+1) = bold(F) bold(x)_k + bold(G) bold(u)_k + bold(w)_k$, con

$ bold(F) = mat(I_3, -Delta t I_3; 0_3, I_3), quad bold(G) = mat(Delta t I_3; 0_3). $

== Covarianza de proceso $bold(Q)$

El ruido de proceso entra de forma aditiva en cada estado:

- $bold(w)_eta$ (ángulos): lo que la @eq-eta no modela, es decir, el ruido blanco del giróscopo y el error de la aproximación $T approx I$.
- $bold(w)_b$ (sesgos): la variación del sesgo entre muestras, no el sesgo en sí. Representa su deriva lenta, principalmente por temperatura.

Se supone que los ángulos son independientes entre sí, al igual que los sesgos, por lo que $bold(Q)$ es diagonal:

$ bold(Q) = mat(q_eta I_3, 0_3; 0_3, q_b I_3). $

*Ángulos.* Se considera una inclinación de operación de $plus.minus 15 degree$ y una velocidad angular de $30 degree"/s"$. Con la @eq-error, a $15 degree$ el error es $e = 26.2 %$. El error de ángulo por muestra es

$ sigma_eta = e dot.c norm(omega_b) dot.c Delta t = 0.262 dot.c 0.524 "rad/s" dot.c 10^(-3) "s" = 1.37 times 10^(-4) "rad", $

$ q_eta = sigma_eta^2 approx 2 times 10^(-8) "rad"^2. $

El ruido del giróscopo según la hoja de datos (Tabla 3) es $0.007 degree"/s"\/sqrt("Hz")$, que equivale a una varianza por muestra de $(0.007 dot.c pi\/180)^2 dot.c Delta t = 1.5 times 10^(-11) "rad"^2$. Es tres órdenes de magnitud menor que el error de modelo, así que no se tiene en cuenta.

*Sesgos.* La hoja de datos no da la desviación de Allan, por lo que se usa el coeficiente de temperatura del offset, $0.05 degree"/s/K"$ (Tabla 3). Suponiendo un cambio de 2 K en 10 min, el sesgo varía $0.1 degree"/s" = 1.75 times 10^(-3)$ rad/s en $N = 600 "s" \/ Delta t = 6 times 10^5$ muestras. Para una caminata aleatoria la varianza crece linealmente con el número de pasos:

$ q_b = (1.75 times 10^(-3))^2 / (6 times 10^5) approx 5 times 10^(-12) ("rad/s")^2. $

Por tanto,

$ bold(Q) = "diag"(2 times 10^(-8), 2 times 10^(-8), 2 times 10^(-8), 5 times 10^(-12), 5 times 10^(-12), 5 times 10^(-12)). $

== Vector de observación: matriz $bold(H)$

En reposo el acelerómetro mide principalmente la gravedad. En NED la gravedad es $bold(g)_n = [0, 0, g]^T$, y en el marco del cuerpo se obtiene con la matriz de rotación transpuesta:

$ bold(g)_b = vec(g_x, g_y, g_z) = bold(R)^T bold(g)_n = vec(-sin theta, sin phi cos theta, cos phi cos theta) g $ <eq-gb>

donde $bold(R) = R_z (psi) R_y (theta) R_x (phi)$. El yaw no aparece, porque la gravedad no tiene información sobre el rumbo. Despejando los ángulos:

$ phi = "atan2"(g_y, g_z), quad theta = "atan2"(-g_x, sqrt(g_y^2 + g_z^2)) $ <eq-ang-acc>

El acelerómetro no mide la gravedad sino la fuerza específica; en reposo $bold(f)_b = -bold(g)_b$, por lo que las ecuaciones se aplican a $-bold(f)_b$. Además, las lecturas se pasan del marco del sensor al marco del cuerpo según el montaje de la placa (flecha $x$ del sensor hacia la derecha y flecha $y$ hacia adelante): $x_b = y_s$, $y_b = x_s$, $z_b = -z_s$.

Como $psi$ no es observable con solo la IMU, la observación es $bold(z)_k = [phi, theta]^T$, calculada con la @eq-ang-acc, y

$ bold(H) = mat(1, 0, 0, 0, 0, 0; 0, 1, 0, 0, 0, 0). $

== Covarianza de medición $bold(R)$

Con la IMU quieta se registraron 118 s (23 600 muestras) y se calculó la varianza de $phi_"acc"$ y $theta_"acc"$:

#figure(
  table(
    columns: 4,
    align: center,
    table.header([], [Media], [$sigma$], [$sigma^2$ (rad²)]),
    [$phi_"acc"$], [$-2.10 degree$], [$0.255 degree$], [$1.987 times 10^(-5)$],
    [$theta_"acc"$], [$-4.67 degree$], [$0.242 degree$], [$1.785 times 10^(-5)$],
  ),
  caption: [Acelerómetro en reposo (118 s).],
) <tab-R>

La correlación entre ambos es $0.014$, así que $bold(R)$ es diagonal:

$ bold(R) = "diag"(1.987 times 10^(-5), 1.785 times 10^(-5)) "rad"^2, $

del mismo orden que el valor de la hoja de datos ($2.7 times 10^(-5) "rad"^2$, Tabla 13).

El filtro supone que este ruido es blanco y gaussiano. La desviación de Allan (@fig-allan) cae con pendiente $-1\/2$, propia del ruido blanco, hasta $tau approx 2$ s; por encima aparece una deriva lenta de unos $0.01 degree$, despreciable a la escala del filtro (1 ms).

#figure(
  image("images/fig_allan.pdf", width: 100%),
  caption: [Desviación de Allan en reposo. Líneas punteadas: pendiente $-1\/2$ (ruido blanco).],
) <fig-allan>

El histograma (@fig-hist) coincide con una distribución normal de la misma varianza. Se excluyeron 5 muestras a más de $5 sigma$ causadas por golpes a la mesa; quitarlas cambia la varianza menos de 1 %.

#figure(
  image("images/fig_histograma_acc.pdf", width: 100%),
  caption: [Histograma de $phi_"acc"$ y $theta_"acc"$ en reposo frente a $cal(N)(0, sigma^2)$.],
) <fig-hist>

Esta $bold(R)$ vale en reposo. Con movimiento el acelerómetro también mide la aceleración lineal y el error es mayor, por lo que el valor final se ajustó en funcionamiento con el sintonizador de $bold(Q)$ y $bold(R)$.

// Giróscopo (para Q, si se quiere mencionar): Allan da 0.012–0.014 °/s/√Hz,
// unas 2 veces la hoja de datos; ≈5e-11 rad² por muestra, despreciable frente
// a q_η = 2e-8. 118 s no alcanzan para ver la inestabilidad del sesgo.

// Las medias no son cero: la mesa no estaba nivelada o la placa está algo
// inclinada en el montaje. El registro se tomó antes de corregir C_BS; los
// valores de la tabla ya están recalculados con el montaje actual desde
// imu_raw.csv (al intercambiar x e y, r_φ y r_θ también se intercambian).
// TODO: si al sintonizar se cambia R, actualizar el último párrafo con el valor final.

// TODO magnetómetro (sección 8 del enunciado): va en otra parte.
