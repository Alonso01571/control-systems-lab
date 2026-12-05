% Práctica 4 de Sistemas de Control
% Mensajes propios de WhatsApp («Los noggers») del 25/11/2026, hora de Madrid.
% Transcripción de los mensajes técnicos para preparar el informe.

%% 16:29
% 7.4 Comparación ensayo–simulación (Kint = 100, Kext = 15, Vo = 0.1 m/s)
%
% Respuesta a referencia. En general la simulación reproduce bien el ensayo: los tiempos de subida
% (≈1 s) coinciden y la forma del ángulo y del mando ud es muy parecida.
%
% Escalón de subida (t=10 s): la simulación da un sobrepaso del ~7–8 %. El ensayo da algo más, ~15 %
% (pico ≈0.223 m).
% Escalón de bajada (t=40 s): la diferencia es mayor. En la simulación la distancia apenas baja de
% 0.20 m (≈0.1985), mientras que en el ensayo llega a ≈0.1935 m, un sobrepaso de ~30 %.
% Inicio del escalón de subida: la distancia medida cae un instante hacia 0.195 m antes de subir. El
% modelo no recoge este efecto, que se debe a que el sensor gira con el robot al empezar a
% orientarse.
% Mando ud: en el escalón el pico es ≈30 % en los dos casos. En el ensayo, después del pico ud
% oscila algo más (≈−22 % frente a −14 % simulado).
%
% Todo esto apunta a que el sistema real tiene algo más de retardo o dinámica no modelada que P1(s),
% y por eso es menos amortiguado de lo previsto. La medida de distancia, además, tiene ruido y
% cuantización de ±1–2 mm.
%
% a) Perturbación d1. En los tramos rectos ya estabilizados (0–10 s, 30–40 s y 62–70 s), ud se
% mantiene en torno a 0 %. Por tanto, la asimetría de los motores es inapreciable en este robot y es
% correcto simular con d1 = 0. El valor de ud ≠ 0 en t≈0 se debe solo al transitorio inicial por
% cómo se colocó el robot.
%
% b) Saturación de la referencia de ángulo (±45°). No actúa. La referencia de ángulo llega como
% mucho a ≈20–22° en los escalones y a ≈7° en la curva, lejos de ±45°.
%
% c) Limitación de uc + ud (±100 %). Tampoco actúa. La ud simulada y la ud simulada sin límite
% coinciden en todo momento, y el valor máximo de |ud| es ≈30 %. Como a 0.1 m/s uc es moderado,
% queda margen de sobra.
%
% Respuesta a la curva (t≈20–30 s).
%
% Simulación: la curva hace que la distancia caiga a ≈0.2115 m, un error permanente de ≈8.5 mm
% mientras dura. El ángulo vuelve a 0 en régimen permanente y se mantiene una referencia de ángulo
% de ≈7° y un ud de ≈12 %. Es lo que se espera de un control P frente a la perturbación en rampa d2:
% hace falta un error de distancia constante para generar el ud necesario para girar.
% Ensayo: el ud necesario es el mismo (≈12–17 %), pero la distancia apenas se separa de la
% referencia (error de ≈2–3 mm). El ángulo medido no vuelve a 0, sino que se queda en ≈−7°.
%
% La explicación es que en la curva los sensores miden el ángulo respecto a una pared curva, no
% recta, y eso introduce un sesgo. Ese ángulo medido de −7° es el que genera, a través del lazo
% interno, el giro necesario, así que la distancia no tiene que separarse tanto. Por eso el efecto
% real de la curva sobre la distancia es mucho menor que el simulado.
%
% En la segunda curva (t≈50–62 s) se ve el mismo comportamiento: ud de ≈10–18 %, ángulo medido de
% ≈−6° y distancia apenas por debajo de 0.20 m.
%
% Conclusión. El diseño cumple Mp < 20 % en el escalón de subida, pero en el de bajada el sobrepaso
% real (~30 %) supera lo previsto. Ningún límite (±45° y ±100 %) llega a actuar. El control P deja
% un error de distancia en las curvas que justifica añadir acción integral en el apartado 8.

%% 16:45
% La parte integral va acumulando el error mientras existe. Su fuerza real es Kext/Ti: si bajas Ti
% sin tocar Kext, el integrador empuja cada vez más fuerte.
%
% El problema es que el robot no responde al instante. Hay un retardo D ≈ 0.17 s, más la dinámica
% del lazo interno de ángulo y la integración de P2 (ángulo → distancia). Cuando la distancia por
% fin llega a la referencia, el integrador ya ha acumulado de más, así que el robot se pasa.
% Entonces el integrador tiene que "descargar" en sentido contrario, se vuelve a pasar, y así se
% produce la oscilación.

%% 16:46
% hasta ahora era ti = 15 ahora pruebo con ti =12

%% 17:06
% Ensayo con PI en el lazo externo (Kext = 12, Ti = 3, b = 0.5). Frente al control P, la respuesta a
% referencia mejora claramente: desaparece el sobrepaso en ambos escalones (con P era ~15 % en la
% subida y ~30 % en la bajada), a cambio de una subida algo más lenta (~2.5 s), porque la
% ponderación b = 0.5 reduce la acción proporcional sobre la referencia (pico de referencia de
% ángulo ≈10° frente a ≈20°, ud ≈15 % frente a ≈30 %). En las curvas, la acción integral elimina el
% error de distancia en unos 3–5 s (error máximo ≈5 mm a la entrada), sin rebote apreciable a la
% salida. En los tramos rectos ud ≈ −1/−2 %, lo que indica una ligera perturbación d1, compensada
% por la acción integral. No actúan ni la saturación de ±45° de la referencia de ángulo ni la
% limitación de uc + ud a ±100 %.

%% 17:14
% Con Vo = 0.15 m/s el sistema se descontrola en la curva. La respuesta a referencia sigue siendo
% estable, pero al aumentar la velocidad uc es mayor y el margen disponible para ud (limitación uc +
% ud ≤ 100 %) no basta para seguir la curva. La distancia a la pared cae hasta ≈6 cm, la referencia
% de ángulo satura a 45° y el integrador acumula error (windup). A la salida de la curva esto
% provoca un gran sobrepaso (≈0.43 m) y valores de ud de −70 %. El descontrol no se debe a la
% pérdida de estabilidad lineal, sino a las saturaciones combinadas con la acción integral.

%% 17:15
% 9.1 Efecto de la velocidad de avance (simulación con Kext = 12, Ti = 3, b = 0.5)
%
% Al aumentar la velocidad aumenta la ganancia de la planta externa P2(s) = Vo/s, y por tanto la del
% lazo externo, sin haber cambiado el control. Se han simulado Vo = 0.10, 0.13 y 0.15 m/s.
%
% a) Respuesta a referencia. Con más velocidad la respuesta al escalón de distancia es más rápida al
% principio. A 0.13 m/s la distancia llega a ≈0.217 m en ≈1.7 s, frente a ≈2.5 s a 0.10 m/s, pero
% luego tiene una cola lenta hasta la referencia. Gracias a b = 0.5 no aparece sobrepaso apreciable
% en ninguno de los casos, y la respuesta sigue bien amortiguada incluso a 0.15 m/s. En la bajada a
% 0.13 m/s aparece un tramo intermedio, porque el rebote de la curva todavía no se ha corregido
% cuando cambia la referencia.
%
% b) Respuesta a perturbación (curva). Es lo que más empeora. A más velocidad el robot recorre la
% curva más deprisa (d2 ∝ Vo) y la curva dura menos:
%
% 0.10 m/s: error a la entrada ≈9.5 mm, corregido antes de salir de la curva, y rebote de ≈9 mm a la
% salida.
% 0.13 m/s: error ≈13.7 mm, al integrador no le da tiempo a anularlo del todo (≈1 mm al salir), y
% rebote de ≈13 mm.
% 0.15 m/s: el sistema se descontrola. La distancia cae hasta ≈6 cm (el robot casi choca con la
% pared), y al salir de la curva se dispara hasta ≈0.43 m, con ud de hasta −70 %.
%
% c) Saturación de la referencia de ángulo a ±45°. A 0.10 y 0.13 m/s no actúa: la referencia de
% ángulo llega como mucho a ≈9° y ≈12°. A 0.15 m/s sí actúa, como consecuencia del límite de ud: el
% error de distancia crece sin parar, la referencia de ángulo sin saturar llega a ≈240° y la real se
% queda en 45°.
%
% d) Limitación de uc + ud a ±100 %. A 0.10 y 0.13 m/s no actúa: ud llega como mucho a ≈17 % y ≈25
% %, y coincide con ud sin límite. A 0.15 m/s es la causa del descontrol. Con más velocidad uc es
% mucho mayor (≈80 %) y a ud solo le queda margen hasta ≈18 %, cuando para seguir la curva el
% control pide hasta ≈95 %. El robot no puede girar lo suficiente, el ángulo se queda en ≈−10° y la
% distancia cae casi en línea recta. Mientras tanto el integrador sigue acumulando error (windup), y
% al terminar la curva esa acción acumulada provoca el gran sobrepaso.
%
% Conclusión. El descontrol no se debe a que el lazo lineal se vuelva inestable (la respuesta a
% referencia sigue bien amortiguada a 0.15 m/s), sino a las saturaciones: el límite de uc + ud
% impide girar en la curva, y eso, unido a la saturación de ±45° y al windup del integrador, lleva a
% perder el control. El límite práctico está entre 0.13 y 0.15 m/s.

%% 17:23
% Ensayo a 0.13 m/s con el mismo control (Kext = 12, Ti = 3, b = 0.5). La respuesta a referencia
% apenas cambia respecto a 0.1 m/s: ambos escalones se alcanzan en ≈2.5 s sin sobrepaso. La
% respuesta a la curva empeora: el error de distancia a la entrada se duplica (≈10 mm frente a ≈5
% mm), la distancia oscila durante la curva en lugar de estabilizarse, y ud llega a ≈25 % frente a
% ≈17 %. Esto concuerda con la simulación: al aumentar la velocidad crece la ganancia de P2 = Vo/s y
% la perturbación de la curva es más rápida, de modo que el lazo pierde amortiguamiento. No actúa la
% saturación de ±45°, y uc + ud se mantiene por debajo del 100 %, aunque con menos margen. El
% transitorio inicial (ref. ángulo ≈−38°, ud ≈−65 %) se debe a la colocación del robot.

%% 17:29
% Ensayo a 0.15 m/s con el mismo control (Kext = 12, Ti = 3, b = 0.5). La respuesta a referencia
% sigue siendo buena, pero en las curvas el sistema queda al borde del descontrol: la distancia
% oscila con amplitudes de ±20–25 mm y un periodo de ≈4 s, muy poco amortiguada, con un sobrepaso de
% +25 mm a la salida de la primera curva. ud alcanza repetidamente un máximo de ≈44 %, lo que indica
% que actúa la limitación uc + ud ≤ 100 % (uc ≈ 56 %). Al no poder girar lo suficiente, el error se
% acumula en el integrador (windup) y se producen grandes oscilaciones. La saturación de la
% referencia de ángulo no actúa (máx. ≈22°). El comportamiento es menos grave que el simulado, que
% predecía la pérdida total del control, pero confirma la tendencia: aumentar la velocidad sin
% rediseñar el control reduce el amortiguamiento y hace que actúen las limitaciones.

%% 17:35
% Ensayo adicional a 0.20 m/s. Para comprobar el límite del sistema se realizó un ensayo a 0.20 m/s
% con el mismo control (Kint = 100, Kext = 12, Ti = 3, b = 0.5). El robot no fue capaz de seguir la
% pared: avanzó en línea recta en diagonal, alejándose de ella desde el inicio del ensayo.
%
% La simulación reproduce este comportamiento y permite explicarlo. A 0.20 m/s el control de
% velocidad necesita un mando de avance uc superior al 100 % (≈109 %). Como la suma uc + ud está
% limitada al 100 %, no queda margen para el mando diferencial ud, que en simulación permanece fijo
% en ≈−9 % durante todo el ensayo, independientemente de lo que pida el control de distancia. Sin
% mando diferencial el robot no puede girar, el lazo de seguimiento de pared queda abierto y la
% distancia diverge. La referencia de ángulo satura a ±45° y el integrador acumula error sin límite
% (windup).
%
% Este caso es distinto del observado a 0.15 m/s. Allí el robot sí podía girar, pero con un margen
% insuficiente para la curva (ud limitado a ≈18–44 %), y el sistema solo se descontrolaba en las
% curvas. A 0.20 m/s la limitación actúa desde el principio, incluso en los tramos rectos, y el
% robot pierde por completo la capacidad de corregir su dirección.

%% Figuras descargadas y sus pies originales
% Ruta relativa a la raíz del repositorio.
% fotos_laboratorio/WhatsApp Image 2026-11-25 at 16.27.57.jpeg
% fotos_laboratorio/WhatsApp Image 2026-11-25 at 16.38.41.jpeg
%   ti = 10
% fotos_laboratorio/WhatsApp Image 2026-11-25 at 16.39.24.jpeg
%   ti = 8
% fotos_laboratorio/WhatsApp Image 2026-11-25 at 16.39.59.jpeg
%   ti = 5
% fotos_laboratorio/WhatsApp Image 2026-11-25 at 16.40.24.jpeg
%   ti = 3
% fotos_laboratorio/WhatsApp Image 2026-11-25 at 16.40.55.jpeg
%   ti = 1
% fotos_laboratorio/WhatsApp Image 2026-11-25 at 16.47.02.jpeg
%   ti = 1, K_exterior = 12
% fotos_laboratorio/WhatsApp Image 2026-11-25 at 16.47.58.jpeg
%   ti = 3 k_exterior = 12
% fotos_laboratorio/WhatsApp Image 2026-11-25 at 17.03.36.jpeg
%   test real con los datos ti = 3, k_excterior = 12, b = 0.5
% fotos_laboratorio/WhatsApp Image 2026-11-25 at 17.03.44.jpeg
% fotos_laboratorio/WhatsApp Image 2026-11-25 at 17.10.11.jpeg
%   ref_vo = 0.1
% fotos_laboratorio/WhatsApp Image 2026-11-25 at 17.12.44.jpeg
%   ref_vo = 0.13
% fotos_laboratorio/WhatsApp Image 2026-11-25 at 17.13.44.jpeg
%   ref_vo = 0.15
% fotos_laboratorio/WhatsApp Image 2026-11-25 at 17.14.12.jpeg
%   ref_vo = 0.14
% fotos_laboratorio/WhatsApp Image 2026-11-25 at 17.22.31.jpeg
%   velocidad 0.13 m/s
% fotos_laboratorio/WhatsApp Image 2026-11-25 at 17.22.39.jpeg
% fotos_laboratorio/WhatsApp Image 2026-11-25 at 17.26.02.jpeg
%   velocidad 0.15
% fotos_laboratorio/WhatsApp Image 2026-11-25 at 17.26.10.jpeg
