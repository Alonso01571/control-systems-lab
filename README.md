# Laboratorio de Sistemas de Control

Prácticas de laboratorio de Sistemas de Control (3.º de Ingeniería Matemática, Comillas ICAI, curso 2026-2027), hechas con MATLAB y Simulink sobre un robot real del laboratorio.

| Carpeta | Práctica |
|---|---|
| [Lab_1](Lab_1) | Introducción a MATLAB (Live Script) |
| [Lab_2](Lab_2) | Modelado y simulación de un circuito RLC en Simulink |
| [Lab_3](Lab_3) | Control de velocidad del robot: identificación del modelo a partir de ensayos, ajuste del controlador y optimización del IAE |
| [Lab_4](Lab_4) | Control de distancia con un lazo interno de ángulo: diseño del controlador, simulación y prueba de competición |
| [informe](informe) | Informe del proyecto y script auxiliar para sus figuras |
| [fotos_laboratorio](fotos_laboratorio) | Fotos de los montajes y ensayos |

La rama `informe-p1-p4` contiene el trabajo del informe de las prácticas 1 a 4.

## Cómo ejecutarlo

Se necesita MATLAB y Simulink (las versiones R2025a o posteriores abren todos los modelos). En cada práctica, ejecuta primero el script de inicialización (`inicializacion.m` en el Lab 3, `Ini_simulador2026.m` en el Lab 4) y después abre el modelo `.slx`. Los ficheros `.mat` contienen los datos de los ensayos con el robot.

## Autores

Alonso Bernabé, Miguel Pajuelo y Miguel Sobral.
