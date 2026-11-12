%% Barrido de K y Ti para minimizar el IAE modificado del punto 8
% Ejecutar desde esta carpeta de MATLAB. Ajustar los rangos si se desea.
clear; clc;
close all;

% Valores a probar (K en unidades del modelo; Ti en segundos)
K_valores  = 20:5:200;
Ti_valores = [0.01 0.02 0.03 0.05 0.08 0.1 0.15 0.2 0.3 0.5 1 inf];

modelo = 'SimulaVelocidad_alumnos';

assert(isfile([modelo '.slx']), 'No se encuentra %s.slx en la carpeta actual.', modelo);
load_system(modelo);
inicializacion;  % Km, Tm y D del modelo del motor

mejor_IAE = inf;
mejor_K = NaN;
mejor_Ti = NaN;
resultados = nan(numel(K_valores), numel(Ti_valores));

for iK = 1:numel(K_valores)
    for iTi = 1:numel(Ti_valores)
        K = K_valores(iK);
        Ti = Ti_valores(iTi);

        % Parámetros restantes requeridos por el controlador del modelo
        Td = 0; b = 1; N = 3; DS = 0;
        try
            sim(modelo);
            % Señales simuladas que exporta este modelo.
            % Punto 8: integra solo [10,11.5] s y [15,16.5] s.
            IAE = iae_punto8(Ref_Vel_S, Vel_S);
            resultados(iK,iTi) = IAE;
            if IAE < mejor_IAE
                mejor_IAE = IAE;
                mejor_K = K;
                mejor_Ti = Ti;
            end
            fprintf('K=%g, Ti=%g -> IAE = %.8f\n', K, Ti, IAE);
        catch ME
            warning('Falló K=%g, Ti=%g:\n%s', K, Ti, getReport(ME, 'basic'));
        end
    end
end

if isfinite(mejor_IAE)
    fprintf('\nMejor resultado: K=%g, Ti=%g s, IAE=%.8f\n', ...
        mejor_K, mejor_Ti, mejor_IAE);
    save('resultados_optimizacion_IAE.mat', 'K_valores', 'Ti_valores', ...
        'resultados', 'mejor_K', 'mejor_Ti', 'mejor_IAE');
else
    error('No se obtuvo ningún resultado. Revisa el primer aviso con la causa del fallo.');
end

function iae = iae_punto8(Ref_Vel, Vel)
    % Interpola la referencia sobre los tiempos medidos/simulados y aplica
    % trapz en los dos intervalos indicados en el enunciado.
    t = Vel(:,1);
    y = Vel(:,2);
    r = interp1(Ref_Vel(:,1), Ref_Vel(:,2), t, 'linear', 'extrap');
    ventanas = [10 11.5; 15 16.5];
    iae = 0;
    for j = 1:size(ventanas,1)
        idx = t >= ventanas(j,1) & t <= ventanas(j,2);
        if nnz(idx) < 2
            error('La señal no contiene suficientes muestras en %.1f–%.1f s.', ...
                ventanas(j,1), ventanas(j,2));
        end
        iae = iae + trapz(t(idx), abs(r(idx) - y(idx)));
    end
end
