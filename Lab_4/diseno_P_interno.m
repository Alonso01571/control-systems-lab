%% Apartado 6 - Diseño del control P del lazo interno (ángulo)
% Versión SIN Control System Toolbox: simula el lazo cerrado paso a paso.
% Planta identificada: P1(s) = K1/s * exp(-D*s)   (ud en %, ángulo en rad)
% Lazo cerrado:  F(s)  = Kint*P1/(1+Kint*P1)  (ref. ángulo -> ángulo)
%                Fu(s) = Kint/(1+Kint*P1)     (ref. ángulo -> mando ud)

%% 1. Planta (modelo identificado)
if exist('theta','var')          % resultado de ajuste_angulo
    K1 = theta(1);
    D  = theta(2);
else
    K1 = 0.02732;                % tu K1
    D  = 0.1684;                 % tu D (s)
end
fprintf('Planta: K1 = %.4g   D = %.4g s\n', K1, D);

%% 2. Control proporcional (prueba y error: cambia Kint)
Kint = 100;

%% 3. Respuesta a escalón del lazo cerrado
A    = 0.4;                      % escalón de referencia en rad (~23 grados)
tfin = 3;
[t, r, y, u] = simula_lazo_interno(K1, D, Kint, A, tfin);
[Mp, ts2] = sobrepaso(t, y, A);
fprintf('Kint = %g  ->  Mp = %.1f %%   t_establec(2%%) = %.2f s   ud max = %.1f %%\n', ...
        Kint, Mp, ts2, max(abs(u)));

figure(40); clf
subplot(2,1,1)
plot(t, r*180/pi, 'r', t, y*180/pi, 'b')
grid; xlabel('Tiempo (s)'); ylabel('Ángulo (grados)')
legend('Referencia de ángulo','Ángulo','Location','southeast')
title(sprintf('Lazo interno con control P: Kint = %g,  Mp = %.1f %%', Kint, Mp))
subplot(2,1,2)
plot(t, u, 'r')
grid; xlabel('Tiempo (s)'); ylabel('ud (%)')
legend('Mando ud')

%% 4. Comparar varios Kint (prueba y error)
Kints = [60 80 90 100 120];
figure(41); clf; hold on
for k = Kints
    [~, ~, yk] = simula_lazo_interno(K1, D, k, A, tfin);
    Mpk = sobrepaso(t, yk, A);
    plot(t, yk*180/pi, 'DisplayName', sprintf('Kint=%g (Mp=%.1f%%)', k, Mpk));
end
plot(t, A*ones(size(t))*180/pi, 'k--', 'DisplayName','Referencia')
grid; legend('show','Location','southeast'); xlabel('Tiempo (s)'); ylabel('Ángulo (grados)')
title('Comparación de Kint')

%% ---------- Funciones locales ----------
function [t, r, y, u] = simula_lazo_interno(K1, D, Kint, A, tfin)
    dt = 1e-3;
    t  = (0:dt:tfin)';
    n  = numel(t);
    nd = round(D/dt);            % retardo en muestras
    r  = A*ones(n,1);
    x  = zeros(n,1);             % salida del integrador (antes del retardo)
    y  = zeros(n,1);             % ángulo (después del retardo)
    u  = zeros(n,1);
    xk = 0;
    for k = 1:n
        if k > nd, y(k) = x(k-nd); end
        u(k) = Kint*(r(k) - y(k));   % control P
        xk   = xk + K1*u(k)*dt;      % integrador K1/s
        x(k) = xk;
    end
end

function [Mp, ts2] = sobrepaso(t, y, A)
    Mp  = max(0, (max(y) - A)/A*100);
    fuera = find(abs(y - A) > 0.02*A);
    if isempty(fuera), ts2 = 0; else, ts2 = t(min(fuera(end)+1, numel(t))); end
end
