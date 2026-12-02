function [Ref_Vel_S, Vel_S, ref_dn_S, distancia_S, extra] = simula_competicion_propia(c, m, esc)
% SIMULA_COMPETICION_PROPIA  Simula en MATLAB puro (sin Simulink) una vuelta
% de la competición del apartado 10 con los dos lazos:
%   - Lazo de velocidad (P3):  PID(K_vel,Ti_vel,Td_vel,b_vel,N_vel) + Km/(Tm s+1) e^(-D_vel s)
%   - Lazo de distancia (P4):  igual que simula_distancia2026.slx
%       ref_ang = Kext*( b*r - y + 1/Ti*int(e) - Td*s/(Td/N s+1)*y ), saturada a +-45º
%       ud      = Kint*(ref_ang - ang(t-D)),  limitada a ud <= 100 - uc
%       dang/dt = K1*(ud - d1) - d2(curva)
%       dist    = 0.2 + Vel * int(ang)  retardada D
%
%   [Ref_Vel_S, Vel_S, ref_dn_S, distancia_S] = simula_competicion_propia(c, m, esc)
%   devuelve las señales con el mismo formato [t valor] que el simulador de
%   Simulink, listas para Calculo_IAE_competicion_simu.
%
%   c   : struct con los controles (campos que falten -> valores por defecto)
%         K_vel, Ti_vel, Td_vel, b_vel, N_vel, Kint, Kext, Ti, Td, b, N
%   m   : struct con el modelo (por defecto, los modelos de P3/P4 del informe)
%   esc : struct con el escenario de la competición (referencias, curvas)
%
% Fichero nuevo: no modifica ningún script existente.

if nargin < 1 || isempty(c),   c   = struct; end
if nargin < 2 || isempty(m),   m   = struct; end
if nargin < 3 || isempty(esc), esc = struct; end
c   = rellena(c,   controles_defecto());
m   = rellena(m,   modelo_defecto());
esc = rellena(esc, escenario_defecto());

dt = esc.dt;                       % paso de integración
t  = (0:dt:esc.tfin)';
n  = numel(t);

% ---------- Referencias de la competición ----------
rv = esc.v_alta*ones(n,1);         % velocidad: 0.13 con pulso a 0.10
rv(t >= esc.t_pulso_v & t < esc.t_pulso_v + esc.ancho_pulso_v) = esc.v_baja;
rd = esc.d_baja*ones(n,1);         % distancia: 0.20 con pulso a 0.22
rd(t >= esc.t_pulso_d & t < esc.t_pulso_d + esc.ancho_pulso_d) = esc.d_alta;

% ---------- Perturbación de curva d2 (escalón en la velocidad de giro) ----------
d2 = zeros(n,1);
if isempty(esc.d_curva), esc.d_curva = esc.d_baja; end
x2 = pi*(esc.r_curva - esc.d_curva);          % longitud recorrida en la curva
dur_curva = x2/esc.v_alta;
for tc = esc.t_curvas(:)'
    d2(t >= tc & t < tc + dur_curva) = esc.flag_curva*pi/dur_curva;
end

% ---------- Retardos (en muestras) ----------
nDv  = max(0, round((m.D_vel + m.D_med_vel)/dt));  % retardo planta velocidad + medida
nMed = max(0, round(m.D_med_vel/dt));              % retardo solo de la medida
nD   = max(0, round(m.D/dt));                      % retardo lazo de distancia

% ---------- Parámetros como escalares (más rápido en el bucle) ----------
Kv = c.K_vel; bv = c.b_vel; Tdv = c.Td_vel; Nv = c.N_vel;
Ke = c.Kext;  be = c.b;     Tde = c.Td;     Ne = c.N;   Ki = c.Kint;
Km = m.Km; Tm = m.Tm; K1 = m.K1; d1 = m.d1;
inv_Ti_v = 1/c.Ti_vel; if ~isfinite(c.Ti_vel), inv_Ti_v = 0; end
inv_Ti   = 1/c.Ti;     if ~isfinite(c.Ti),     inv_Ti   = 0; end

% ---------- Estados iniciales (régimen permanente a 0.13 m/s, d = 0.20) ----------
v0   = rv(1);
uc0  = v0/Km;
xv   = v0;                                 % estado del primer orden
Iv   = uc0 - Kv*(bv - 1)*v0;               % integral PI velocidad (u0 = uc0)
Dv   = 0;  yv_prev = v0;                   % filtro derivativo velocidad
ang  = 0;  intVa = 0;
Ie   = rd(1)*(1 - be);                     % c.i. del integrador externo (como el .slx)
De   = 0;  yd_prev = rd(1);
d0   = rd(1);

XV = zeros(n,1); A = zeros(n,1); IV = zeros(n,1);   % historias sin retardo
Vel = zeros(n,1); dist = zeros(n,1); uc = zeros(n,1); ud = zeros(n,1);
angS = zeros(n,1); refA = zeros(n,1);

for k = 1:n
    % ===== Lazo de velocidad =====
    if k > nDv, yv = XV(k-nDv); else, yv = v0; end   % velocidad medida (retardada)
    ev = rv(k) - yv;
    if Tdv > 0      % derivada filtrada sobre la salida: Dv' = (N/Td)(-Dv - Td*y')
        Dv = Dv + dt*(Nv/Tdv)*(-Dv - Tdv*(yv - yv_prev)/dt);
    end
    yv_prev = yv;
    u_c = Kv*(bv*rv(k) - yv) + Iv + Kv*Dv;
    if u_c > 100, u_c = 100; elseif u_c < -100, u_c = -100; end
    Iv  = Iv + dt*Kv*inv_Ti_v*ev;
    xv  = xv + dt*(Km*u_c - xv)/Tm;                  % Km/(Tm s + 1)
    XV(k) = xv;
    kr = k - (nDv - nMed);                           % velocidad real (sin retardo de medida)
    if kr >= 1, v_real = XV(kr); else, v_real = v0; end

    % ===== Lazo de distancia =====
    if k > nD, y = d0 + IV(k-nD); angD = A(k-nD); else, y = d0; angD = 0; end
    e  = rd(k) - y;
    if Tde > 0
        De = De + dt*(Ne/Tde)*(-De - Tde*(y - yd_prev)/dt);
    end
    yd_prev = y;
    ra = Ke*(be*rd(k) - y + Ie + De);
    Ie = Ie + dt*inv_Ti*e;
    if ra > pi/4, ra = pi/4; elseif ra < -pi/4, ra = -pi/4; end   % saturación +-45º
    u_d = Ki*(ra - angD);
    if u_d > 100 - u_c, u_d = 100 - u_c; end         % limitación uc + ud <= 100
    ang   = ang + dt*(K1*(u_d - d1) - d2(k));
    intVa = intVa + dt*v_real*ang;
    A(k) = ang; IV(k) = intVa;

    Vel(k) = yv; dist(k) = y; uc(k) = u_c; ud(k) = u_d; angS(k) = angD; refA(k) = ra;
    if ~(abs(y) < 10 && abs(yv) < 10), Vel(k:end) = NaN; dist(k:end) = NaN; break; end
end

% ---------- Salida muestreada a ts (como los scopes del .slx) ----------
paso = max(1, round(esc.ts/dt));
idx = (1:paso:n)';
ts_ = t(idx);
Ref_Vel_S   = [ts_ rv(idx)];
Vel_S       = [ts_ Vel(idx)];
ref_dn_S    = [ts_ rd(idx)];
distancia_S = [ts_ dist(idx)];
extra = struct('uc_S',[ts_ uc(idx)], 'ud_S',[ts_ ud(idx)], ...
               'angulo_S',[ts_ angS(idx)*180/pi], 'ref_angulo_S',[ts_ refA(idx)*180/pi], ...
               'curva',[ts_ d2(idx)]);
end

% =====================================================================
function c = controles_defecto()
c = struct('K_vel',110,'Ti_vel',0.04,'Td_vel',0,'b_vel',1,'N_vel',3, ...
           'Kint',100,'Kext',15,'Ti',inf,'Td',0,'b',1,'N',8);
end

function m = modelo_defecto()
% Modelos identificados en P3 (velocidad) y P4 (ángulo), los de Ini_simulador2026.m
m = struct('Km',1.8347e-3,'Tm',5.7867e-2,'D_vel',8.9039e-2,'D_med_vel',0.01, ...
           'K1',0.02732,'D',0.1684,'d1',0);
end

function esc = escenario_defecto()
% Referencias de la competición (comentadas en EnsayoRobot.m):
%  velocidad 0.13 con pulso a 0.10 de 2 s (period 200, delay 30, duty 1%)
%  distancia 0.20 con pulso a 0.22 de 4 s (period 400, delay 5,  duty 1%)
% Curvas: empiezan al inicio de las ventanas de IAE_c (14 s y 38 s).
esc = struct('dt',1e-3,'ts',0.02,'tfin',55, ...
             'v_alta',0.13,'v_baja',0.10,'t_pulso_v',30,'ancho_pulso_v',2, ...
             'd_baja',0.20,'d_alta',0.22,'t_pulso_d',5,'ancho_pulso_d',4, ...
             'flag_curva',1,'r_curva',0.52,'d_curva',[],'t_curvas',[14 38]);
end

function s = rellena(s, def)
f = fieldnames(def);
for i = 1:numel(f)
    if ~isfield(s, f{i}) || isempty(s.(f{i})), s.(f{i}) = def.(f{i}); end
end
end
