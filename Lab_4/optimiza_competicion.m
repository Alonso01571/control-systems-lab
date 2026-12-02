function [mejor, IAE, info] = optimiza_competicion(opc)
% OPTIMIZA_COMPETICION  Busca los parámetros de control que minimizan el IAE
% total de la competición por simulación (apartado 10 de la práctica 4).
%
%   [mejor, IAE] = optimiza_competicion()          % todo por defecto
%   [mejor, IAE] = optimiza_competicion(opc)       % con opciones
%
% SALIDAS
%   mejor : struct con los controles óptimos (K_vel, Ti_vel, b_vel, Kint,
%           Kext, Ti, Td, b, N ...) listos para copiar al Ini / EnsayoRobot.
%   IAE   : [IAE_V IAE_d IAE_c IAE_total] (x1e4, redondeados) calculado con
%           la función OFICIAL Calculo_IAE_competicion_simu.
%   info  : historial de la búsqueda (para el informe).
%
% OPCIONES (struct opc, todos los campos son opcionales)
%   .simulador   'propio'   -> simula_competicion_propia.m (MATLAB puro, rápido)
%                'simulink' -> el .slx oficial de la competición
%   .modelo_slx  nombre del .slx oficial   (def. 'simula_competicion_2026')
%   .ini         script de inicialización  (def. 'Ini_simulador_competicion_2026')
%                (se ejecuta UNA vez para cargar el modelo de la planta)
%   .nombres     struct para "traducir" nombres si el .slx usa otros,
%                p.ej. opc.nombres.K_vel = 'K';  opc.nombres.Kext = 'Kexterno';
%   .variables   cell con los parámetros a optimizar
%                (def. {'K_vel','Ti_vel','b_vel','Kint','Kext','Ti','b','Td'})
%   .inicial     struct con el punto de partida (def. los de tu Ini_simulador2026)
%   .fijos       struct con parámetros que NO se tocan (p.ej. N_vel, N)
%   .limites     struct con [min max] de cada parámetro
%   .Ti_max      cota de Ti del lazo externo (def. inf; usa 5 para el ensayo, apdo. 11)
%   .n_muestras  nº de puntos aleatorios en la exploración global (def. 300)
%   .n_arranques nº de fminsearch locales desde los mejores puntos (def. 3)
%   .max_iter    iteraciones máximas de cada fminsearch (def. 400)
%   .modelo      struct con el modelo de la planta (solo simulador 'propio')
%   .escenario   struct con el escenario (solo simulador 'propio')
%   .dibujar     true -> figura final del IAE con la función oficial (def. true)
%   .semilla     semilla aleatoria para resultados repetibles (def. 1)
%
% ESTRATEGIA (3 etapas)
%   1) Lazo de velocidad: minimiza IAE_V con K_vel, Ti_vel, b_vel.
%   2) Lazo de distancia: minimiza IAE_d + IAE_c con Kint, Kext, Ti, b, Td.
%   3) Pulido conjunto de todos los parámetros con el IAE total.
%   En cada etapa: muestreo aleatorio en todo el rango + fminsearch desde los
%   mejores puntos (con límites mediante cambio de variable).
%
% Fichero nuevo: no modifica ningún script existente.

if nargin < 1, opc = struct; end
opc = rellena(opc, struct( ...
    'simulador','propio', 'modelo_slx','simula_competicion_2026', ...
    'ini','Ini_simulador_competicion_2026', 'nombres',struct, ...
    'variables',{{'K_vel','Ti_vel','b_vel','Kint','Kext','Ti','b','Td'}}, ...
    'inicial',struct, 'fijos',struct, 'limites',struct, 'Ti_max',inf, ...
    'n_muestras',300, 'n_arranques',3, 'max_iter',400, ...
    'modelo',struct, 'escenario',struct, 'dibujar',true, 'semilla',1));

rng(opc.semilla);

% ---------- Punto de partida, parámetros fijos y límites ----------
x0 = rellena(opc.inicial, struct('K_vel',110,'Ti_vel',0.04,'Td_vel',0,'b_vel',1,'N_vel',3, ...
                                 'Kint',100,'Kext',15,'Ti',10,'Td',0,'b',1,'N',8));
x0 = rellena(opc.fijos, x0);   % los fijos mandan sobre el inicial
f = fieldnames(opc.fijos); for i = 1:numel(f), x0.(f{i}) = opc.fijos.(f{i}); end

lim = rellena(opc.limites, struct( ...
    'K_vel',[10 400], 'Ti_vel',[0.005 1], 'b_vel',[0 1.5], 'Td_vel',[0 0.2], ...
    'Kint',[20 300],  'Kext',[1 60],      'Ti',[0.2 50],   'b',[0 1.5], 'Td',[0 2]));
lim.Ti(2) = min(lim.Ti(2), opc.Ti_max);
if isfinite(x0.Ti), x0.Ti = min(x0.Ti, lim.Ti(2)); else, x0.Ti = lim.Ti(2); end

vars = opc.variables(:)';
vars = vars(~ismember(vars, fieldnames(opc.fijos)));
escala_log = {'K_vel','Ti_vel','Kint','Kext','Ti'};   % se buscan en escala logarítmica

% ---------- Preparar el simulador ----------
switch lower(opc.simulador)
    case 'propio'
        simular = @(c) sim_propio(c, opc.modelo, opc.escenario);
    case 'simulink'
        if ~isempty(opc.ini)
            fprintf('Ejecutando %s para cargar el modelo de la planta...\n', opc.ini);
            evalin('base', opc.ini);
        end
        load_system(opc.modelo_slx);
        simular = @(c) sim_simulink(c, opc.modelo_slx, opc.nombres);
    otherwise
        error('opc.simulador debe ser ''propio'' o ''simulink''.');
end

info.historial = [];   % [n_eval IAE_total] de cada mejora
n_eval = 0; mejor_coste = inf;

    function J = coste(c, que)
        % que = 'V' (velocidad), 'dc' (distancia + curvas) o 'total'
        n_eval = n_eval + 1;
        try
            [rv, v, rd, d] = simular(c);
            p = iae_silencioso(rv, v, rd, d);       % [V d c total] sin redondear
            if any(~isfinite(p)), J = 1e9; return; end
        catch
            J = 1e9; return;
        end
        switch que
            case 'V',  J = p(1);
            case 'dc', J = p(2) + p(3);
            otherwise, J = p(4);
        end
        if strcmp(que,'total') && J < mejor_coste
            mejor_coste = J; info.historial(end+1,:) = [n_eval J];
        end
    end

% ---------- Etapas ----------
etapas = { {'K_vel','Ti_vel','b_vel','Td_vel'}, 'V',     'Etapa 1: lazo de velocidad (IAE_V)'; ...
           {'Kint','Kext','Ti','b','Td'},       'dc',    'Etapa 2: lazo de distancia (IAE_d + IAE_c)'; ...
           vars,                                'total', 'Etapa 3: pulido conjunto (IAE total)'};
actual = x0;
t_ini = tic;
for e = 1:size(etapas,1)
    v_et = intersect(etapas{e,1}, vars, 'stable');
    if isempty(v_et), continue; end
    fprintf('\n%s  ->  %s\n', etapas{e,3}, strjoin(v_et, ', '));
    n_m = opc.n_muestras; if e == 3, n_m = 0; end        % en el pulido no se explora
    actual = optimiza_etapa(actual, v_et, etapas{e,2}, n_m);
    p = iae_silencioso_c(actual);
    fprintf('   IAE (x1e4): V=%.0f  d=%.0f  c=%.0f  total=%.0f   [%d simulaciones, %.0f s]\n', ...
            p, n_eval, toc(t_ini));
end

mejor = actual;
info.n_eval = n_eval; info.tiempo = toc(t_ini); info.opciones = opc;

% ---------- Resultado con la función OFICIAL ----------
[rv, v, rd, d] = simular(mejor);
if opc.dibujar
    IAE = Calculo_IAE_competicion_simu(rv, v, rd, d);
else
    IAE = round(iae_silencioso(rv, v, rd, d));
end
info.senales = struct('Ref_Vel_S',rv,'Vel_S',v,'ref_dn_S',rd,'distancia_S',d);

fprintf('\n================ MEJORES PARÁMETROS ================\n');
fprintf('Velocidad : K_vel = %.4g   Ti_vel = %.4g   b_vel = %.3g   Td_vel = %.3g\n', ...
        mejor.K_vel, mejor.Ti_vel, mejor.b_vel, mejor.Td_vel);
fprintf('Interno   : Kint  = %.4g\n', mejor.Kint);
fprintf('Externo   : Kext  = %.4g   Ti = %.4g   b = %.3g   Td = %.3g   N = %g\n', ...
        mejor.Kext, mejor.Ti, mejor.b, mejor.Td, mejor.N);
fprintf('IAE (x1e4): V = %d   d = %d   c = %d   TOTAL = %d\n', IAE);
fprintf('====================================================\n');
fprintf('\nPara pegar en el Ini de simulación:\n');
fprintf('K_vel=%.4g; Ti_vel=%.4g;\nKint=%.4g;\nKext=%.4g; Ti=%.4g; Td=%.4g; b=%.4g; N=%g;\n', ...
        mejor.K_vel, mejor.Ti_vel, mejor.Kint, mejor.Kext, mejor.Ti, mejor.Td, mejor.b, mejor.N);
fprintf('(b_vel = %.4g y Td_vel = %.4g: solo si tu simulador de velocidad los admite)\n', ...
        mejor.b_vel, mejor.Td_vel);

% Deja las señales y los parámetros óptimos en el workspace base
assignin('base', 'Ref_Vel_S', rv);  assignin('base', 'Vel_S', v);
assignin('base', 'ref_dn_S', rd);   assignin('base', 'distancia_S', d);
assignin('base', 'mejor', mejor);

% ===================================================================
    function p = iae_silencioso_c(c)
        [a1, a2, a3, a4] = simular(c);
        p = iae_silencioso(a1, a2, a3, a4);
    end

    function best = optimiza_etapa(c0, v_et, que, n_m)
        nv = numel(v_et);
        lo = zeros(1,nv); hi = zeros(1,nv); eslog = false(1,nv);
        for j = 1:nv
            lo(j) = lim.(v_et{j})(1); hi(j) = lim.(v_et{j})(2);
            eslog(j) = ismember(v_et{j}, escala_log);
        end
        a = lo; bb = hi; a(eslog) = log(lo(eslog)); bb(eslog) = log(hi(eslog));
        % u en [0,1] <-> parámetro
        de_u = @(u) aplica(c0, v_et, eslog, a + (bb - a).*min(max(u,0),1));
        a_u  = @(c) (lee(c, v_et, eslog) - a)./(bb - a);

        % 1) exploración aleatoria
        U = [min(max(a_u(c0),0),1); rand(n_m, nv)];
        J = inf(size(U,1),1);
        for i = 1:size(U,1), J(i) = coste(de_u(U(i,:)), que); end
        [~, ord] = sort(J);
        % 2) fminsearch con límites: u = (sin(z)+1)/2
        best = de_u(U(ord(1),:)); Jb = J(ord(1));
        ops = optimset('Display','off','MaxIter',opc.max_iter,'MaxFunEvals',2*opc.max_iter, ...
                       'TolX',1e-4,'TolFun',1e-3);
        for r = 1:min(opc.n_arranques, numel(ord))
            z0 = asin(2*U(ord(r),:) - 1);
            fz = @(z) coste(de_u((sin(z)+1)/2), que);
            [z, Jz] = fminsearch(fz, z0, ops);
            if Jz < Jb, Jb = Jz; best = de_u((sin(z)+1)/2); end
        end
    end
end

% =====================================================================
function c = aplica(c, v_et, eslog, val)
for j = 1:numel(v_et)
    if eslog(j), c.(v_et{j}) = exp(val(j)); else, c.(v_et{j}) = val(j); end
end
end

function val = lee(c, v_et, eslog)
val = zeros(1,numel(v_et));
for j = 1:numel(v_et)
    val(j) = c.(v_et{j}); if eslog(j), val(j) = log(val(j)); end
end
end

function [rv, v, rd, d] = sim_propio(c, m, esc)
[rv, v, rd, d] = simula_competicion_propia(c, m, esc);
end

function [rv, v, rd, d] = sim_simulink(c, modelo, nombres)
% Pasa los controles al workspace base (con los nombres que use el .slx),
% simula y recoge las señales de los scopes.
f = fieldnames(c);
for i = 1:numel(f)
    nom = f{i}; if isfield(nombres, nom), nom = nombres.(nom); end
    assignin('base', nom, c.(f{i}));
end
so = sim(modelo, 'ReturnWorkspaceOutputs', 'on');
rv = senal(so, 'Ref_Vel_S'); v = senal(so, 'Vel_S');
rd = senal(so, 'ref_dn_S');  d = senal(so, 'distancia_S');
end

function x = senal(so, nombre)
% Admite Array [t y], Structure With Time y timeseries; busca en la salida
% de sim y, si no está, en el workspace base.
x = [];
try, x = so.get(nombre); catch, end
if isempty(x), x = evalin('base', nombre); end
if isa(x, 'timeseries'), x = [x.Time x.Data(:)];
elseif isstruct(x), x = [x.time x.signals.values(:,1)];
end
end

function p = iae_silencioso(Ref_Vel, Vel, ref_dn, distancia)
% MISMO cálculo que Calculo_IAE_competicion_simu.m pero sin figuras ni
% redondeo (para que el optimizador vea mejoras pequeñas).
t = Ref_Vel(:,1);
dtv = [0; diff(t)];
% Velocidad
aux1 = find((t > 5) & (Ref_Vel(:,2) < (0.12 - 0.01)));
i0 = aux1(1); i1 = find(Vel(:,1) > t(i0) + 4, 1);
ii = i0:i1;
IV = sum(abs(Ref_Vel(ii,2) - Vel(ii,2)).*dtv(ii));
% Distancia
td = ref_dn(:,1); dtd = [0; diff(td)];
aux2 = find((td > 3) & (ref_dn(:,2) > 0.21));
i0 = aux2(1); i1 = find(td > td(i0) + 8, 1);
ii = i0:i1;
Id = sum(abs(ref_dn(ii,2) - distancia(ii,2)).*dtd(ii));
% Curvas
ii = [find(td > 14, 1):find(td > 28, 1), find(td > 38, 1):find(td > 52, 1)];
Ic = sum(abs(ref_dn(ii,2) - distancia(ii,2)).*dtd(ii));
p = [IV Id Ic 0]*1e4; p(4) = sum(p(1:3));
end

function s = rellena(s, def)
f = fieldnames(def);
for i = 1:numel(f)
    if ~isfield(s, f{i}) || isempty(s.(f{i})), s.(f{i}) = def.(f{i}); end
end
end
