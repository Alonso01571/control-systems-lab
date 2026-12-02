clc
%close all

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%CONTROLES

%% Control Velocidad
K_vel=100;
Ti_vel=0.5;

%% Control del lazo interno

 Kint=40;   

%% Control del lazo externo
Kext=5;
Ti=inf;
Td=0.0;
b=1;
N=8;

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

% NO CAMBIAR NADA DE LO QUE SIGUE

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%


%% Parámetros de velocidad

% Planta velocidad
Km=5e-3;
Tm=10e-2;
D_vel=0.1;

% Km=2e-3;  % Modelo 2024 y 2025
% Tm=5e-2;
% D_vel=0.1;

% Referencia Velocidad
Ref_Vo=0.13;
t_bajada_V=30;    % Instante en el que se produce el escalón de velocidad
t_subida_V=32;
delta_V=-0.03;   % escalón de velocidad

%% Modelo de distancia

% Modelo planta interna P1(s)

K1=30e-2;  
T1=0;       
D=0.1; 

% K1=15e-2;  % Modelo 2025
% T1=0;       
% D=0.07; 

% K1=2.5e-2;  % Modelo 2024, muy parecido al real
% T1=0;       
% D=0.15; 

% Modelo planta externa P2(s)

Vo=0.13;  

% Perturbación d1: asimetría de los motores
d1=0;

% Referencia distancia
d_principal=0.2;
t_subida_d=5;    % Instante en el que se produce el escalón de distancia
t_bajada_d=9;
delta_d=0.02;   % escalón de velocidad

% Curva (perturbación d2)

flag_curva=1    % 0: NO curva / 1: Sí curva

d=0.2;     % consigna de distancia
x1=1.9;    % distancia hasta la curva, empezando en la junta antes de la de bajada
r=0.52;     % radio de la curva
x2=pi*(r-d);    % distancia recorrida en la curva
t_ini_curva=x1/Ref_Vo;   % tiempo hasta llegar a la curva
t_fin_curva=t_ini_curva+x2/Ref_Vo;  % tiempo en el que termina la curva

t_ini_curva2=40;
t_fin_curva2=t_ini_curva2+x2/Ref_Vo;


%% Pintar simulación

ts=0.02;
tfin=60;
sim('simula_competicion_2026')

% Velocidad

Figure_Simu_V = figure(1);
subplot(2,1,1)
plot(Ref_Vel_S(:,1),Ref_Vel_S(:,2),'-r', Vel_S(:,1),Vel_S(:,2), 'b')
    xlabel('Tiempo (s)')
    title('Control en lazo cerrado')
    legend('Ref velocidad', 'Velocidad simulada')
    grid
subplot(2,1,2)
plot(uc_S(:,1),uc_S(:,2),'-r')
    xlabel('Tiempo (s)')
    legend('Uc')
    grid
all_ha = findobj(Figure_Simu_V, 'type', 'axes', 'tag', '' );
linkaxes( all_ha, 'x' );

% Distancia

Figure_Simu_d = figure(2);
subplot(3,1,1)
plot(ref_dn_S(:,1),ref_dn_S(:,2),'b', distancia_S(:,1),distancia_S(:,2), 'r')
    xlabel('Tiempo (s)')
    legend('Ref distancia', 'Distancia simulada')
    grid
subplot(3,1,2)
plot(ref_ang_S_sin_limite(:,1),ref_ang_S_sin_limite(:,2)*180/pi,'k',ref_angulo_S(:,1),ref_angulo_S(:,2),'b', angulo_S(:,1),angulo_S(:,2), 'r')
    xlabel('Tiempo (s)')
    title('Control en lazo cerrado')
    legend('Ref angulo sin saturar', 'Ref angulo', 'Ángulo simulado')
    grid
subplot(3,1,3)
plot(ud_S(:,1),ud_sin_limite(:,2),'k', ud_S(:,1),ud_S(:,2), 'r')
    xlabel('Tiempo (s)')
    legend('Ud simulada sin límite','Ud simulada')
    grid
all_ha = findobj(Figure_Simu_d, 'type', 'axes', 'tag', '' );
linkaxes( all_ha, 'x' );