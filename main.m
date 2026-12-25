%% DA VINCI SINGLE PORT - GRUPPPO 39
clc; clear all; close all

%% Importazione dati Da Vinci e lettino
load('DaVinciSP.mat')
load('lettino.mat')

%% Dati robot
params.name = 'Da Vinci Single Port';

% parametri DH del robot
params.a4 = dati.ai(5);     % [mm]
params.a5 = dati.ai(6);     % [mm]
params.a6 = dati.ai(7);     % [mm]
params.a7 = dati.ai(8);     % [mm]
params.d4 = dati.di(4);     % [mm]
params.d8 = dati.di(8);     % [mm]
params.Ttn = dati.Ttn; 

% posizione lettino rispetto a sistema world
params.Tlw = transE(450,-1000,0,60,0,0); 

% posizione base robot (cart) rispetto a sistema world
params.T0w = transE(-1500,2000,0,0,0,0);
T0w = params.T0w;

%% Cinematica diretta di posizione

% punto robot (iniziale)
q = [1875 0 1000 180 20 0 30 0];

mat = kindirDVSP(q,params); 
 
%% Inizializzazione figura

hf = figure(1);
clf

hf.MenuBar = 'none';
hf.Name = sprintf(params.name);
hf.NumberTitle = 'off';
hf.Color = 'w';
hf.Position = [100 200 1920 1080];  

axis equal
axis tight
view(120,20)
grid on
rotate3d on        

title 'DA VINCI SINGLE PORT'
xlabel 'x[mm]'
ylabel 'y[mm]'
zlabel 'z[mm]'

% range degli assi
xlim(1000*[-3 3])
ylim(1000*[-3 3])
zlim(1000*[0 2.5])

%% Inizializzazione video
video = VideoWriter('videoDaVinciSP', 'MPEG-4'); 
video.FrameRate = 10; 
video.Quality = 100;
video.open;

%% Disegno terne

% lunghezza degli assi
L = 150;

% terna world
disframe(eye(4),L*2,'o','Terna World')

% terna lettino
disframe(params.Tlw,L)

% terna cart (base robot)
disframe(params.T0w,L)

% terne giunti robot
disframe(mat.T1w,L)
disframe(mat.T2w,L)
disframe(mat.T3w,L)
disframe(mat.T4w,L)
disframe(mat.T5w,L)
disframe(mat.T6w,L)
disframe(mat.T7w,L)
disframe(mat.T8w,L)

% terna tool
disframe(mat.Ttw,L)
Ttw = mat.Ttw;

%% Disegno robot

% lettino
Pl0 = lettino.P; 
Plw = params.Tlw*Pl0; 
patch('faces',lettino.faces,'vertices',Plw(1:3,:)','facecolor',[0.5 0.5 0.5],...
    'facealpha',0.6,'edgecolor','none')

% base robot
Pb0 = base.P; 
Pbw = params.T0w*Pb0; 
patch('faces',base.faces,'vertices',Pbw(1:3,:)','facecolor',[1.000 0.569 0.471],...
    'facealpha',0.6, 'edgecolor','none')

% link 1
P11 = link(1).P; 
P1w = mat.T1w*P11; 
patch('faces',link(1).faces,'vertices',P1w(1:3,:)','facecolor',[1.000 0.667 0.314],...
    'facealpha',0.6, 'edgecolor','none')

% link 2
P22 = link(2).P; 
P2w = mat.T2w*P22; 
patch('faces',link(2).faces,'vertices',P2w(1:3,:)','facecolor',[1.000 0.941 0.471],...
    'facealpha',0.6, 'edgecolor','none')

% link 3
P33 = link(3).P; 
P3w = mat.T3w*P33; 
patch('faces',link(3).faces,'vertices',P3w(1:3,:)','facecolor',[0.706 1.000 0.549],...
    'facealpha',0.6, 'edgecolor','none')

% link 4
P44 = link(4).P; 
P4w = mat.T4w*P44; 
patch('faces',link(4).faces,'vertices',P4w(1:3,:)','facecolor',[0.471 1.000 0.784],...
    'facealpha',0.6, 'edgecolor','none')

% link 5
P55 = link(5).P; 
P5w = mat.T5w*P55; 
patch('faces',link(5).faces,'vertices',P5w(1:3,:)','facecolor',[0.471 0.824 1.000],...
    'facealpha',0.6, 'edgecolor','none')

% link 6
P66 = link(6).P; 
P6w = mat.T6w*P66; 
patch('faces',link(6).faces,'vertices',P6w(1:3,:)','facecolor',[0.588 0.667 1.000],...
    'facealpha',0.6, 'edgecolor','none')

% link 7
P77 = link(7).P; 
P7w = mat.T7w*P77; 
patch('faces',link(7).faces,'vertices',P7w(1:3,:)','facecolor',[0.824 0.588 1.000],...
    'facealpha',0.6, 'edgecolor','none')

% link 8
P88 = link(8).P; 
P8w = mat.T8w*P88; 
patch('faces',link(8).faces,'vertices',P8w(1:3,:)','facecolor',[0.941 0.588 1.000],...
    'facealpha',0.6, 'edgecolor','none')

light

%% Pianificazione del moto punto-punto nello spazio operativo (movimento cart)

% definizione punto di lavoro nel sistema di riferimento del lettino
params.Tppl = transE(1300,100,0,180,0,0);

% punto di lavoro nel sistema di riferimento world
params.Tppw = params.Tlw * params.Tppl; % partendo dalla definizione del punto di lavoro nel sistema lettino
Tppw = params.Tppw;

% vettore dei tempi normalizzati
dtau = 0.05; 
tau = 0:dtau:1; 
N = length(tau);

% legge adimensionale normalizzata (polinomio di III grado)
sigma = 3*tau.^2 - 2*tau.^3;
sigmap = 6*tau - 6*tau.^2;
sigmapp = 6 - 12*tau;

% vettore dei tempi
T = 2; % [s], definisce la durata totale del movimento
t = tau*T;
[tau' sigma' sigmap' sigmapp' t']

% calcolo spostamenti dal punto iniziale al punto finale 
dx = params.Tppw(1,4)-params.T0w(1,4); % spostamento totale in x
dy = params.Tppw(2,4)-params.T0w(2,4); % spostamento totale in y
dalpha = atan2d(params.Tppw(2),params.Tppw(1))-atan2d(params.T0w(2),params.T0w(1)); % angolo totale di movimento da compiere

% traiettoria cartesiana utensile definita tramite legge sigma 
x = params.T0w(1,4) + dx*sigma;
y = params.T0w(2,4) + dy*sigma;
alpha = atan2d(params.T0w(2),params.T0w(1)) + dalpha*sigma; 

% calcolo Ttw finale
params_final = params;
params_final.T0w = Tppw;
mat_final = kindirDVSP(q, params_final);
Ttw_final = mat_final.Ttw;

%% Simulazione movimento cart

% traiettoria
Ptri = zeros(4,N); % per il cart
%Ptrj = zeros(4,N); % per il tool

for i = 1:N
        
    % movimento cart
    params.T0w = transE(x(i),y(i),0,alpha(i),0,0);

    % cinematica diretta di posizione
    mat = kindirDVSP(q,params);
    
    % punti di traiettoria
    Ptri(:,i) = params.T0w(:,4);
    %Ptrj(:,i) = mat.Ttw(:,4);

    % disegno
    cla
    hold on
    
    % terna world
    disframe(eye(4),L,'o','Terna World')
    
    % terna del lettino 
    disframe(params.Tlw,L)
    
    % terna base robot iniziale
    disframe(T0w,L,'*','Terna cart iniziale')
    
    % terna base robot finale
    disframe(Tppw,L,'*','Terna cart finale')

    % terna base robot
    disframe(params.T0w,L)
    
    % terne giunti robot
    disframe(mat.T1w,L)
    disframe(mat.T2w,L)
    disframe(mat.T3w,L)
    disframe(mat.T4w,L)
    disframe(mat.T5w,L)
    disframe(mat.T6w,L)
    disframe(mat.T7w,L)
    disframe(mat.T8w,L)

    % terna tool
    disframe(mat.Ttw,L)
    
    % terna tool iniziale
    %disframe(Ttw,L,'*','Terna tool inziale')

    % terna tool finale
    %disframe(Ttw_final,L,'*','Terna tool finale')

    % traiettoria cart e tool
    line(Ptri(1,1:i), Ptri(2,1:i), Ptri(3,1:i), 'color', 'r')
    %line(Ptrj(1,1:i), Ptrj(2,1:i), Ptrj(3,1:i), 'color', 'r')
    
    %% Disegno robot
            
    % lettino
    Pl0 = lettino.P; 
    Plw = params.Tlw*Pl0;
    patch('faces',lettino.faces,'vertices',Plw(1:3,:)','facecolor',[0.5 0.5 0.5],...
        'facealpha',0.6,'edgecolor','none')
    
    % base robot
    Pb0 = base.P; 
    Pbw = params.T0w*Pb0;
    patch('faces',base.faces,'vertices',Pbw(1:3,:)','facecolor',[1.000 0.569 0.471],...
        'facealpha',0.6, 'edgecolor','none')
    
    % link 1
    P11 = link(1).P; 
    P1w = mat.T1w*P11;
    patch('faces',link(1).faces,'vertices',P1w(1:3,:)','facecolor',[1.000 0.667 0.314],...
        'facealpha',0.6, 'edgecolor','none')
    
    % link 2
    P22 = link(2).P; 
    P2w = mat.T2w*P22; 
    patch('faces',link(2).faces,'vertices',P2w(1:3,:)','facecolor',[1.000 0.941 0.471],...
        'facealpha',0.6, 'edgecolor','none')
    
    % link 3
    P33 = link(3).P; 
    P3w = mat.T3w*P33; 
    patch('faces',link(3).faces,'vertices',P3w(1:3,:)','facecolor',[0.706 1.000 0.549],...
        'facealpha',0.6, 'edgecolor','none')
    
    % link 4
    P44 = link(4).P; 
    P4w = mat.T4w*P44; 
    patch('faces',link(4).faces,'vertices',P4w(1:3,:)','facecolor',[0.471 1.000 0.784],...
        'facealpha',0.6, 'edgecolor','none')
    
    % link 5
    P55 = link(5).P; 
    P5w = mat.T5w*P55; 
    patch('faces',link(5).faces,'vertices',P5w(1:3,:)','facecolor',[0.471 0.824 1.000],...
        'facealpha',0.6, 'edgecolor','none')
    
    % link 6
    P66 = link(6).P; 
    P6w = mat.T6w*P66; 
    patch('faces',link(6).faces,'vertices',P6w(1:3,:)','facecolor',[0.588 0.667 1.000],...
        'facealpha',0.6, 'edgecolor','none')
    
    % link 7
    P77 = link(7).P; 
    P7w = mat.T7w*P77; 
    patch('faces',link(7).faces,'vertices',P7w(1:3,:)','facecolor',[0.824 0.588 1.000],...
        'facealpha',0.6, 'edgecolor','none')
    
    % link 8
    P88 = link(8).P; 
    P8w = mat.T8w*P88; 
    patch('faces',link(8).faces,'vertices',P8w(1:3,:)','facecolor',[0.941 0.588 1.000],...
        'facealpha',0.6, 'edgecolor','none')
    
    light
    drawnow 
    % pause(0.1)

    % video
    IM = getframe(hf);
    writeVideo(video,IM.cdata);
  
end

%% Pianificazione del moto punto-punto nello spazio dei giunti della struttura portante (PRP)

% punto robot iniziale
q0PRP = q;

% punto robot finale 
qfPRP = [1810, 20, 1375, q0PRP(4:8)]; % per i primi tre giunti assegniamo la modifica, gli altri 5 giunti rimangono invariati

% spostamento totale
dqPRP = qfPRP - q0PRP;
[q0PRP; qfPRP; dqPRP]

% calcolo nuovi qi(t) per i tre giunti della struttura portante:
Q1 = q0PRP(1) + dqPRP(1)*sigma;
Q2 = q0PRP(2) + dqPRP(2)*sigma;
Q3 = q0PRP(3) + dqPRP(3)*sigma;

QPRP = [Q1' Q2' Q3']; % matrice

% calcolo di velocità e accelerazione struttura PRP
QpPRP = sigmap' * dqPRP(1:3)/T;
QppPRP = sigmapp' * dqPRP(1:3)/(T^2);

% traiettoria
Ptrk = zeros(4,N); % per il tool

%% Simulazione movimento struttura portante

for i = 1:N

    % calcolo punto robot aggiornato
    q = [QPRP(i,:) q0PRP(4:8)];

    % cinematica diretta di posizione
    mat = kindirDVSP(q,params);

    % disegno
    cla
    hold on

    % punti di traiettoria
    Ptrk(:,i) = mat.Ttw(:,4);

    % terna world
    disframe(eye(4),L,'o','Terna World')
    
    % terna del lettino 
    disframe(params.Tlw,L)
    
    % terna base robot
    disframe(params.T0w,L)
    
    % terne giunti robot
    disframe(mat.T1w,L,'*')
    disframe(mat.T2w,L,'*')
    disframe(mat.T3w,L,'*')
    disframe(mat.T4w,L)
    disframe(mat.T5w,L)
    disframe(mat.T6w,L)
    disframe(mat.T7w,L)
    disframe(mat.T8w,L)

    % terna tool
    disframe(mat.Ttw,L)

    % traiettoria tool
    line(Ptrk(1,1:i), Ptrk(2,1:i), Ptrk(3,1:i), 'color', 'r')
    
    %% Disegno robot

    % lettino
    Pl0 = lettino.P;
    Plw = params.Tlw*Pl0; 
    patch('faces',lettino.faces,'vertices',Plw(1:3,:)','facecolor',[0.5 0.5 0.5],...
        'facealpha',0.6,'edgecolor','none')
    
    % base robot
    Pb0 = base.P; 
    Pbw = params.T0w*Pb0; 
    patch('faces',base.faces,'vertices',Pbw(1:3,:)','facecolor',[1.000 0.569 0.471],...
        'facealpha',0.6, 'edgecolor','none')
    
    % link 1
    P11 = link(1).P; 
    P1w = mat.T1w*P11; 
    patch('faces',link(1).faces,'vertices',P1w(1:3,:)','facecolor',[1.000 0.667 0.314],...
        'facealpha',0.6, 'edgecolor','none')
    
    % link 2
    P22 = link(2).P; 
    P2w = mat.T2w*P22; 
    patch('faces',link(2).faces,'vertices',P2w(1:3,:)','facecolor',[1.000 0.941 0.471],...
        'facealpha',0.6, 'edgecolor','none')
    
    % link 3
    P33 = link(3).P; 
    P3w = mat.T3w*P33; 
    patch('faces',link(3).faces,'vertices',P3w(1:3,:)','facecolor',[0.706 1.000 0.549],...
        'facealpha',0.6, 'edgecolor','none')
    
    % link 4
    P44 = link(4).P; 
    P4w = mat.T4w*P44; 
    patch('faces',link(4).faces,'vertices',P4w(1:3,:)','facecolor',[0.471 1.000 0.784],...
        'facealpha',0.6, 'edgecolor','none')
    
    % link 5
    P55 = link(5).P; 
    P5w = mat.T5w*P55; 
    patch('faces',link(5).faces,'vertices',P5w(1:3,:)','facecolor',[0.471 0.824 1.000],...
        'facealpha',0.6, 'edgecolor','none')
    
    % link 6
    P66 = link(6).P; 
    P6w = mat.T6w*P66; 
    patch('faces',link(6).faces,'vertices',P6w(1:3,:)','facecolor',[0.588 0.667 1.000],...
        'facealpha',0.6, 'edgecolor','none')
    
    % link 7
    P77 = link(7).P; 
    P7w = mat.T7w*P77; 
    patch('faces',link(7).faces,'vertices',P7w(1:3,:)','facecolor',[0.824 0.588 1.000],...
        'facealpha',0.6, 'edgecolor','none')
    
    % link 8
    P88 = link(8).P; 
    P8w = mat.T8w*P88; 
    patch('faces',link(8).faces,'vertices',P8w(1:3,:)','facecolor',[0.941 0.588 1.000],...
        'facealpha',0.6, 'edgecolor','none')
    
    light
    drawnow 
    % pause(0.1)
    
    % video
    IM = getframe(hf);
    writeVideo(video,IM.cdata);

end

%% Pianificazione del moto punto-punto nello spazio dei giunti per giunto 4 (rotazione)

% punto robot iniziale
q04 = q;

% punto robot finale
qf4 = [q04(1:3) 70 q04(5:8)]; % assegniamo la modifica solo al giunto 4

% spostamento totale
dq4 = qf4 - q04;
[q04; qf4; dq4]

% calcolo nuovo qi(t) per il giunto 4
Q4 = q04(4) + dq4(4)*sigma;

% calcolo di velocità e accelerazione giunto 4
Qp4 = sigmap' * dq4(4)/T; 
Qpp4 = sigmapp' * dq4(4)/(T^2);

%% Simulazione movimento giunto 4

for i = 1:N

    % calcolo punto robot aggiornato
    q = [q04(1:3) Q4(i) q04(5:8)];

    % cinematica diretta di posizione
    mat = kindirDVSP(q,params);

    % disegno
    cla
    hold on
    
    % terna world
    disframe(eye(4),L,'o','Terna World')
    
    % terna del lettino 
    disframe(params.Tlw,L)
    
    % terna base robot
    disframe(params.T0w,L)
        
    % terne giunti robot
    disframe(mat.T1w,L)
    disframe(mat.T2w,L)
    disframe(mat.T3w,L)
    disframe(mat.T4w,L,'*')
    disframe(mat.T5w,L)
    disframe(mat.T6w,L)
    disframe(mat.T7w,L)
    disframe(mat.T8w,L)

    % terna tool
    disframe(mat.Ttw,L)
    
    %% Disegno robot

    % lettino
    Pl0 = lettino.P; 
    Plw = params.Tlw*Pl0;
    patch('faces',lettino.faces,'vertices',Plw(1:3,:)','facecolor',[0.5 0.5 0.5],...
        'facealpha',0.6,'edgecolor','none')
    
    % base robot
    Pb0 = base.P; 
    Pbw = params.T0w*Pb0; 
    patch('faces',base.faces,'vertices',Pbw(1:3,:)','facecolor',[1.000 0.569 0.471],...
        'facealpha',0.6, 'edgecolor','none')
    
    % link 1
    P11 = link(1).P; 
    P1w = mat.T1w*P11;
    patch('faces',link(1).faces,'vertices',P1w(1:3,:)','facecolor',[1.000 0.667 0.314],...
        'facealpha',0.6, 'edgecolor','none')
    
    % link 2
    P22 = link(2).P; 
    P2w = mat.T2w*P22; 
    patch('faces',link(2).faces,'vertices',P2w(1:3,:)','facecolor',[1.000 0.941 0.471],...
        'facealpha',0.6, 'edgecolor','none')
    
    % link 3
    P33 = link(3).P; 
    P3w = mat.T3w*P33; 
    patch('faces',link(3).faces,'vertices',P3w(1:3,:)','facecolor',[0.706 1.000 0.549],...
        'facealpha',0.6, 'edgecolor','none')
    
    % link 4
    P44 = link(4).P; 
    P4w = mat.T4w*P44; 
    patch('faces',link(4).faces,'vertices',P4w(1:3,:)','facecolor',[0.471 1.000 0.784],...
        'facealpha',0.6, 'edgecolor','none')
    
    % link 5
    P55 = link(5).P; 
    P5w = mat.T5w*P55; 
    patch('faces',link(5).faces,'vertices',P5w(1:3,:)','facecolor',[0.471 0.824 1.000],...
        'facealpha',0.6, 'edgecolor','none')
    
    % link 6
    P66 = link(6).P; 
    P6w = mat.T6w*P66; 
    patch('faces',link(6).faces,'vertices',P6w(1:3,:)','facecolor',[0.588 0.667 1.000],...
        'facealpha',0.6, 'edgecolor','none')
    
    % link 7
    P77 = link(7).P; 
    P7w = mat.T7w*P77; 
    patch('faces',link(7).faces,'vertices',P7w(1:3,:)','facecolor',[0.824 0.588 1.000],...
        'facealpha',0.6, 'edgecolor','none')
    
    % link 8
    P88 = link(8).P; 
    P8w = mat.T8w*P88; 
    patch('faces',link(8).faces,'vertices',P8w(1:3,:)','facecolor',[0.941 0.588 1.000],...
        'facealpha',0.6, 'edgecolor','none')
    
    light
    drawnow 
    % pause(0.1)

    % video
    IM = getframe(hf);
    writeVideo(video,IM.cdata);

end

%% Pianificazione del moto punto-punto nello spazio dei giunti per giunto 5 (rotazione)

% punto robot iniziale
q05 = q; 

% punto robot finale
qf5 = [q05(1:4) 50 q05(6:8)]; % assegniamo la modifica solo al giunto 5

% spostamento totale
dq5 = qf5 - q05;
[q05; qf5; dq5]

% calcolo nuovo qi(t) per il giunto 5
Q5 = q05(5) + dq5(5)*sigma;

% calcolo di velocità e accelerazione giunto 5
Qp5 = sigmap' * dq5(5)/T; 
Qpp5 = sigmapp' * dq5(5)/(T^2);

% calcolo nuovo qi(t) per il giunto 6 in funzione di q(5)
q60 = acosd(params.a4/params.a6) + 180 - q05; % vedere cinematica diretta
q6f = acosd(params.a4/params.a6) + 180 - qf5;
dp6 = q6f - q60;
Q6 = q60(5) + dp6(5)*sigma;

% calcolo di velocità e accelerazione giunto 6
Qp6 = sigmap' * dp6(5)/T; 
Qpp6 = sigmapp' * dp6(5)/(T^2);

% calcolo nuovo qi(t) per il giunto 7 in funzione di q(5)
q70 = q05 - acosd(params.a4/params.a6); 
q7f = qf5 - acosd(params.a4/params.a6);
dp7 = q7f - q70;
Q7 = q70(5) + dp7(5)*sigma;

% Calcolo di velocità e accelerazione giunto 7
Qp7 = sigmap' * dq5(5)/T; 
Qpp7 = sigmapp' * dq5(5)/(T^2);

%% Simulazione movimento giunto 5

for i = 1:N

    % calcolo punto robot aggiornato
    q = [q05(1:4) Q5(i) q05(6:8)];

    % cinematica diretta di posizione
    mat = kindirDVSP(q,params);

    % disegno
    cla
    hold on
    
    % terna world
    disframe(eye(4),L,'o','Terna World')
    
    % terna del lettino 
    disframe(params.Tlw,L)
    
    % terna base robot
    disframe(params.T0w,L)
        
    % terne giunti robot
    disframe(mat.T1w,L)
    disframe(mat.T2w,L)
    disframe(mat.T3w,L)
    disframe(mat.T4w,L)
    disframe(mat.T5w,L,'*')
    disframe(mat.T6w,L)
    disframe(mat.T7w,L)
    disframe(mat.T8w,L)

    % terna tool
    disframe(mat.Ttw,L)
    
    %% Disegno robot

    % lettino
    Pl0 = lettino.P; 
    Plw = params.Tlw*Pl0; 
    patch('faces',lettino.faces,'vertices',Plw(1:3,:)','facecolor',[0.5 0.5 0.5],...
        'facealpha',0.6,'edgecolor','none')
    
    % base robot
    Pb0 = base.P; 
    Pbw = params.T0w*Pb0; 
    patch('faces',base.faces,'vertices',Pbw(1:3,:)','facecolor',[1.000 0.569 0.471],...
        'facealpha',0.6, 'edgecolor','none')
    
    % link 1
    P11 = link(1).P; 
    P1w = mat.T1w*P11; 
    patch('faces',link(1).faces,'vertices',P1w(1:3,:)','facecolor',[1.000 0.667 0.314],...
        'facealpha',0.6, 'edgecolor','none')
    
    % link 2
    P22 = link(2).P; 
    P2w = mat.T2w*P22; 
    patch('faces',link(2).faces,'vertices',P2w(1:3,:)','facecolor',[1.000 0.941 0.471],...
        'facealpha',0.6, 'edgecolor','none')
    
    % link 3
    P33 = link(3).P; 
    P3w = mat.T3w*P33; 
    patch('faces',link(3).faces,'vertices',P3w(1:3,:)','facecolor',[0.706 1.000 0.549],...
        'facealpha',0.6, 'edgecolor','none')
    
    % link 4
    P44 = link(4).P; 
    P4w = mat.T4w*P44; 
    patch('faces',link(4).faces,'vertices',P4w(1:3,:)','facecolor',[0.471 1.000 0.784],...
        'facealpha',0.6, 'edgecolor','none')
    
    % link 5
    P55 = link(5).P; 
    P5w = mat.T5w*P55; 
    patch('faces',link(5).faces,'vertices',P5w(1:3,:)','facecolor',[0.471 0.824 1.000],...
        'facealpha',0.6, 'edgecolor','none')
    
    % link 6
    P66 = link(6).P; 
    P6w = mat.T6w*P66; 
    patch('faces',link(6).faces,'vertices',P6w(1:3,:)','facecolor',[0.588 0.667 1.000],...
        'facealpha',0.6, 'edgecolor','none')
    
    % link 7
    P77 = link(7).P; 
    P7w = mat.T7w*P77; 
    patch('faces',link(7).faces,'vertices',P7w(1:3,:)','facecolor',[0.824 0.588 1.000],...
        'facealpha',0.6, 'edgecolor','none')
    
    % link 8
    P88 = link(8).P; 
    P8w = mat.T8w*P88; 
    patch('faces',link(8).faces,'vertices',P8w(1:3,:)','facecolor',[0.941 0.588 1.000],...
        'facealpha',0.6, 'edgecolor','none')
    
    light
    drawnow 
    % pause(0.1)

    % video
    IM = getframe(hf);
    writeVideo(video,IM.cdata);
    
end

%% Pianificazione del moto punto-punto nello spazio dei giunti per giunto 8

% punto robot iniziale
q08 = q;

% punto robot finale
qf8 = [q08(1:7) 200]; % assegniamo la modifica solo al giunto 8

% spostamento totale
dq8 = qf8 - q08;
[q08; qf8; dq8]

% calcolo nuovo qi(t) per il giunto 8
Q8 = q08(8) + dq8(8)*sigma;

% calcolo di velocità e accelerazione giunto 8
Qp8 = sigmap' * dq8(8)/T; 
Qpp8 = sigmapp' * dq8(8)/(T^2);

%% Simulazione movimento giunto 8

for i = 1:N

    % calcolo punto robot aggiornato
    q = [q08(1:7) Q8(i)];

    % cinematica diretta di posizione
    mat = kindirDVSP(q,params);

    % disegno
    cla
    hold on

    % terna world
    disframe(eye(4),L,'o','Terna World')
    
    % terna del lettino 
    disframe(params.Tlw,L)
    
    % terna base robot
    disframe(params.T0w,L)
    
    % terne giunti robot
    disframe(mat.T1w,L)
    disframe(mat.T2w,L)
    disframe(mat.T3w,L)
    disframe(mat.T4w,L)
    disframe(mat.T5w,L)
    disframe(mat.T6w,L)
    disframe(mat.T7w,L)
    disframe(mat.T8w,L,'*')

    % terna tool
    disframe(mat.Ttw,L)

    %% Disegno robot

    % lettino
    Pl0 = lettino.P; 
    Plw = params.Tlw*Pl0; 
    patch('faces',lettino.faces,'vertices',Plw(1:3,:)','facecolor',[0.5 0.5 0.5],...
        'facealpha',0.6,'edgecolor','none')
    
    % base robot:
    Pb0 = base.P;
    Pbw = params.T0w*Pb0; 
    patch('faces',base.faces,'vertices',Pbw(1:3,:)','facecolor',[1.000 0.569 0.471],...
        'facealpha',0.6, 'edgecolor','none')
    
    % link 1:
    P11 = link(1).P; 
    P1w = mat.T1w*P11; 
    patch('faces',link(1).faces,'vertices',P1w(1:3,:)','facecolor',[1.000 0.667 0.314],...
        'facealpha',0.6, 'edgecolor','none')
    
    % link 2
    P22 = link(2).P; 
    P2w = mat.T2w*P22; 
    patch('faces',link(2).faces,'vertices',P2w(1:3,:)','facecolor',[1.000 0.941 0.471],...
        'facealpha',0.6, 'edgecolor','none')
    
    % link 3
    P33 = link(3).P; 
    P3w = mat.T3w*P33; 
    patch('faces',link(3).faces,'vertices',P3w(1:3,:)','facecolor',[0.706 1.000 0.549],...
        'facealpha',0.6, 'edgecolor','none')
    
    % link 4
    P44 = link(4).P; 
    P4w = mat.T4w*P44; 
    patch('faces',link(4).faces,'vertices',P4w(1:3,:)','facecolor',[0.471 1.000 0.784],...
        'facealpha',0.6, 'edgecolor','none')
    
    % link 5
    P55 = link(5).P; 
    P5w = mat.T5w*P55; 
    patch('faces',link(5).faces,'vertices',P5w(1:3,:)','facecolor',[0.471 0.824 1.000],...
        'facealpha',0.6, 'edgecolor','none')
    
    % link 6
    P66 = link(6).P; 
    P6w = mat.T6w*P66; 
    patch('faces',link(6).faces,'vertices',P6w(1:3,:)','facecolor',[0.588 0.667 1.000],...
        'facealpha',0.6, 'edgecolor','none')
    
    % link 7
    P77 = link(7).P; 
    P7w = mat.T7w*P77; 
    patch('faces',link(7).faces,'vertices',P7w(1:3,:)','facecolor',[0.824 0.588 1.000],...
        'facealpha',0.6, 'edgecolor','none')
    
    % link 8
    P88 = link(8).P; 
    P8w = mat.T8w*P88; 
    patch('faces',link(8).faces,'vertices',P8w(1:3,:)','facecolor',[0.941 0.588 1.000],...
        'facealpha',0.6, 'edgecolor','none')
    
    light
    drawnow 
    % pause(0.1)

    % video
    IM = getframe(hf);
    writeVideo(video,IM.cdata);
    
end

% chiusura video
video.close;

%% Grafici qi(t)

% Movimento struttura portante PRP:
figure(2)
clf

% posizione PRP
subplot(3,1,1)
plot(t,QPRP)
grid on
xlabel('t [s]')
ylabel('q_i [°,mm]')

% velocità PRP
subplot(3,1,2)
plot(t,QpPRP)
grid on
xlabel('t [s]')
ylabel('q''_i [°/s, mm/s]')

% accelerazione PRP
subplot(3,1,3)
plot(t,QppPRP)
grid on
sgtitle('qi(t) struttura portante PRP')
xlabel('t [s]')
ylabel('q_i'''' [°/s^2, mm/s^2]')

legend('q_1(t)','q_2(t)','q_3(t)')

% matrici
QRRRRR = [Q4' Q5' Q6' Q7' Q8'];
QpRRRRR = [Qp4 Qp5 Qp6 Qp7 Qp8];
QppRRRRR = [Qpp4 Qpp5 Qpp6 Qpp7 Qpp8];

% Movimento assi 4,5,6,7,8:
figure(3)
clf

% posizione assi 4,5,6,7,8
subplot(3,1,1)
plot(t,QRRRRR)
grid on
xlabel('t [s]')
ylabel('q_i [°]')

% velocità assi 4,5,6,7,8
subplot(3,1,2)
plot(t,QpRRRRR)
grid on
xlabel('t [s]')
ylabel('q''_i [°/s]')

% accelerazione 4,5,6,7,8
subplot(3,1,3)
plot(t,QppRRRRR)
grid on
sgtitle('qi(t) assi 4,5,6,7,8')
xlabel('t [s]')
ylabel('q_i'''' [°/s^2]')

legend('q_4(t)','q_5(t)','q_6(t)','q_7(t)','q_8(t)')