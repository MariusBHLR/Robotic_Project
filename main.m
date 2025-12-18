clc; clear; close all;



%% Paramètres DH du robot %% 
alpha = [0.0, -pi/2, 0.0, -pi/2, pi/2, -pi/2];
d     = [0.0, 0.0, 0.26569, 0.0300, 0.0, 0.0];   % mm
r     = [0.159, 0, 0, 0.258, 0, 0]; %mm
theta = [0, -1.4576453,-0.898549163, 0, 0, 0];


%% Définition du robot %%
robot.alpha = alpha;
robot.d     = d;
robot.r     = r;

%% Paramètres des moteurs %%
Vmax = [3.3, 3.3, 3.3, 3.3, 3.2, 3.2];
Amax = [30, 30, 30, 30, 30, 30];
Cmax = [44.2, 44.2, 21.142, 21.142, 6.3, 6.3];
qmin = [-pi, -pi/2, -pi/2, -pi, -pi/2, -pi];
qmax = [pi, pi/2, (3*pi)/4, pi, pi/2, pi];

bot.Vmax = Vmax;
bot.Amax = Amax;
bot.Cmax = Cmax;
bot.qmin = qmin;
bot.qmax = qmax;

qi=[-pi/2 pi/2 -pi/2 -pi  -pi/2 -pi];
qf=[  pi  pi/4  pi/2  pi/2  0   pi/2];
duree = 2;

%% Calcul MGD %%

[M, Mstock] = mgd(theta, robot);

disp(M);
disp(Mstock);

trace(Mstock);

%% Loi Trapèze %%

%structure contenant tous les paramètres caractérisant le trapèze
Param = CalculeTrapeze(bot, qi, qf, duree);

% Vecteur temps
t = linspace(0, Param.tf, 500);
dt = t(2) - t(1);  % pas de temps

% Préallocation
Q = zeros(length(t), 6);

% Calcul des positions à chaque instant
for m = 1:length(t)
    Q(m, :) = CalculeQ(bot, Param, t(m));
end

%Calcul des vitesses par dérivation numérique
V = diff(Q) / dt; %Dérivée de Q
t_v = t(1:end-1); %Ajuster le vecteur temps

%% Tracé des vitesses %%
figure('Name','Vitesses articulaires');
for i = 1:6
    subplot(3,2,i)
    plot(t_v, V(:,i), 'LineWidth', 1.5)
    xlabel('Temps [s]')
    ylabel(['v_' num2str(i) ' [rad/s]'])
    title(['Vitesse J ' num2str(i)])
    grid on
end
sgtitle('Vitesses articulaires en fonction du temps (loi trapézoïdale)')

dt = 0.01; % 10 ms
%SimulerTrapeze(bot, Param, dt); %Fonction simulation Trapèze


%% Loi polynomiale %%

disp('qi = '), disp(qi)
disp('qf = '), disp(qf)

duree = 1;
[pos, vit, acc, t] = LoiPoly(bot, qi, qf, duree);

figure('Name','Polynomiale - Positions');
for i = 1:6
    subplot(3,2,i);
    plot(t, pos(:,i), 'LineWidth', 1.5);
    title(['J ' num2str(i)]);
    xlabel('Temps [s]');
    ylabel('Position [rad]');
    grid on;
end
sgtitle('Loi polynomiale (5e ordre) - positions articulaires');

figure('Name','Polynomiale - vitesse');
for i = 1:6
    subplot(3,2,i);
    plot(t, vit(:,i), 'LineWidth', 1.5);
    title(['J ' num2str(i)]);
    xlabel('Temps [s]');
    ylabel('vitesse');
    grid on;
end
sgtitle('Loi polynomiale (5e ordre) - vitesse articulaires');

figure('Name','Polynomiale - acceleration');
for i = 1:6
    subplot(3,2,i);
    plot(t, acc(:,i), 'LineWidth', 1.5);
    title(['J ' num2str(i)]);
    xlabel('Temps [s]');
    ylabel('acceleration');
    grid on;
    
end
sgtitle('Loi polynomiale (5e ordre) - acceleration articulaires');

dt = 0.01; % pas de temps simulation
%SimulerPoly(bot, qi, qf, duree, dt);



%% Commande Cinématique %%%

