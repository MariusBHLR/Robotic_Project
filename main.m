clc; clear; close all;



%% Robot DH parameters %% 
alpha = [0.0, -pi/2, 0.0, -pi/2, pi/2, -pi/2];
d     = [0.0, 0.0, 0.26569, 0.0300, 0.0, 0.0];   % mm
r     = [0.159, 0, 0, 0.258, 0, 0]; %mm
theta = [0, -1.4576453,-0.898549163, 0, 0, 0];


%% Robot definition %%
robot.alpha = alpha;
robot.d     = d;
robot.r     = r;

%% Motor parameters %%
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

%% Forward kinematics (FK) computation %%

[M, Mstock] = mgd(theta, robot);

disp(M);
disp(Mstock);

trace(Mstock);

%% Trapezoidal profile %%

%structure containing all parameters describing the trapezoidal profile
Param = CalculeTrapeze(bot, qi, qf, duree);

% Time vector
t = linspace(0, Param.tf, 500);
dt = t(2) - t(1);  % time step

% Preallocation
Q = zeros(length(t), 6);

% Compute positions at each time instant
for m = 1:length(t)
    Q(m, :) = CalculeQ(bot, Param, t(m));
end

%Compute velocities by numerical differentiation
V = diff(Q) / dt; %Derivative of Q
t_v = t(1:end-1); %Adjust the time vector

%% Velocity plots %%
figure('Name','Joint velocities');
for i = 1:6
    subplot(3,2,i)
    plot(t_v, V(:,i), 'LineWidth', 1.5)
    xlabel('Time [s]')
    ylabel(['v_' num2str(i) ' [rad/s]'])
    title(['Velocity J ' num2str(i)])
    grid on
end
sgtitle('Joint velocities over time (trapezoidal profile)')

dt = 0.01; % 10 ms
%SimulerTrapeze(bot, Param, dt); %Trapezoidal profile simulation function


%% Polynomial profile %%

disp('qi = '), disp(qi)
disp('qf = '), disp(qf)

duree = 1;
[pos, vit, acc, t] = LoiPoly(bot, qi, qf, duree);

figure('Name','Polynomial - Positions');
for i = 1:6
    subplot(3,2,i);
    plot(t, pos(:,i), 'LineWidth', 1.5);
    title(['J ' num2str(i)]);
    xlabel('Time [s]');
    ylabel('Position [rad]');
    grid on;
end
sgtitle('Polynomial profile (5th order) - joint positions');

figure('Name','Polynomial - velocity');
for i = 1:6
    subplot(3,2,i);
    plot(t, vit(:,i), 'LineWidth', 1.5);
    title(['J ' num2str(i)]);
    xlabel('Time [s]');
    ylabel('velocity');
    grid on;
end
sgtitle('Polynomial profile (5th order) - joint velocities');

figure('Name','Polynomial - acceleration');
for i = 1:6
    subplot(3,2,i);
    plot(t, acc(:,i), 'LineWidth', 1.5);
    title(['J ' num2str(i)]);
    xlabel('Time [s]');
    ylabel('acceleration');
    grid on;
    
end
sgtitle('Polynomial profile (5th order) - joint accelerations');

dt = 0.01; % simulation time step
%SimulerPoly(bot, qi, qf, duree, dt);



%% Kinematic control %%%

