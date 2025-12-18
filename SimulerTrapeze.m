function SimulerTrapeze(bot, Param, dt)
% Simuler la commande trapézoïdale dans CoppeliaSim
% bot     : structure contenant les limites du robot
% Param   : paramètres de la loi trapézoïdale (qi, qf, t1, t2, tf)
% dt      : pas de temps de simulation

vrep = remApi('remoteApi'); 
vrep.simxFinish(-1);        
clientID = vrep.simxStart('127.0.0.1',19997,true,true,5000,5);

if clientID < 0
    error('Impossible de se connecter à CoppeliaSim');
end

% Mode synchrone
vrep.simxSynchronous(clientID, true);
vrep.simxStartSimulation(clientID, vrep.simx_opmode_oneshot_wait);

N = length(bot.Vmax);
handles = zeros(1,N);
for i = 1:N
    [~, handles(i)] = vrep.simxGetObjectHandle(clientID, ['joint' num2str(i)], vrep.simx_opmode_blocking);
end

t = 0:dt:Param.tf;
Q = zeros(length(t), N);

for k = 1:length(t)
    Q(k,:) = CalculeQ(bot, Param, t(k)); % fonction de loi trapézoïdale
end

for k = 1:length(t)
    vrep.simxPauseCommunication(clientID, 1); 
    for j = 1:N
        vrep.simxSetJointTargetPosition(clientID, handles(j), Q(k,j), vrep.simx_opmode_oneshot);
    end
    vrep.simxPauseCommunication(clientID, 0);
    vrep.simxSynchronousTrigger(clientID);    
end

vrep.simxStopSimulation(clientID, vrep.simx_opmode_oneshot_wait);
vrep.simxFinish(clientID);
vrep.delete();
end