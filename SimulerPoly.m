function SimulerPoly(bot, qi, qf, duree, dt)
% Simulate the polynomial profile on a robot in CoppeliaSim
% bot     : structure with robot limits (Vmax, Amax)
% qi, qf : initial and final positions
% duree  : command duration
% dt     : time step

vrep = remApi('remoteApi');
vrep.simxFinish(-1);     
clientID = vrep.simxStart('127.0.0.1',19997,true,true,5000,5);

if clientID < 0
    error('Unable to connect to CoppeliaSim');
end

% Synchronous mode
vrep.simxSynchronous(clientID, true);
vrep.simxStartSimulation(clientID, vrep.simx_opmode_oneshot_wait);

N = length(bot.Vmax);
handles = zeros(1,N);
for i = 1:N
    [~, handles(i)] = vrep.simxGetObjectHandle(clientID, ['joint' num2str(i)], vrep.simx_opmode_blocking);
end


[pos, vit, acc, t] = LoiPoly(bot, qi, qf, duree); %Polynomial profile


for k = 1:length(t)
    vrep.simxPauseCommunication(clientID, 1);
    for j = 1:N
        vrep.simxSetJointTargetPosition(clientID, handles(j), pos(k,j), vrep.simx_opmode_oneshot);
    end
    vrep.simxPauseCommunication(clientID, 0); 
    vrep.simxSynchronousTrigger(clientID);
    pause(0.001); 
end

vrep.simxStopSimulation(clientID, vrep.simx_opmode_oneshot_wait);
vrep.simxFinish(clientID);
vrep.delete();

end
