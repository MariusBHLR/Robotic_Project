function Param=CalculeTrapeze(bot,qi,qf,duree)
    N = length(qi);

    D = abs(qf - qi); %distance to travel

    t1 = bot.Vmax ./ bot.Amax;

    tf_min_acc = 2 * sqrt(D ./ bot.Amax); %Minimum time if Vmax is never reached

    tf_min_vel = D ./ bot.Vmax + t1; %Minimum time to respect Vmax
 
    tf_min_each = max(tf_min_acc, tf_min_vel); %Overall minimum time for the joint
    
    tf_min = max(tf_min_each); % Minimum time across all joints

    
    %% Determine the final time tf_max %%

    if duree == 0
        tf_max = tf_min; %Minimum possible time
    else
        tf_max = max(duree, tf_min); %Enforce duree but never below the minimum
    end


    %% Recompute t1 if duree forced a longer tf %%
    
    for i=1:N
        t1(i) = bot.Vmax(i)/bot.Amax(i);
    end

    %% Compute t2 %%
    
    for i=1:N
        t2(i)=tf_max-t1(i);
    end

    Param.qi = qi;
    Param.qf = qf;
    Param.t1 = t1;
    Param.t2 = t2;
    Param.tf = tf_max;

    for i=1:N
        Param.vmax(i) = abs(qf(i)-qi(i))/(tf_max-Param.t1(i));
        Param.amax(i) = Param.vmax(i)/Param.t1(i);
    end
    
end
