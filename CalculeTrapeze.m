function Param=CalculeTrapeze(bot,qi,qf,duree)
    N = length(qi);

    D = abs(qf - qi); %distance à parcourir

    t1 = bot.Vmax ./ bot.Amax;

    tf_min_acc = 2 * sqrt(D ./ bot.Amax); %Temps minimal si Vmax jamais atteint

    tf_min_vel = D ./ bot.Vmax + t1; %Temps minimal pour respecter Vmax
 
    tf_min_each = max(tf_min_acc, tf_min_vel); %Temps minimal global pour l'articulation
    
    tf_min = max(tf_min_each); % Temps minimal parmi toutes les articulations

    
    %% Détermination du temps final tf_max %%

    if duree == 0
        tf_max = tf_min; %Temps minimal possible
    else
        tf_max = max(duree, tf_min); %Impose duree mais jamais en dessous du minimum
    end


    %% Recalcul de t1 si duree a forcé un tf plus long %%
    
    for i=1:N
        t1(i) = bot.Vmax(i)/bot.Amax(i);
    end

    %% Calcul de t2 %%
    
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
