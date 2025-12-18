function q = CalculeQ(bot, Param, t)
N = length(Param.qi);
q = zeros(1, N);

for i = 1:N
    D = Param.qf(i) - Param.qi(i);
    sgn = sign(D);

    if t < 0
        q(i) = Param.qi(i);

    elseif t < Param.t1(i)
        % Accélération
        q(i) = Param.qi(i) + 0.5 * Param.amax(i) * t^2 * sgn;

    elseif t < Param.t2(i)
        % Vitesse constante
        q(i) = Param.qi(i) + ...
               0.5 * Param.amax(i) * Param.t1(i)^2 * sgn + ...
               Param.vmax(i) * (t - Param.t1(i)) * sgn;

    elseif t <= Param.tf
        % Décélération
        dt = Param.tf - t;
        q(i) = Param.qf(i) - 0.5 * Param.amax(i) * dt^2 * sgn;

    else
        % Fin
        q(i) = Param.qf(i);
    end
end
end
