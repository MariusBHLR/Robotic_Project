function [pos, vit, acc, t] = LoiPoly(bot, qi, qf, duree)

N = length(qi);
tf = duree;

%Ajustement durée
dq = abs(qf - qi);              % amplitude du mouvement
tf_min_acc = sqrt(dq ./ bot.Amax);  % durée min pour respecter Amax
tf_min_vel = dq ./ bot.Vmax;        % durée min pour respecter Vmax


tf_needed = max([tf_min_acc(:); tf_min_vel(:)]); %durée minimale pour réspecter les deux contraintes


tf = max(tf, tf_needed);


t = linspace(0, tf, 500);

pos = zeros(length(t), N);
vit = zeros(length(t), N);
acc = zeros(length(t), N);

for m = 1:N

    % Matrice A pour les conditions aux bornes
    A = [1 0 0 0 0 0;
         1 tf tf^2 tf^3 tf^4 tf^5;
         0 1 0 0 0 0;
         0 1 2*tf 3*tf^2 4*tf^3 5*tf^4;
         0 0 2 0 0 0;
         0 0 2 6*tf 12*tf^2 20*tf^3];

    % Conditions aux bornes
    X = [qi(m); qf(m); 0; 0; bot.Amax(m); -bot.Amax(m)];

    % Résolution du système
    coeffs = A \ X;
    disp(coeffs);
    a0 = coeffs(1); a1 = coeffs(2); a2 = coeffs(3);
    a3 = coeffs(4); a4 = coeffs(5); a5 = coeffs(6);

    % Calcul des trajectoires en fonction du temps
    pos(:,m) = a0 + a1*t + a2*t.^2 + a3*t.^3 + a4*t.^4 + a5*t.^5;
    vit(:,m) = a1 + 2*a2*t + 3*a3*t.^2 + 4*a4*t.^3 + 5*a5*t.^4;
    acc(:,m) = 2*a2 + 6*a3*t + 12*a4*t.^2 + 20*a5*t.^3;

end
    
end    












