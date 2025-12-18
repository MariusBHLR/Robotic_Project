function J = jacob(robot, theta)

N = length(robot.alpha);
[NbreLigne,NbreColonne] = size(theta);

[T Tstock] = mgd(theta, robot);

for i = 1:N+2
    OjP = T(1:3, 4) - Tstock(1:3, 4, i);
    Zj = Tstock(1:3, 3, i);

    vj = cross(Zj, OjP);

    J(:, i) = [vj; Zj];
end    

disp('Matrice Jacobienne géométrique :');
disp(J);



end