function [x,y,z,X,Y,Z] = trace(Mstock)

X = zeros(3,8);
Y = zeros(3,8);
Z = zeros(3,8);

for i=1:1:8
    x(i) = Mstock(1,4,i);
    y(i) = Mstock(2,4,i);
    z(i) = Mstock(3,4,i);
    
    X(:,i) = Mstock(1:3,1,i);
    Y(:,i) = Mstock(1:3,2,i);
    Z(:,i) = Mstock(1:3,3,i);
    
end

plot3(x, y, z, '-o', 'LineWidth', 2, 'MarkerSize', 6, 'MarkerFaceColor', 'r')
hold on

%%Plot the frame vectors
quiver3(x(1:8),y(1:8),z(1:8),X(1,1:8),X(2,1:8),X(3,1:8),'red');
quiver3(x(1:8),y(1:8),z(1:8),Y(1,1:8),Y(2,1:8),Y(3,1:8),'green');
quiver3(x(1:8),y(1:8),z(1:8),Z(1,1:8),Z(2,1:8),Z(3,1:8),'blue');

grid;
axis equal;

end

