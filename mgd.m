%% --- mgd function (forward kinematics) ---
function [T2, Ts] = mgd(theta, robot)
    N = length(robot.alpha);
    T = eye(4);
    Ts = zeros(4, 4, 8);

    th = theta;
    al = robot.alpha;
    d = robot.d;
    r = robot.r;
    %points = zeros(3, 8);
     
    
    for i = 1:6
  Ti = [      cos(th(i))               -sin(th(i))             0           d(i)
         cos(al(i))*sin(th(i))     cos(al(i))*cos(th(i))   -sin(al(i))     -r(i)*sin(al(i))
         sin(al(i))*sin(th(i))     sin(al(i))*cos(th(i))    cos(al(i))      r(i)*cos(al(i))
                 0                           0                 0            1               ];
        
        
        Ts(:, :, i) = T;
        T = T * Ti;
        
      
    end
    
    C = [-1 0 0 0
     0 -1 0 0
     0 0 1 0.123
     0 0 0 1];


    C2 = [1 0 0 0
          0 1 0 0
          0 0 1 0.112
          0 0 0 1];

    T1  = T*C;
    Ts(:,:,7) = T1;
    
    T2 = T1*C2;
    Ts(:, :, 8) = T2;
    
end
