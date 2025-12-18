function C = CmdC(qin, Pd, Pd_pt, Ad, wd);

[T Tstock] = mgd(theta, robot);

Ae = T(1:3, 1:3);
se = Ae(1:3, 1);
ne = Ae(1:3, 2);
ae = Ae(1:3, 3);

AeT = transpose(Ae);

Pe = T(1:3, 4);
epsP = Pd - Pe;

sd = Ad(1:3, 1);
nd = Ad(1:3, 2);
ad3 = Ad(1:3, 3);

A = Ad*AeT;
thet = acos((A(1,1)+A(2,2)+A(3,3))/2);




end