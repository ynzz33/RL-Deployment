function [t,k,a] = wbr14_stop_test(p,H,v,duration,condition)
% 实体不确定性的强度按标号显式区分，外载单位 N、姿态误差 rad。
% 以共同二轮候选入场，第 k 拍从外部速度请求回到零。
if v==0
    k=1;
else
    k=round(6.4/p.dt)+1;
end
n=k-1+round(duration/p.dt);
time=(0:n-1)*p.dt;
t=struct('name',"stop",'x',wbr14_trim(H,p),'time',time,'speed',double(time<time(k))*v, ...
    'yaw',zeros(1,n),'height',[H+zeros(1,n);zeros(1,n)],'command',H+zeros(1,n),'load',zeros(7,n));
a=p;
if condition~=0
    a.delay=1;
    if condition>0, a.roll=max(p.sweep);else, a.roll=min(p.sweep);end
    a.springScale=.95; a.gravityScale=1.05;
    t.angleBias=sign(condition)*[.015;.021];
    t.load(7,:)=50;
end
end
