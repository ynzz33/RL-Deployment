function row=wbr14_j2_model_input(x,y,goal,L,support,limit,odo,p)
% 从双轮接地对象生成与实测相同口径的 VMC 和轮速，仅用于本地独立仿真。
[~,d]=wbr14_actuation(zeros(6,1),L,x([5 7]),p);
a=[d.j(1);-d.j(1);d.j(2);-d.j(2)];
b=-.5*ones(4,1);
c=-a.*d.spring([1 1 2 2])-.5*d.gravity([1 1 2 2]);
phi=x(11);cf=cos(phi);tf=tan(phi);
legs=x([5 7]);w=x([6 8]);
projected=x(14)/cf+(x(13)*tf/cf+[p.b;-p.b]/cf^2)*x(12);
rate=projected./cos(legs)+L.*tan(legs).*w;
wheel=x(2)+.5*sum(rate.*sin(legs)+L.*cos(legs).*w+p.r*(w+2*x(10)));
row=[y;goal;L;support;limit;odo;wheel;a;b;c];
end
