function [u,d] = wbr14_actuation(req,L,theta,p)
% 共享输出边界。虚腿等效力 -> 同轴五连杆 -> 关节限幅 -> 反算有效力。
% 不产生 CAN 帧。默认实体弹簧和腿重与补偿匹配，允许改变实体强度做扰动测试。
F = req(5:6);
F = F+max(0,-10-min(F)); % 原四态轴向力下界，抬升共模
B = max(-p.hipLimit,min(p.hipLimit,req(3:4)));
S = p.spring;
z = max(S(1),min(S(2),L));
a = acos((S(3)-z.^2)/S(4));
spring = S(10)*S(8)*sin(a-S(7)).*z./max(S(9)*sin(a).*sqrt(S(5)-S(6)*cos(a-S(7))),1e-6);
z = min(.31,max(.15,L));
k = min(16,1+floor((z-.15)*100));
t = (z-p.grid(k))*100;
row = p.gravity(k,2:3)+t.*(p.gravity(k+1,2:3)-p.gravity(k,2:3));
gravity = p.ml*p.g*row(:,2).*sin(theta-row(:,1));

% q前后 = pi/2-gamma ± spread，gamma=theta+pitch。
% dL/dq前 = 1/(2*dspread/dL)，dL/dq后取负，dgamma/dq前后均为 -1/2。
A = p.upper; C = p.lower;
cs = (L.^2+A^2-C^2)./(2*A*L);
assert(all(abs(cs)<1),'五连杆解析反解不可达');
j = -A*sqrt(1-cs.^2)./(1-(A^2-C^2)./L.^2);
t0 = .5*(B-gravity);
diff = j.*(F-spring);
tau0 = [t0+diff;t0-diff]; % 顺序为左右前、左右后
tau = max(-p.hipLimit,min(p.hipLimit,tau0));
u = [max(-p.wheelLimit,min(p.wheelLimit,req(1:2))); ...
     tau(1:2)+tau(3:4)+p.gravityScale*gravity; ...
     (tau(1:2)-tau(3:4))./(2*j)+p.springScale*spring];
if nargout>1
    d = struct('hip',tau([1 3 2 4]),'hipRaw',tau0([1 3 2 4]), ...
        'wheelSat',any(req(1:2)~=u(1:2)),'hipSat',any(tau~=tau0)||any(req(3:4)~=B), ...
        'legFloor',min(req(5:6)) < -10,'spring',spring,'gravity',gravity,'j',j);
end
end
