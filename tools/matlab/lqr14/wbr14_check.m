function info = wbr14_check(p)
% 对照坐标差分、虚功、能量与镜像。检查的是软件自洽，不能证明实车模型准确。
flipx = eye(14); flipx([5:6 7:8],:) = flipx([7:8 5:6],:);
flipx([3 4 11 12],:) = -flipx([3 4 11 12],:);
flipu = eye(6); flipu = flipu([2 1 4 3 6 5],:);
tests = [.17 .17 0 0;.235 .235 .1 .1;.27 .27 .1 -.1;.25 .22 -.11 .03; ...
    .20 .23 .13 -.04;.285 .29 -.03 -.08;.235 .235 0 0];
errors = zeros(size(tests,1),8);
for i=1:size(tests,1)
    L = tests(i,1:2)'; theta = tests(i,3:4)';
    [x,u] = wbr14_point(L,theta,p);
    x(2:2:end) = [.53;-.44;.61;-.2;.22;-.18;.16]; x(9) = -.04;
    u = u+[.9;-.4;1.6;-.3;8;-11];
    [dx,g] = wbr14_plant(x,u,p);
    assert(min(eig(g.M))>0 && norm(g.L-L,inf)<1e-12);
    v = x(2:2:end); q = x(1:2:end);
    mirror = norm(flipx*dx-wbr14_plant(flipx*x,flipu*u,p),inf);
    % 从独立的质点位置与电机相对角重建质量阵、力和变惯量项。
    [pos,drive,I] = positions(q,p);
    h = 2e-6;
    J = zeros(15,7); G = zeros(6,7); DI = zeros(2,7);
    for j=1:7
        e = zeros(7,1); e(j) = h;
        [pos1,drive1,I1] = positions(q+e,p);
        [pos2,drive2,I2] = positions(q-e,p);
        J(:,j) = (pos1-pos2)/(2*h);
        G(:,j) = (drive1-drive2)/(2*h);
        DI(:,j) = (I1-I2)/(2*h);
    end
    h2 = 5e-5;
    accel = (positions(q+h2*v,p)+positions(q-h2*v,p)-2*pos)/h2^2;
    D = diag([repmat(p.mb,1,3) repmat([p.mu p.mw p.mw],1,2) repmat(p.ml,1,6)]);
    M = J'*D*J+diag([0;p.yaw;I;p.pitch;p.roll;0]);
    accel(3:3:end) = accel(3:3:end)+p.g;
    rhs = G'*u-J'*D*accel+.5*DI'*(v(3:4).^2);
    rhs(3:4) = rhs(3:4)-(DI*v).*v(3:4);
    rhs(7) = rhs(7)-p.damping*v(7);
    residual = norm(dx(2:2:end)-M\rhs,inf);
    % 独立动能、势能方向导数核对功率。
    rate = (energy(x+h*dx,p)-energy(x-h*dx,p))/(2*h);
    power = abs(rate-(u'*G*v-p.damping*v(7)^2));
    [ue,d] = wbr14_actuation(u,L,theta,p);
    assert(~d.hipSat && ~d.wheelSat && norm(u-ue,inf)<1e-10);
    % 逆解微分与 J^T 正反向独立核对。
    delta = 1e-6;
    spread = @(l) acos((l.^2+p.upper^2-p.lower^2)./(2*l*p.upper));
    dspread = (spread(L+delta)-spread(L-delta))/(2*delta);
    assert(max(abs(2*dspread.*d.j-1))<1e-8);
    m = wbr14_linear(x,u,p);
    e = h*[.1;0;.1;.01;.5;.1;-.1;.3;-.12;-.5;.32;-.08;-.02;.1];
    du = h*[1;2;3;4;-1;-2];
    fd = (wbr14_plant(x+e,u+du,p)-wbr14_plant(x-e,u-du,p))/2;
    Z = c2d(ss(m.A,[m.B m.c],eye(14),zeros(14,7)),p.dt,'zoh');
    errors(i,:) = [mirror norm(J-g.J,inf) norm(G-g.G',inf) residual power ...
        norm(fd-m.A*e-m.B*du,inf)/h norm(Z.A-m.Ad,inf) norm(Z.B-[m.Bd m.fd],inf)];
    assert(all(isfinite(drive)));
end
info.maxErrors = max(errors);
disp('mirror / J / virtual work / acceleration / power / linearization / Ad / Bd+fd');
disp(info.maxErrors);
assert(all(info.maxErrors < [1e-9 1e-7 1e-7 5e-4 2e-5 1e-4 1e-9 1e-9]),'kinematic or dynamic consistency failed');
[x,u] = wbr14_trim(.27,p);
m = wbr14_linear(x,u,p);
assert(abs(m.M(2,2)-(.49037341+2*p.b^2*p.Iw/p.r^2))<1e-10);
% 从独立几何差分求单位横滚角速度下各质心的速度，轮半径改变时同步校核。
q=x(1:2:14);delta=zeros(7,1);delta(6)=h;
vRoll=reshape((positions(q+delta,p)-positions(q-delta,p))/(2*h),3,5);
massRoll=sum([p.mb p.mw p.mw p.ml p.ml].*sum(vRoll.^2,1));
assert(abs(m.M(6,6)-p.roll-massRoll)<3e-4);
assert(norm(m.A(1:10,11:14),'fro')<1e-7 && norm(m.B(11:14,1:4),'fro')<1e-7);
[~,d] = wbr14_actuation([9;-8;41;-50;700;-20],[.24;.22],[0;0],p);
assert(d.hipSat && d.wheelSat && ~d.legFloor && max(abs(d.hip))<=40);
% 负轴力只受真实映射后的关节限矩约束，两侧互不抬升。
req=[0;0;0;0;-180;80];
[u,d]=wbr14_actuation(req,[.24;.22],[0;0],p);
assert(~d.hipSat && ~d.legFloor && max(abs(u-req))<1e-10);
[x,u] = wbr14_point([.34;.34],[0;0],p);
[~,g] = wbr14_plant(x,u,p);
assert(all(g.L>.33),'误把控制目标上限当作几何上限');
fprintf('14-state model self-checks passed\n');
end

function [pos,drive,I] = positions(q,p)
% 独立几何：先绕前向轴旋转髋、腿和机身，再用两轮接触中点定位平移。
b = p.b; r = p.r; s = q(1); t = q(3:4); ph = q(6); a = q(5);
R = [1 0 0;0 cos(ph) -sin(ph);0 sin(ph) cos(ph)];
L = (q(7)+[b;-b]*sin(ph))./(cos(ph)*cos(t));
hip = [-b*q(2) b*q(2);b -b;0 0];
W = R*(hip+[(L.*sin(t))';0 0;-(L.*cos(t))']);
O = [s;0;0]-[0;mean(W(2,:))+r*sin(ph);mean(W(3,:))-r*cos(ph)];
C = O+R*[p.c*sin(a);0;p.c*cos(a)];
d = interp1(p.grid,p.gravity(:,3).*cos(p.gravity(:,2)),L,'spline');
G = R*(hip+[(d.*sin(t))';0 0;-(d.*cos(t))'])+O;
W = W+O;
pos = [C;W(:);G(:)];
drive = [W(1,:)'/r+t;-t-a;L];
I = interp1(p.grid,p.inertia,L,'spline');
end

function en = energy(x,p)
[~,m] = wbr14_plant(x,zeros(6,1),p);
pos = positions(x(1:2:end),p);
en = m.Kinetic+p.g*[p.mb p.mw p.mw p.ml p.ml]*pos(3:3:end);
end
