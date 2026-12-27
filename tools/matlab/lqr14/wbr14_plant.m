function [dx,m] = wbr14_plant(x,u,p,load)
% 七个广义坐标联合求解。load 是直接外加的七维广义力；u 为有效轴力/力矩。
% 双轮平地、局部航向近似。横向取两侧接触位置中点固定，直立处满足瞬时无横滑。
% 俯仰和偏航不引入绝对车头世界坐标，不能用于单支撑、打滑或大角度三维转弯。
q = x(1:2:13); v = x(2:2:14);
b = p.b; r = p.r; c = p.c;
phi = q(6); H = q(7); w = v(6); h = v(7);
sf = sin(phi); cf = cos(phi); tf = sf/cf; sec2 = 1/cf^2;
be = q(5); wb = v(5); sb = sin(be); cb = cos(be);
mass = [p.mb p.mb p.mb p.mu p.mw p.mw p.mu p.mw p.mw ...
    p.ml p.ml p.ml p.ml p.ml p.ml]';
% 15 行依次是机身、两轮、两腿质心的 x,y,z。a 是广义加速度为 0 时的偏置加速度。
J = zeros(15,7); a = zeros(15,1);
J(1,[1 5]) = [1 c*cb];
J(2,5:7) = [c*sb*sf -H*sec2-(r+c*cb)*cf -tf];
J(3,5:7) = [-c*sb*cf -(r+c*cb)*sf 1];
a(1) = -c*sb*wb^2;
a(2) = -2*h*sec2*w-2*H*sec2*tf*w^2+(r+c*cb)*sf*w^2 ...
    +c*cb*sf*wb^2+2*c*sb*cf*wb*w;
a(3) = -(r+c*cb)*cf*w^2-c*cb*cf*wb^2+2*c*sb*sf*wb*w;
E = zeros(2,7); E(1,3) = 1; E(2,4) = 1;
JL = zeros(2,7); L = zeros(2,1); inertia = L; di = L;
for i=1:2
    side = (3-2*i)*b;
    j = 2+i; t = q(j); wt = v(j); st = sin(t); ct = cos(t);
    % D=L*cos(theta)。显式保留伸缩加速度和 2*Ldot*thetadot 项。
    D = H/cf+side*tf;
    Df = H*tf/cf+side*sec2;
    Dv = h/cf+Df*w;
    Da = (H*(sec2+tf^2)/cf+2*side*tf*sec2)*w^2+2*h*tf*w/cf;
    l = D/ct; L(i) = l;
    JL(i,[j 6 7]) = [l*st/ct Df/ct 1/(ct*cf)];
    lv = Dv/ct+l*(st/ct)*wt;
    la = (Da+2*lv*st*wt+l*ct*wt^2)/ct;
    [d,dd,ddd,inertia(i),di(i)] = leg_row(l,p.coef);
    dv = dd*lv; da = dd*la+ddd*lv^2;

    % 轮心 x=s-side*yaw+L*sin(theta)，y=side*sec(phi)-r*sin(phi)。
    k = 3*i+1;
    J(k,:) = st*JL(i,:);
    J(k,[1 2 j]) = [1 -side l/ct];
    J(k+1,6) = side*tf/cf-r*cf;
    J(k+2,6) = -r*sf;
    a(k) = st*la+2*ct*lv*wt-l*st*wt^2;
    a(k+1) = (side*(tf^2+sec2)/cf+r*sf)*w^2;
    a(k+2) = -r*cf*w^2;

    % 腿质心横向、竖直方向可写为 yO+side*cos(phi)+P*sin(phi)，zO+side*sin(phi)-P*cos(phi)。
    k = k+6;
    P = d*ct; Pv = dv*ct-d*st*wt; Pa = da*ct-2*dv*st*wt-d*ct*wt^2;
    JP = dd*ct*JL(i,:); JP(j) = JP(j)-d*st;
    J(k,:) = dd*st*JL(i,:);
    J(k,[1 2]) = [1 -side]; J(k,j) = J(k,j)+d*ct;
    J(k+1,:) = sf*JP;
    J(k+1,6:7) = J(k+1,6:7)+[-H*sec2-r*cf-side*sf+P*cf -tf];
    J(k+2,:) = -cf*JP;
    J(k+2,6:7) = J(k+2,6:7)+[-r*sf+side*cf+P*sf 1];
    a(k) = da*st+2*dv*ct*wt-d*st*wt^2;
    a(k+1) = -2*h*sec2*w+(-2*H*sec2*tf+r*sf-side*cf-P*sf)*w^2+Pa*sf+2*Pv*cf*w;
    a(k+2) = (-r*cf-side*sf+P*cf)*w^2-Pa*cf+2*Pv*sf*w;
end

% 转动惯量只补尚未计入的部分。轮自转已折进纵向等效质量 mu。
M = J'*(mass.*J)+diag([0;p.yaw;inertia;p.pitch;p.roll;0]);
grav = J(3:3:end,:)'*(mass(3:3:end)*p.g);
omega = v(3:4);
bias = J'*(mass.*a)+E'*(di.*(JL*v).*omega)-.5*JL'*(di.*omega.^2);
bias(7) = bias(7)+p.damping*h;
% 轮、腿、机身的相对转角虚功。共同求解保留双向交叉惯性。
G = [(J([4 7],:)/r+E)' -E' JL'];
G(5,3:4) = -1;
rhs = G*u-grav-bias;
if nargin==4
    rhs = rhs+load;
end
dx = zeros(14,1);
dx(1:2:end) = v;
dx(2:2:end) = M\rhs;
if nargout>1
    m = struct('M',M,'G',G,'J',J,'JL',JL,'L',L,'gravity',grav,'bias',bias, ...
        'Kinetic',.5*v'*M*v,'inertia',inertia);
end
end

function [d,dp,dpp,I,Ip] = leg_row(L,C)
% 区间外仅切线延伸以观察越域，不宣称有效。试验独立标记越域，绝不截断实测几何。
k = min(15,max(0,floor((L-.15)*100)));
z = min(.31,max(.15,L)); t = z-(.15+.01*k);
a = C(2*k+1,:); b = C(2*k+2,:);
dp = (3*a(1)*t+2*a(2))*t+a(3);
Ip = (3*b(1)*t+2*b(2))*t+b(3);
d = ((a(1)*t+a(2))*t+a(3))*t+a(4)+dp*(L-z);
I = ((b(1)*t+b(2))*t+b(3))*t+b(4)+Ip*(L-z);
dpp = (6*a(1)*t+2*a(2))*(L==z);
end
