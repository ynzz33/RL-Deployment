function [probe,forecast] = wbr14_coupling(p)
% 对比直接虚功、联合解加速度和 K 的交叉项。每行只改变一个方向，不把广义力当加速度。
poses = [.27 .27 0 0;.27 .27 .10 .10;.27 .27 -.10 -.10; ...
    .27 .27 .10 -.10;.27 .27 -.10 .10;.24 .225 .085 -.045];
probe = zeros(size(poses,1),19);
q = p; q.Q(11:14,11:14)=p.Q(11:14,11:14)*1e4;
q.R(5:6,5:6)=p.R(5:6,5:6)*1e4;
forecast = cell(size(poses,1),1);
for i=1:size(poses,1)
    [x,u] = wbr14_point(poses(i,1:2)',poses(i,3:4)',p);
    m = wbr14_linear(x,u,p);
    K = wbr14_gain(m,q);
    common = [1;1]; diff = [1;-1];
    probe(i,:) = [poses(i,:),x(11),x(13),m.M(1,7),m.M(7,1),m.M(1,6), ...
        m.G(7,1:2)*common,m.G(6,1:2)*diff,m.G(7,1:2)*diff,m.G(6,1:2)*common, ...
        m.B(14,1:2)*common,m.B(2,5:6)*common*10,m.A(6,13)*.01,m.A(14,5)*.01, ...
        K(1,13)*.01,K(5,2)];
    forecast{i} = paired_probe(i,x,u,p,m);
end
assert(max(abs(probe(:,7)-probe(:,8)))<1e-10);
assert(max(abs(probe(1,7:end)))<1e-5);
% 两腿同向摆动时的位移/高度惯性项，由轮等效质量和腿质心对长度的导数独立计算。
d=p.gravity(:,3).*cos(p.gravity(:,2));
centres=interp1(p.grid,d,.27+[-1 1]*1e-6,'spline');
msH=2*tan(.10)*(p.mu+p.ml*(centres(2)-centres(1))/2e-6);
assert(abs(probe(2,7)-msH)<.002 && abs(probe(2,7)+probe(3,7))<1e-8);
assert(abs(probe(4,7))<1e-9 && abs(probe(4,9))>.04);
assert(abs(probe(2,10)-2*tan(.1)/p.r)<1e-10 && abs(probe(4,13)-probe(2,11))<1e-10);
probe = array2table(probe,'VariableNames',{'L','R','thetaL','thetaR','roll','height', ...
    'MsH','MHs','MsRoll','QHwheelSum','QrollWheelDiff','QHwheelDiff','QrollWheelSum', ...
    'ddHwheelSum','ddSforce10Each','ddThetaLheight1cm','ddHthetaL01rad', ...
    'KwheelLheight1cm','KforceLvelocity'});
forecast = vertcat(forecast{:});
assert(all(forecast.errorRatio(forecast.pose>1)<.10),'跨组预测误差过大');
assert(all(forecast.zeroCrossError(forecast.pose==1)<1e-8),'直立退化测试异常');
end

function rows = paired_probe(id,x,u,p,m)
% 两条非线性轨迹的差，消去非平衡展开点自身的漂移。比较跨组增量预测。
% 两组各含状态与输入扰动，衡量输出采用固定工程尺度而非 Q/R。
[X,~] = wbr14_cost();
dirs = ["balance_to_vertical" "vertical_to_balance"];
out = {11:14,1:10};
rows = cell(2,1);
for s=1:2
    if s==1
        dx = zeros(14,4); dx(5,1)=.008; dx(7,2)=-.008;
        du=zeros(6,4); du(1:2,3:4)=[.6 .6;.6 -.6];
    else
        dx = zeros(14,4); dx(13,1)=.004; dx(11,2)=.01;
        du=zeros(6,4); du(5:6,3:4)=[8 8;8 -8];
    end
    xp=x+dx; xm=x-dx;
    linear=dx;
    for k=1:10
        linear=m.Ad*linear+m.Bd*du;
        for j=1:4
            xp(:,j) = step(xp(:,j),u+du(:,j),p);
            xm(:,j) = step(xm(:,j),u-du(:,j),p);
        end
    end
    oi=out{s};
    actual=.5*(xp(oi,:)-xm(oi,:));
    W=sqrt(X(oi,oi));
    % 删除两组之间的 A 和 B 交叉块后，纯另一组扰动的跨组增量恒为零。
    separate=norm(W*actual,'fro'); joint=norm(W*(actual-linear(oi,:)),'fro');
    ratio=nan;
    if separate>1e-8, ratio=joint/separate; end
    rows{s}=table(id,dirs(s),separate,joint,ratio, ...
        'VariableNames',{'pose','direction','zeroCrossError','fullError','errorRatio'});
end
rows=vertcat(rows{:});
end

function y = step(x,u,p)
h=p.dt;
k1=wbr14_plant(x,u,p);
k2=wbr14_plant(x+h*k1/2,u,p);
k3=wbr14_plant(x+h*k2/2,u,p);
k4=wbr14_plant(x+h*k3,u,p);
y=x+h*(k1+2*k2+2*k3+k4)/6;
end
