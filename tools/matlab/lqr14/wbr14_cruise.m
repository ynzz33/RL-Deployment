function data = wbr14_cruise(results)
% 长直行附加诊断：先固定 K 只改参考，再固定原配平只改纵速权重。
% 读取已验证的增益库，绝不覆盖主试验选中的参数。
if nargin==0
    cfg=wbr14_config();
    results=load(fullfile(cfg.out,'results.mat'),'config','tuned','bank');
    results.config.out=cfg.out;
end
p=results.config; bank=results.bank;
assert(bank.roll==p.roll);
methods=["Stock10" "StockSplitQR" "StockQR" "TestNoAngle" "TestStaticForce" "TestNoBoth"];
levels=[.205 .235 .275];
t=(0:round(6.4/p.dt)-1)*p.dt;
n=numel(t);
rows=cell(9,numel(levels),2);
for i=1:numel(levels)
    for signID=1:2
        test=struct('name',"cruise",'x',wbr14_trim(levels(i),p),'time',t, ...
            'speed',(3-2*signID)*double(t>=.4),'yaw',zeros(1,n),'command',levels(i)*ones(1,n), ...
            'height',[levels(i)*ones(1,n);zeros(1,n)],'load',zeros(7,n));
        tests(i,signID)=test; %#ok<AGROW>
        for k=1:numel(methods)
            rows{k,i,signID}=assess(p,bank,test,methods(k),1);
        end
    end
end
fprintf('Cruise reference tests complete\n');
% 同一长度网格，单腿角 ±0.3 rad；越域单列。只改速度 Q，其他权重完全相同。
mult=[2 4 8];
short = wbr14_grid(p,bank.length,-.3:.1:.3);
K=zeros(84,prod(short.n),numel(mult));
for i=1:prod(short.n)
    [a,b,c,d]=ind2sub(short.n,i);
    L=[short.length(a);short.length(b)];
    th=[short.angle(c);short.angle(d)];
    [x,u]=wbr14_point(L,th,p);
    m=wbr14_linear(x,u,p);
    for j=1:numel(mult)
        q=results.tuned; q.Q(2,2)=q.Q(2,2)*mult(j);
        g=wbr14_gain(m,q,false);
        K(:,i,j)=g(:);
    end
end
for j=1:numel(mult)
    short.K(:,:,4)=K(:,:,j);
    for i=1:numel(levels)
        for signID=1:2
            rows{numel(methods)+j,i,signID}=assess(p,short,tests(i,signID),"StockQR",mult(j));
        end
    end
    fprintf('Cruise velocity weight x%d complete\n',mult(j));
end
data=vertcat(rows{:});
writetable(data,fullfile(p.out,'cruise.csv'));
disp(data(data.height==.235 & data.target==1,{'method','velocityWeightScale','endSpeed','pitchPeakdeg','wheelSatMs'}));
end

function row=assess(p,bank,test,method,mult)
[row,tr]=wbr14_sim(p,bank,test,method);
row.height=test.x(13);
row.target=test.speed(end);
row.velocityWeightScale=mult;
row.endSpeed=mean(tr.state(2,end-499:end));
row.bias=row.endSpeed-row.target;
row.endPitchDeg=mean(tr.state(9,end-499:end))*180/pi;
end
