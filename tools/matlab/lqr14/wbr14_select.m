function [tuned,report] = wbr14_select(p,linear)
% 每个相对尺度各取线性代价最优解和较保守的候选，再用额外的闭环动作筛选。
% 标定动作与最终 11 种工况分开。所有组合都用相同的提交限幅和滤波。
scales = unique(linear.axisScale);
ws = ones(1,7); ws(7)=1e4;
for i = 1:numel(scales)
    subset = linear(linear.axisScale==scales(i),:);
    ws(end+1,:) = subset{1,1:7}; %#ok<AGROW>
    subset = subset(subset.QrollRate<=2 & subset.Rforce==1,:);
    ws(end+1,:) = subset{1,1:7}; %#ok<AGROW>
end
% 原控制有静态高度修正，角度配平误差会经联合反馈影响俯仰。
% 同时检验两种参考，并给线性筛出的每组候选额外的俯仰权重选择。
ws = [repmat(ws,3,1) repelem([1;2;4],size(ws,1))];
% 初筛只覆盖标定工况的 ±0.2 rad 摆角，使用较稀的长度表。
bank = wbr14_grid(p,.15:.04:.31,-.2:.1:.2);
K = zeros(84,prod(bank.n),size(ws,1));
design = cell(size(ws,1),1);
for j=1:numel(design)
    design{j} = wbr14_weights(p,ws(j,:));
end
for i=1:prod(bank.n)
    [a,b,c,d] = ind2sub(bank.n,i);
    L = [bank.length(a);bank.length(b)];
    t = [bank.angle(c);bank.angle(d)];
    [x,u] = wbr14_point(L,t,p);
    m = wbr14_linear(x,u,p);
    for j=1:numel(design)
        g = wbr14_gain(m,design{j},false);
        K(:,i,j) = g(:);
    end
end
t = (0:1499)*p.dt;
n = numel(t);
test = struct('name',"screen",'x',zeros(14,1),'time',t,'speed',zeros(1,n), ...
    'yaw',zeros(1,n),'command',zeros(1,n),'height',zeros(2,n),'load',zeros(7,n));
s = repmat(test,1,4);
for i=1:4
    base = .18+.022*i;
    s(i).x(13) = base;
    s(i).height(1,:) = base;
    s(i).command(:) = base;
end
s(1).x([5 7 9 11]) = [.055;-.025;-.028;-.034];
s(2).speed(t>.07 & t<.94) = .75;
s(2).yaw(t>.27 & t<.69) = -.55;
s(3).height = [s(3).height(1,:)+.012*(1-cos(5*t));.06*sin(5*t)];
s(3).command = s(3).height(1,:);
s(3).speed(t>.055 & t<.78) = -.85;
s(4).load(6,t>.12 & t<.24) = -5;
s(4).load(7,t>.14 & t<.20) = 36;
penalty = zeros(size(ws,1),16);
firstPass = zeros(size(ws,1),8);
for j=1:size(ws,1)
    bank.K = cat(3,K(:,:,1),K(:,:,j));
    for k=1:2
        actual=p;
        actual.roll = p.roll*(.65+.70*(k-1));
        actual.delay = k-1;
        for i=1:numel(s)
            r = wbr14_sim(actual,bank,s(i),"Full");
            z = wbr14_sim(actual,bank,s(i),"Stock14");
            slot = i+4*(k-1);
            firstPass(j,slot) = task(r,5);
            penalty(j,slot) = firstPass(j,slot)+(r.pitchRMSdeg/.30)^2;
            penalty(j,slot+8) = task(z,18)+(z.pitchRMSdeg/.30)^2;
        end
    end
end
assert(all(isfinite(penalty(1,:)) & penalty(1,:)>0));
ratio = penalty./penalty(1,:);
avg=mean(ratio,2); worst=max(ratio,[],2); score=.65*avg+.35*worst;
[~,idx] = min(score);
tuned = design{idx};
old = firstPass./firstPass(1,:);
diagnostic = .65*mean(old,2)+.35*max(old,[],2);
report = array2table([ws avg worst score diagnostic penalty], ...
    'VariableNames',[linear.Properties.VariableNames(1:7) {'Qpitch','meanRel','maxRel','score','trimOnlyScore'} ...
    cellstr(compose('case%d',1:16))]);
report = sortrows(report,'score');
disp(report(1:4,1:11));
end

function v = task(r,h)
v = r.cost+(r.heightRMSmm/h)^2+r.rollRMSdeg^2 + ...
    .01*(r.hipSatMs+r.wheelSatMs+r.outsideLengthMs+r.outsideAngleMs);
end
