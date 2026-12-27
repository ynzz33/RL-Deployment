function report = wbr14_j2_heading_test()
% 独立离线复核。只写 02_偏航，不调用共享回放或批量试验入口。
[p,bank,folder,X,starts,keys] = wbr14_j2_data();
out = fullfile(folder,'02_偏航');
if ~isfolder(out), mkdir(out); end
c = struct('yawGain',.6,'yawRate',1);
check_edges(c);
counts = check_frames(X,starts,keys,c,bank,p);
disp(counts);
writetable(counts,fullfile(out,'frames.csv'));

% 组内零基，覆盖五组中所有持续至少半秒且有驾驶前拍的双回中。
events = readtable(fullfile(folder,'..','20261227_5800H_LQR14_联合低权重',...
    '实车反馈与驻车复核','paired-parking.csv'),'TextType','string');
events = events(ismember(extractBefore(events.id,2),keys) & events.startIndex>0 & events.ticks>=500,:);
rows = cell(height(events)*7,1);
j = 0;
for k = 1:height(events)
    ev = events(k,:);
    g = find(keys==extractBefore(ev.id,2));
    ix = starts(g)+(ev.startIndex:ev.endIndex);
    assert(ix(end)<starts(g+1) && numel(ix)==ev.ticks);
    Y = X(:,ix);
    before = X(:,ix(1)-1);
    assert(any(before([16 18])~=0) && all(Y([16 18],:)==0,'all'));
    yaw = rad2deg(unwrap(Y(3,:))-Y(3,1));
    j = j+1;
    rows{j} = metrics(ev.id,"J1",0,Y,yaw,0,0);
    for delay = [0 6]
        for mode = ["Zero" "Capture025" "Capture1"]
            c.yawRate = .25;
            if mode=="Capture1", c.yawRate = 1; end
            [yaw,da,dh] = propagate(Y,before,bank,p,delay,mode,c);
            j = j+1;
            rows{j} = metrics(ev.id,mode,delay,Y,yaw,da,dh);
        end
    end
end
report = vertcat(rows{:});
writetable(report,fullfile(out,'heading.csv'));
disp(report(ismember(report.event,["E05" "E09" "C07"]) & report.hipDelayMs==0,:));
end

function check_edges(c)
% 合成用例同时检查方向对称、±pi、松转向不停驶、直行停车、重启与状态清空。
for signYaw = [-1 1]
    row = zeros(47,1);
    row(16) = .4;
    row(18) = signYaw;
    row([3 17]) = signYaw*(pi-.01);
    [a,r,h] = wbr14_j2_heading(row,[],c);
    assert(~h.yawCaptured && r==row(18));
    row([3 17]) = signYaw*(-pi+.01);
    [b,r,h] = wbr14_j2_heading(row,h,c);
    assert(abs(b-a-.02*signYaw)<1e-12 && r==row(18));
    row(18) = 0;
    row(4) = signYaw*1.049;
    [a,r,h] = wbr14_j2_heading(row,h,c);
    assert(h.yawCaptured && abs(a-b)<1e-12 && abs(r+c.yawRate*row(4))<1e-12);
    row(3) = signYaw*(pi-.02);
    row(4) = 0;
    [b,r,h] = wbr14_j2_heading(row,h,c);
    assert(a==b && abs(r-.03*signYaw*c.yawGain)<1e-12);
    row(16) = 0;
    [a,r,h] = wbr14_j2_heading(row,h,c);
    assert(abs(a-row(3))<1e-12 && abs(r)<1e-12);
    row(16) = -.4;
    [b,r,h] = wbr14_j2_heading(row,h,c);
    assert(h.yawCaptured && b==a && abs(r)<1e-12);
    [b,r,h] = wbr14_j2_heading(row,[],c);
    assert(~h.yawCaptured && b==row(17) && r==0);
end
end

function t = check_frames(X,starts,keys,c,bank,p)
counts = zeros(numel(keys),10);
zero = wbr14_j2_options("Zero");
for g = 1:numel(keys)
    h = [];
    for k = starts(g):starts(g+1)-1
        row = X(:,k);
        prev = h;
        [a,r,h] = wbr14_j2_heading(row,h,c);
        assert(isfinite(a) && isfinite(r));
        err = atan2(sin(row(3)-a),cos(row(3)-a));
        if row(18)~=0
            assert(~h.yawCaptured && abs(err)<1e-10 && r==row(18));
            counts(g,1) = counts(g,1)+1;
        elseif isempty(prev)
            assert(~h.yawCaptured && a==row(17) && r==0);
        elseif prev.turning || (prev.moving && row(16)==0)
            assert(h.yawCaptured && abs(err)<1e-10 && abs(r+c.yawRate*row(4))<1e-10);
            idx = 2+double(~prev.turning);
            counts(g,idx) = counts(g,idx)+1;
        elseif prev.yawCaptured
            assert(h.yawCaptured && a==prev.yaw);
            counts(g,4) = counts(g,4)+double(~prev.moving && row(16)~=0);
        else
            assert(a==row(17) && r==0);
        end
        counts(g,5) = counts(g,5)+1;
        K = wbr14_lookup(bank,row(29:30),row([5 7]),1);
        [~,z0,hip0,~,d] = wbr14_j2_step(row,K,zero,[],p);
        [z,hip,flags,scale] = command(row,K,p,a,r);
        assert(all(isfinite([z;hip])) && max(abs(z(1:2)))<=p.wheelLimit && max(abs(hip))<=p.hipLimit);
        change = abs([z(1:2)-z0(1:2);hip-hip0]);
        if ~h.yawCaptured, assert(max(change)<1e-9); end
        counts(g,6:8) = counts(g,6:8)+[d(8) flags(1) scale<1];
        counts(g,9:10) = max(counts(g,9:10),[max(change(1:2)) max(change(3:6))]);
    end
end
t = array2table(counts,'VariableNames',{'turnTicks','turnRelease','driveStop','restart','ticks',...
    'zeroWheelSat','candidateWheelSat','budgetScaled','wheelDeltaNm','hipDeltaNm'});
t.group = keys';
end

function [yaw,da,dh] = propagate(Y,before,bank,p,delay,mode,c)
% 同 wbr14_j2_local 的时变残差传播。只改变偏航，纵向统一用 Zero。
n = size(Y,2);
yaw = zeros(1,n);
history = zeros(6,n);
delta = zeros(14,1);
lp = zeros(4,1);
ii = [4 10 12 14];
da = 0;
dh = 0;
[~,~,h] = wbr14_j2_heading(before,[],c);
j1 = wbr14_j2_options("J1");
for i = 1:n
    row = Y(:,i);
    K = wbr14_lookup(bank,row(29:30),row([5 7]),1);
    [raw,u] = wbr14_j2_step(row,K,j1,[],p);
    assert(max(abs(raw-row(49:54)))<1e-4);
    if mod(i-1,20)==0
        m = wbr14_linear(row(1:14),u,p);
    end
    lp = lp+[.6;.6;.01;.30].*(delta(ii)-lp);
    obs = delta;
    obs(ii) = lp;
    if row(15)==0, obs(1) = 0; end
    row(1:14) = row(1:14)+obs;
    yaw(i) = row(3);
    a = row(17);
    r = row(18);
    if mode~="Zero"
        [a,r,h] = wbr14_j2_heading(row,h,c);
        assert(h.yawCaptured);
    end
    [z,~,flags] = command(row,K,p,a,r);
    assert(~flags(2),'髋限幅需还原实际作用量');
    history(:,i) = z-u;
    du = history(:,i);
    if i<=delay
        du(3:6) = 0;
    else
        du(3:6) = history(3:6,i-delay);
    end
    delta = m.Ad*delta+m.Bd*du;
    da = max(da,max(abs(delta([5 7 9 11]))));
    dh = max(dh,abs(delta(13)));
    assert(all(isfinite(delta)) && da<=.15 && dh<=.05,'超出局部模型适用区间');
end
yaw = rad2deg(unwrap(yaw)-yaw(1));
end

function [z,hip,flags,scale] = command(row,K,p,a,r)
% 独立模拟对接点，目标位移始终为零，沿用 J1 偏航预算与原物理限幅。
goal = row(15:28);
goal(1) = 0;
goal(3:4) = [a;r];
e = row(1:14)-goal;
angle = atan2(sin(e(3)),cos(e(3)));
ratio = (K(1,3)-K(2,3))/(K(1,4)-K(2,4));
scale = min(1,row(33)/max(eps,abs(r-ratio*angle)));
e(3) = scale*angle;
e(4) = row(4)-scale*r;
cmd = -K*e;
cmd(5:6) = cmd(5:6)+row(31:32);
[z,hip,flags] = wbr14_j2_allocate(cmd,reshape(row(36:47),4,3),p,false);
end

function t = metrics(event,mode,hipDelayMs,Y,yaw,da,dh)
% 回摆按沿松杆角速度方向达到最大偏转后，至区间内反向极值的距离计算。
directed = sign(Y(4,1))*yaw;
[peak,i] = max(directed);
t = table(event,mode,hipDelayMs,numel(yaw),Y(4,1),rad2deg(Y(3,1)-Y(17,1)),...
    max(yaw)-min(yaw),yaw(end),peak,peak-min(directed(i:end)),da,dh,...
    'VariableNames',{'event','mode','hipDelayMs','ticks','startRate','oldErrorDeg',...
    'spanDeg','endDeg','forwardPeakDeg','returnDeg','maxAngleDeltaRad','maxHeightDeltaM'});
end
