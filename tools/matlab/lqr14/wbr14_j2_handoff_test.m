function report=wbr14_j2_handoff_test(mode)
if nargin<1,mode="Merged";end
% 无写盘。固定反馈逐拍对照 + 人工切换事件，不运行原状态机或闭环对象。
[p,bank,folder,X,starts,keys]=wbr14_j2_data();
groups=jsondecode(fileread(fullfile(folder,'groups.json')));
events=readtable(fullfile(folder,'..','20261227_5800H_LQR14_联合低权重', ...
    '实车反馈与驻车复核','paired-parking.csv'),'TextType','string');
f=struct('route',"Normal",'valid',true,'session',"dc52448aacc44f359535648d88a5c707", ...
    'generation',groups(1).gen,'landed',false,'rlHandover',false);
synthetic(X(:,1),bank,p,f,mode);

% 对照组每段手工清空 J2。适配组跨段传递 h，依靠会话和 generation 断开。
c=wbr14_j2_options(mode);
h=[];rows=cell(numel(keys),1);
for i=1:numel(keys)
    key=keys(i);first=starts(i);n=starts(i+1)-first;
    assert(key==groups(i).name && n==groups(i).count);
    if key=="B",f.session="60854aa41a4a46c6820c1bea33697295";end
    f.generation=groups(i).gen;
    entry=events(events.id==key+"01",:);
    assert(height(entry)==1 && entry.kind=="entry" && entry.startIndex==0);
    m=entry.endIndex+1;
    assert(m==entry.ticks && all(X([16 18],first:first+m-1)==0,'all'));
    s=[];trace=zeros(11,n);peak=0;
    for j=1:n
        r=X(:,first+j-1);
        K=wbr14_lookup(bank,r(29:30),r([5 7]),1);
        [u0,z0,b0,s,d0]=wbr14_j2_step(r,K,c,s,p);
        [u,z,b,h,d]=wbr14_j2_handoff(r,K,c,h,p,f);
        assert(isequal([u;z;b;d],[u0;z0;b0;d0]) && all(isfinite([u;z;b;d])));
        assert(max(abs(z(1:2)))<=p.wheelLimit && max(abs(b))<=p.hipLimit);
        if j==1
            assert(all(d([1 2 3 5])==0) && ~h.step.travelled);
            peak=max(abs(u-r(49:54)));
            assert(peak<1e-4);
        end
        trace(:,j)=d;
    end
    assert(isequal(h.step,s) && ~any(trace(1:2,1:m),'all'));
    pitch=rad2deg(X(9,first));
    if any(key==["P","B","D"]),assert(abs(pitch-19)<1);end
    rows{i}=table(key,f.generation,n,X(62,first),pitch,m,peak,nnz(trace(8,1:m)), ...
        nnz(trace(1,:)),nnz(trace(2,:)),'VariableNames',{'group','generation','ticks', ...
        'firstTick','pitchDeg','entryTicks','firstMaxRawDiff','entryWheelSat','lockTicks','yawTicks'});
end
report=vertcat(rows{:});
fprintf('%s: %d NORMAL ticks matched independent segment resets.\n',c.name,sum(report.ticks));
end

function synthetic(r,bank,p,f,mode)
% P 首拍实测姿态上注入旧参考和旧位置。只合成交接事件，不模拟飞行受力。
r([1 15 17 34])=[.72;-2;2.4;80];
K=wbr14_lookup(bank,r(29:30),r([5 7]),1);
c=wbr14_j2_options(mode);
% 先让真实 J2 逻辑捕获一个与新会话无关的停车点及航向。
stop=r;stop([1 2 4 5 7 16 18])=0;stop(3)=2;stop(34)=-10;
turn=stop;turn(18)=1;
Ks=wbr14_lookup(bank,stop(29:30),stop([5 7]),1);
[~,~,~,old]=wbr14_j2_handoff(turn,Ks,c,[],p,f);
[~,~,~,old]=wbr14_j2_handoff(stop,Ks,c,old,p,f);
assert(old.step.locked && old.step.travelState.origin==-10);
assert(old.step.yawCaptured && old.step.headingState.yaw==2);
% 包括未选中 NORMAL 时的连续空拍、故障退出与有输出的 RL 回切。
for route=["Fallen","Inverted","Flight","Jump","Stair","WithdrawWait","Failed", ...
        "Observe","Compensation","Rl","Idle","Normal"]
    g=f;g.route=route;g.valid=route~="Normal"; % 最后一项为 NORMAL 输入无效
    h=old;
    for j=1:2
        [u,z,b,h,d]=wbr14_j2_handoff([],[],c,h,p,g);
        assert(isempty(u) && isempty(z) && isempty(b) && isempty(h) && isempty(d));
    end
    g=f;g.landed=route=="Flight";g.rlHandover=route=="Rl";
    check_entry(r,K,c,h,p,g);
end
% 非 NORMAL 拍在稀疏记录中缺失时，单独验证每个可观察边界。
g=f;g.landed=true;h=check_entry(r,K,c,old,p,g);
% 落地次拍恢复本段位移积分和航向误差。外部两个旧目标仍故意保留。
next=r;next(1)=.003;next(3)=r(3)+.01;g.landed=false;
[~,~,~,h,d]=wbr14_j2_handoff(next,K,c,h,p,g);
assert(d(3)==next(1) && abs(d(5)-.01)<1e-12 && ~h.step.travelled);
g=f;g.rlHandover=true;check_entry(r,K,c,old,p,g);
for route=["Fallen","Flight"]
    g.route=route;
    [u,~,~,h]=wbr14_j2_handoff([],[],c,old,p,g);
    assert(isempty(u) && isempty(h)); % RL 回切不能覆盖原过程选路
end
g=f;g.session="next";check_entry(r,K,c,old,p,g);
g=f;g.generation=f.generation+1;check_entry(r,K,c,old,p,g);
drive=r;drive(16)=.4;drive(18)=-.3;
h=check_entry(drive,K,c,old,p,g);
assert(h.step.travelled && ~h.step.locked);
% 回中重捕获，随后位置和航向必须保留，不能每拍误清空。
stop(34)=42;stop(3)=pi-.01;
[~,~,~,h,d]=wbr14_j2_handoff(stop,Ks,c,h,p,g);
assert(all(d(1:2)==1) && d(3)==0 && abs(d(5))<1e-12 && h.step.origin==42);
stop(34)=42.02;stop(3)=-pi+.01;
[~,~,~,h,d]=wbr14_j2_handoff(stop,Ks,c,h,p,g);
assert(abs(d(3)-.02)<1e-12 && abs(d(5)-.02)<1e-12);
[~,~,~,h]=wbr14_j2_handoff(turn,Ks,c,h,p,g);
assert(~h.step.locked && ~h.step.yawCaptured);
% 延迟锁航向分支，在尚差一拍时打断，再投入不可继承 quiet。
c=wbr14_j2_options("Combined");
[~,~,~,h]=wbr14_j2_handoff(turn,Ks,c,[],p,f);
for j=1:29
    [~,~,~,h]=wbr14_j2_handoff(stop,Ks,c,h,p,f);
end
assert(h.step.quiet==29 && ~h.step.yawCaptured && h.step.locked);
h=check_entry(r,K,c,h,p,g);
assert(~h.step.turning && h.step.quiet==0 && ~h.step.yawCaptured);
fprintf('Synthetic route, re-entry, recapture and yaw history checks passed.\n');
end

function h=check_entry(r,K,c,h,p,f)
% 与只保留本拍物理量、杆量并从空历史开始的计算逐项比较。
[u,z,b,h,d]=wbr14_j2_handoff(r,K,c,h,p,f);
r([1 15])=0;r(17)=r(3);
[u0,z0,b0,s,d0]=wbr14_j2_step(r,K,c,[],p);
assert(isequal([u;z;b;d],[u0;z0;b0;d0]) && isequal(h.step,s) && h.yaw==r(3));
assert(d(3)==0 && d(5)==0);
end
