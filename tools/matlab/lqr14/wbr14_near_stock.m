function r=wbr14_near_stock(calibration,incident)
% 基于 10+4 的离线十四态增量反馈初值。只读日志，没有实车开关或量产增益导出。
% 10+4 实际运动用于标定交叉项的量级，14 态事件仅用于检查，不改变参数。
p=wbr14_config();
folder=fullfile(p.out,'stock_cost');
if nargin==0
    logs=fullfile(p.out,'..','..','..','日志与交接包_jetson');
    calibration=fullfile(logs,'20261226_5800H_LQR14_R3_实车旁路','ride1-complete.csv');
    incident=fullfile(logs,'20261226_5800H_LQR14_R3_三档实车','normal-318.csv');
else
    assert(nargin==2,'请同时提供原车旁路和实车事件两份日志');
end
if ~isfile(fullfile(folder,'stock_cost.mat')),wbr14_stock_cost();end
cost=load(fullfile(folder,'stock_cost.mat'));
assert(strcmp(cost.id,p.gainID) && cost.factor==10000);
[old,train]=wbr14_stock_frames(calibration);
assert(height(old)==37968 && height(unique(old(:,{'segment'})))==1 && ...
    all(diff(old.slot)==1) && max(abs(train.residual),[],'all')<1e-4);
assert(~ismember('active14',old.Properties.VariableNames) || ~any(old.active14));
% 唯一的尺度约定：交叉项 RMS 不大于原输出相邻 1 ms 变化量 RMS，且不放大交叉项。
% 这是保守的输出偏差预算，不是从日志识别出的物理常数或动力学稳定性证明。
reference=channels(train.old);
proposed=channels(train.cross);
scale=ones(4,1);budget=scale;original=scale;
for i=1:4
    budget(i)=sqrt(mean(diff(reference{i},1,2).^2,'all'));
    original(i)=sqrt(mean(proposed{i}.^2,'all'));
    scale(i)=min(1,budget(i)/max(eps,original(i)));
end
weights=table(["wheel";"swing";"axial_common";"axial_differential"],budget,original,scale,...
    'VariableNames',{'group','stockStepRMS','crossRMS','ratio'});
r=struct('id',"near-stock-14-v1",'cost',cost,'weights',weights,'K4',p.K4,'poly',p.poly, ...
    'config',p,'bank',cost.bank);
r.cost=rmfield(r.cost,'bank');
% 四维网格只保存双向交叉项。主块在运行点按老表计算，避免另一次近似。
K=reshape(cost.bank.K,6,14,[]);
K(1:4,1:10,:)=0;K(5:6,11:14,:)=0;
K(1:2,11:14,:)=scale(1)*K(1:2,11:14,:);
K(3:4,11:14,:)=scale(2)*K(3:4,11:14,:);
common=.5*scale(3)*(K(5,:,:)+K(6,:,:));
difference=.5*scale(4)*(K(5,:,:)-K(6,:,:));
K(5,:,:)=common+difference;K(6,:,:)=common-difference;
assert(max(abs(K(5:6,1:10,:)),[],'all')>0 && max(abs(K(1:4,11:14,:)),[],'all')>0);
r.bank.K=reshape(K,84,[]);
r.bank=rmfield(r.bank,{'rho','weights'});
[test,probe]=wbr14_stock_frames(incident);
assert(height(test)==318 && all(test.active14==1) && all(diff(test.slot)==1));
assert(max(abs(probe.residual),[],'all')<1e-4);
% 回放须与固定增益表及独立分项合成逐拍一致。
A=verify(old,train,r);B=verify(test,probe,r);
check=[A;B];disp(weights);disp(check);
writetable(weights,fullfile(folder,'increment_weights.csv'));
writetable(check,fullfile(folder,'replay_near_stock.csv'));
% 用单独的回放文件复核补偿、VMC 以及髋电机限幅，不导出板端格式。
write_trace(train,fullfile(folder,'stock_input.csv'));
write_trace(probe,fullfile(folder,'incident_input.csv'));
save(fullfile(folder,'near_stock_14_v1.mat'),'r');
end

function write_trace(s,path)
writematrix([s.raw;s.coupled;s.cross;s.residual;s.e]',path);
end

function v=channels(u)
v={u(1:2,:),u(3:4,:),.5*(u(5,:)+u(6,:)),.5*(u(5,:)-u(6,:))};
end

function out=verify(t,s,r)
a=r.weights.ratio;
xs=channels(s.cross);
inc=[a(1)*xs{1};a(2)*xs{2};a(3)*xs{3}+a(4)*xs{4};a(3)*xs{3}-a(4)*xs{4}];
lens=[t.length_l,t.length_r]';angles=[t.theta_l,t.theta_r]';
replay=s.raw;
last=[-1;-1];
for k=1:height(t)
    z=max(.15,min(.31,lens(:,k)));
    if any(abs(last-z)>.0005), last=z;end
    K0=wbr14_legacy(last,r.config);
    gain=wbr14_near_stock_gain(r,lens(:,k),angles(:,k),last);
    assert(isequal(gain(5:6,11:14),r.K4) && isequal(gain(1:4,1:10),K0(1:4,1:10)));
    replay(:,k)=s.raw(:,k)-(gain-K0)*s.e(:,k);
end
assert(max(abs(replay-s.raw-inc),[],'all')<1e-8);
floor=max(0,-10-min(replay(5:6,:),[],1));
F=replay(5:6,:)+floor;
out=table(height(t),max(abs(F),[],'all'),sqrt(mean((F-s.old(5:6,:)).^2,'all')), ...
    nnz(any(abs(replay(1:2,:))>=r.config.wheelLimit,1)),nnz(floor>0), ...
    'VariableNames',{'frames','peakAxialN','axialRMSdeltaN','wheelLimitTicks','floorTicks'});
end
