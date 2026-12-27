function [p,bank,option,base,out] = wbr14_stop_config()
% 离线零速指令研究。读取已确认的二轮候选；不包含实车故障/失能处置。
p=wbr14_config();
folder=fullfile(p.out,'follow');
d=load(fullfile(p.out,'results.mat'),'bank','config');
d.config.out=p.out;
assert(isequaln(d.config,p),'配置已变化，请重新核对前两轮结果');
s=load(fullfile(folder,'stage2bank.mat'),'C','ramp');
base=s.ramp; bank=s.C;
bank.K=d.bank.K; bank.K(:,:,4)=s.C.K;
assert(isequal(bank.n,d.bank.n) && p.roll==bank.roll && ...
    isequal(bank.length,d.bank.length) && isequal(bank.angle,d.bank.angle));
% 只用二轮 0.19、0.24、0.29 m 的标称稳态作先验，不从验证集回填。
f=readtable(fullfile(folder,'park_table.csv'));
assert(max(abs(f.rampHeight-[.19;.24;.29]))<1e-10);
cfg=struct('start',1,'heightRef',f.refM,'gain',1,'integral',.8, ...
    'correction',.25,'capture',.10,'extend',false,'lockSpeed',.10,'lockWait',0, ...
    'holdVel',1,'cap',1.06,'speedGain',1, ...
    'swing',.38,'look',.025,'pitch',.010,'blend',0,'torque',.98,'rise',0, ...
    'braking',true,'parking',true);
option=base;option.stop=cfg;
out=fullfile(p.out,'stop');
if ~isfolder(out),mkdir(out);end
end
