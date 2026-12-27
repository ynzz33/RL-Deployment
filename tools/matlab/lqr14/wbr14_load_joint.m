function r=wbr14_load_joint(tag)
% 读取指定联合表及其设计参数。现车参数由 wbr14_config 单独给出。
if nargin<1,tag='joint_0.7_3_0.01_0.4';end
p=wbr14_config();
r=load(fullfile(p.out,'joint',[char(tag) '.mat']),'p','c','bank','s');
r.p.out=p.out;
r.c.out=p.out;
if strcmp(tag,'joint_0.7_3_0.01_0.4') && r.p.r==.0525
    % DB35614C 设计时的轮半径。保留历史对象，不将其误标为现车。
    p.r=.0525;
    p.mu=p.mw+p.Iw/p.r^2;
    assert(isequal(r.s,[.7 3 .01 .4]));
    v=[p.dt;p.wheelLimit;p.hipLimit;r.bank.K(:)];
    check=java.util.zip.CRC32;check.update(typecast(v,'int8'));
    assert(check.getValue()==hex2dec('DB35614C'));
end
assert(isequaln(r.p,p) && isequal(size(r.bank.K),[84 6561]) && all(isfinite(r.bank.K),'all'));
end
