function r=wbr14_shadow_review(csvPath,bankPath)
% 离线读取旁路 CSV。不访问设备。只比较同一状态下的输出，不能推断新闭环的停车距离。
if nargin<2
    p=wbr14_config();bankPath=fullfile(p.out,'stop','shadow','r3.bin');
end
[~,~,order]=computer;assert(order=='L');
f=fopen(bankPath,'rb','ieee-le');assert(f>=0,'找不到旁路增益表');
closeFile=onCleanup(@() fclose(f));
magic=char(fread(f,8,'uint8')');
n=fread(f,1,'uint32');id=fread(f,1,'uint32');
bytes=fread(f,inf,'*uint8');
assert(strcmp(magic,'WL14R301') && n==45+2*84*6561 && numel(bytes)==8*n);
crc=java.util.zip.CRC32();crc.update(typecast(bytes,'int8'));
assert(crc.getValue()==id,'增益表校验失败');
params=typecast(bytes(1:24),'double');
clear closeFile
opts=detectImportOptions(csvPath,'Delimiter',',','VariableNamingRule','preserve');
opts=setvartype(opts,opts.VariableNames,'double');
opts=setvartype(opts,'bank_crc32','string');
opts=setvartype(opts,{'now_ns','wheel0_rx_ns','wheel1_rx_ns'},'int64');
opts.ImportErrorRule='error';
t=readtable(csvPath,opts);
assert(~isempty(t),'CSV 中没有通过 NORMAL 筛选的有效记录');
assert(all(strcmpi(t.bank_crc32,dec2hex(id,8))),'日志与增益表身份不一致');
assert(all(ismember(t.phase,0:3)) && all(isfinite(t.brake_mix)),'阶段编号或行尾异常');
same=diff(t.segment)==0;
assert(all(diff(t.segment)>=0) && all(~same | (diff(t.slot)==1 & diff(t.tick)==1 ...
    & diff(t.generation)==0 & diff(t.now_ns)>0)),'连续段内存在断拍或时间回退');
r.id=dec2hex(id,8);r.rows=height(t);r.segments=numel(unique(t.segment));
r.invalid=nnz(t.phase==0);r.outside=nnz(t.outside_grid~=0);
r.limits=[nnz(t.force_floor) nnz(t.wheel_limited) nnz(t.hip_limited)];
% 实车复核与反馈一致：查表取端点，不丢弃低/高腿及角度出表的有效测量。
% 另记各类越域，允许重叠。该策略不改变离线候选筛选的模型有效域。
ok=t.phase~=0;
assert(any(ok),'没有有效旁路记录');
r.valid=nnz(ok);
r.inGrid=nnz(ok & ~t.outside_grid);
r.belowLength=nnz(ok & min(t.length_l,t.length_r)<.15);
r.aboveLength=nnz(ok & max(t.length_l,t.length_r)>.31);
r.aboveAngle=nnz(ok & max(abs(t.theta_l),abs(t.theta_r))>.4);
r.phaseCounts=[nnz(t.phase==1 & ok) nnz(t.phase==2 & ok) nnz(t.phase==3 & ok)];
% 先复算两侧 VMC 正负号及补偿叠加。与正式浮点路径比较时允许单精度舍入。
mapF=t{ok,["force_map0" "force_map1" "force_map2" "force_map3"]};
mapT=t{ok,["torque_map0" "torque_map1" "torque_map2" "torque_map3"]};
comp=t{ok,["spring0" "spring1" "spring2" "spring3"]}+t{ok,["gravity0" "gravity1" "gravity2" "gravity3"]};
terms={["w_l" "w_r"],"hip"+string(0:3),["tp_l" "tp_r"],["f_l" "f_r"]};
name=["wheel_Nm";"hip_Nm";"swing_Nm";"axial_N"];
values=zeros(4,4);r.mapErrorNm=zeros(1,2);
for i=1:4
    base=t{ok,"base_"+terms{i}};next=t{ok,"r3_"+terms{i}};
    assert(all(isfinite([base next]),'all'));
    values(i,:)=[max(abs(base),[],'all') max(abs(next),[],'all') ...
        max(abs(next-base),[],'all') sqrt(mean((next-base).^2,'all'))];
end
for j=1:2
    label=["base_" "r3_"];prefix=label(j);
    F=t{ok,prefix+terms{4}};Tp=t{ok,prefix+terms{3}};
    raw=mapF.*F(:,[1 1 2 2])+mapT.*Tp(:,[1 1 2 2])+comp;
    bounded=max(-params(3),min(params(3),raw));
    r.mapErrorNm(j)=max(abs(bounded-t{ok,prefix+terms{2}}),[],'all');
end
r.control=table(name,values(:,1),values(:,2),values(:,3),values(:,4), ...
    'VariableNames',{'channel','jointPeak','r3Peak','maxAbsDelta','rmsDelta'});
timing=t{:,["copy_ns" "queue_ns" "step_ns"]}/1000;
assert(all(isfinite(timing) & timing>=0,'all'));
timing=sort(timing,1);
r.us=array2table(timing(ceil([.5 .99 1]*height(t)),:), ...
    'VariableNames',{'copy','queue','compute'},'RowNames',{'p50','p99','max'});
% 比较两种相对位移代理量。保留端点增益对应的真实测量，不跨断拍、重置和解锁。
held=ok & t.phase==3;
start=find(held & [true;~held(1:end-1) | ~same]);
last=find(held & [~held(2:end) | ~same;true]);
assert(numel(start)==numel(last));
r.holds=table;
if ~isempty(start)
    theta=[t.theta_l t.theta_r];
    cfg=wbr14_config();
    pos=mean(cfg.r*([t.wheel_position_l t.wheel_position_r]-theta-2*t.pitch) ...
        -[t.length_l t.length_r].*sin(theta),2);
    % relative_m 是本拍末积分，减去本拍增量后再与本拍轮角对齐。
    integrated=t.relative_m-params(1)*t.v;
    wheelMm=1000*(pos(last)-pos(start));
    speedMm=1000*(integrated(last)-integrated(start));
    r.holds=table(t.segment(start),t.slot(start),t.slot(last),double(t.now_ns(last)-t.now_ns(start))*1e-9, ...
        wheelMm,speedMm,wheelMm-speedMm,'VariableNames',{'segment','firstSlot','lastSlot', ...
        'durationS','wheelMm','speedMm','differenceMm'});
end
fprintf('R3 %s rows=%d valid=%d in_grid=%d invalid=%d outside=%d segments=%d\n', ...
    r.id,r.rows,r.valid,r.inGrid,r.invalid,r.outside,r.segments);
fprintf('VMC max abs error (Nm), stock %.5g, R3 %.5g\n',r.mapErrorNm);
disp(r.control);disp(r.us);
end
