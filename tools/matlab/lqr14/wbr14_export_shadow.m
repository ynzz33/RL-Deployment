function report=wbr14_export_shadow()
% 仅生成桌面旁路对照数据。运行前完成 run_lqr14_stop('design')。
% 表只含行驶、制动两页。每个网格点按 MATLAB 的 K(:) 顺序存 6×14。
[p,b,~,base,out]=wbr14_stop_config();
d=load(fullfile(out,'candidate.mat'),'p','bank','option','base');
d.p.out=p.out;
assert(isequaln(d.p,p) && isequaln(base,d.base) && isequal(d.bank.K(:,:,4),b.K(:,:,4)));
o=d.option; c=o.stop;
assert(c.start==1 && c.bankPage==6 && c.braking && c.parking && c.extend);
assert(~isfield(c,'encoder') || ~c.encoder);
assert(o.move==1 && o.lead==0 && o.angle==1 && o.park==1 && ~isfield(o,'parkFit'));
assert(p.dt==.001 && p.roll==.45 && abs(p.mb+2*(p.ml+p.mw)-24.650)<1e-10);
assert(isequal(d.bank.length,.15:.02:.31) && isequal(d.bank.angle,-.4:.1:.4));
assert(isequal(d.bank.n,[9 9 9 9]) && isequal(size(d.bank.K),[84 6561 6]));
assert(isequal([c.pitchQ c.pitchRateQ c.rollQ c.rollRateQ],[8 4 8 2]));
% 文件头、参数布局和校验在 src/control/lqr/lqr14_shadow.cpp 中成对定义。
params=[p.dt p.wheelLimit p.hipLimit o.support o.common o.diff o.window o.brake o.lag o.taper ...
    c.gain c.integral c.correction c.capture c.lockSpeed c.lockWait c.holdVel ...
    c.cap c.speedGain c.swing c.look c.pitch c.blend c.torque c.rise c.heightRef(:)' d.bank.F(:)'];
assert(numel(params)==45);
pages=d.bank.K(:,:,[4 6]); payload=[params(:);pages(:)];
assert(all(isfinite(payload)));
[~,~,endian]=computer; assert(endian=='L','需要小端导出机');
crc=java.util.zip.CRC32();
crc.update(typecast(payload,'int8'));
id=uint32(crc.getValue());
folder=fullfile(out,'shadow');
if ~isfolder(folder),mkdir(folder);end
f=beginFile(folder,'r3.bin');
closeFile=onCleanup(@() fclose(f));
put(f,'WL14R301','uint8');
put(f,[uint32(numel(payload)) id],'uint32');
put(f,payload,'double');
clear closeFile
fprintf('R3 shadow bank CRC32 %08X, %d bytes\n',id,16+8*numel(payload));

% 独立段均从空记忆开始，不向 C++ 提供目标增益或参考误差当作输入。
cases=wbr14_cases(p);
trial=num2cell(cases);plants=repmat({p},size(trial));
more=[.205 1 0;.235 -1 0;.275 -3 -1;.235 3 1;.235 0 0;.275 -.20 0;.235 1.4 0];
for j=1:size(more,1)
    [t,k,a]=wbr14_stop_test(p,more(j,1),more(j,2),5,more(j,3));
    t.name="extra"+j;
    if j==5
        t.speedError=.01+.008*sin(2*pi*4*t.time);
        t.load(1,600:689)=35;t.load(6,600:689)=3;
    elseif j==6
        t.speed(1:2500)=0;
        t.speed(k+180:k+980)=.45;
    elseif j==7
        t.yaw(k-850:k-1)=1.1;
        t.speed(k+2250:k+3000)=-.50;
    end
    trial{end+1}=t;plants{end+1}=a; %#ok<AGROW>
end
f=beginFile(folder,'vectors.bin');
closeFile=onCleanup(@() fclose(f));
put(f,'WL14T001','uint8');
put(f,[id uint32(numel(trial)) uint32(58)],'uint32');
rows=cell(numel(trial),1);
for i=1:numel(trial)
    t=trial{i};a=plants{i};
    [r,tr]=wbr14_sim(a,d.bank,t,"StockQR",2,o);
    assert(r.status=="ok" && r.outsideLengthMs+r.outsideAngleMs==0,"越过验证表域 "+t.name);
    input=snapshot(t,tr,a);
    wheels=max(-p.wheelLimit,min(p.wheelLimit,tr.req(1:2,:)));
    record=[input;tr.req;wheels;tr.hip;tr.stop];
    assert(size(record,1)==58 && all(isfinite(record(1:51,:)),'all'));
    assert(all(isnan(tr.stop(:,t.speed~=0)),'all') && all(isfinite(tr.stop(:,t.speed==0)),'all'));
    put(f,numel(t.time),'uint32');
    put(f,record,'double');
    rows{i}=table(i,t.name,numel(t.time),nnz(tr.stop(1,:)==1),nnz(t.speed), ...
        'VariableNames',{'segment','name','ticks','locked','drive'});
end
clear closeFile
report=vertcat(rows{:});
writetable(report,fullfile(folder,'segments.csv'));
fprintf('Exported %d segments / %d ticks\n',height(report),sum(report.ticks));
end

function inputs=snapshot(t,tr,p)
% 与实机只读接口同层，提供已滤波的测量和参考斜坡。位移由旁路自己积分。
n=numel(t.time);x=tr.state;x(1,:)=0;
if isfield(t,'speedError'),x(2,:)=x(2,:)+t.speedError;end
if isfield(t,'angleBias'),x([5 7],:)=x([5 7],:)+t.angleBias;end
indices=[4 10 12 14];alpha=[.6;.6;.01;.30];filt=zeros(4,1);
mapping=zeros(16,n);
for k=1:n
    filt=filt+alpha.*(x(indices,k)-filt);x(indices,k)=filt;
    % 实机复用既有力映射及补偿缓存。此处只从本拍几何和标定生成，不使用期望控制输出。
    [~,v]=wbr14_actuation(zeros(6,1),tr.L(:,k),tr.state([5 7],k),p);
    jac=[v.j(1);-v.j(1);v.j(2);-v.j(2)];
    spring=-jac.*v.spring([1 1 2 2]);
    gravity=-.5*v.gravity([1 1 2 2]);
    mapping(:,k)=[jac;-.5*ones(4,1);spring;gravity];
end
inputs=[x;tr.L;t.height([1 1 2 2],:);t.speed;t.yaw;t.command;mapping];
end

function f=beginFile(folder,name)
f=fopen(fullfile(folder,name),'wb','ieee-le');
assert(f>=0,'不能创建 %s',name);
end

function put(f,x,kind)
assert(fwrite(f,x,kind)==numel(x),'写入旁路数据失败');
end
