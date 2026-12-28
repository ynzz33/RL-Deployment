function id=wbr14_export_joint(tag,vectorPath)
% 用完整联合表生成固定数值对照向量。输入取实测姿态和本拍指令。
p=wbr14_config();out=fullfile(p.out,'joint');
% 默认从正式 C22 包读取；指定旧标签时，显式指定输出文件以免覆盖正式向量。
if nargin==0 || strcmp(tag,'C22')
    f=fopen(fullfile(out,'joint14.bin'),'rb','ieee-le');assert(f>=0);
    cleanup=onCleanup(@()fclose(f));
    assert(strcmp(char(fread(f,8,'*char')'),'WL14J101'));
    assert(fread(f,1,'uint32')==551127 && fread(f,1,'uint32')==hex2dec('4E4C78F6'));
    assert(isequal(fread(f,3,'double'),[p.dt;p.wheelLimit;p.hipLimit]));
    r.bank=wbr14_grid(p,.15:.02:.31,-.4:.1:.4);
    r.bank.K=reshape(fread(f,inf,'double'),84,6561);
    clear cleanup
    expected=hex2dec('4E4C78F6');
else
    assert(nargin==2,'请指定历史向量输出路径');
    r=wbr14_load_joint(tag);expected=hex2dec('DB35614C');
end
payload=[p.dt;p.wheelLimit;p.hipLimit;r.bank.K(:)];
crc=java.util.zip.CRC32();crc.update(typecast(payload,'int8'));id=uint32(crc.getValue());
fprintf('Full joint CRC32 %08X\n',id);
assert(id==expected && isequal(size(r.bank.K),[84 6561]));
logs=fullfile(p.out,'..','..','..','日志与交接包_jetson');
src={fullfile(logs,'20261226_5800H_LQR14_R3_实车旁路','ride1-complete.csv'), ...
    fullfile(logs,'20261226_5800H_LQR14_R3_三档实车','normal-318.csv')};
if nargin<2,vectorPath=fullfile(out,'joint_vectors.bin');end
f=fopen(vectorPath,'w','ieee-le');assert(f>=0);
cleanup=onCleanup(@() fclose(f));
put(f,'WL14VJ02','uint8');put(f,[id uint32(2) uint32(70)],'uint32');
for j=1:2
    t=readtable(src{j},'VariableNamingRule','preserve');
    n=height(t);
    assert(all(diff(t.slot)==1));
    L=[t.length_l t.length_r]';angle=[t.theta_l t.theta_r]';
    refangle=[.5*max(.15,min(.31,L(1,:)))-.1045;.627*max(.15,min(.31,L(2,:)))-.1208];
    goalH=.5*sum([t.ref_l t.ref_r]'.*cos(refangle),1);
    rateH=.5*sum([t.ref_rate_l t.ref_rate_r]'.*cos(refangle),1);
    support=25.544*9.81*.5-70+62*min(1,max(0,(goalH-.14)/.19));
    turn=.2*25.544*(mean(L,1)+(p.r+p.c)).*t.v'.*t.yaw_rate'/.42551;
    feed=[support-turn;support+turn];
    position=zeros(1,n);heading=position;limits=position;weight=position;phase=position;
    history=[];yaw=t.yaw(1);guard=inf;raw=zeros(6,n);
    for k=1:n
        [position(k),weight(k),history,phase(k)]=wbr14_normal_reference(t.v(k),t.cmd_v(k),t.cmd_yaw_rate(k),history);
        if t.cmd_yaw_rate(k)~=0,yaw=t.yaw(k);end
        heading(k)=yaw;
        guard=min([5,guard+.003,9.81*.42551*.7/(2*(max([L(:,k);t.cmd_length(k)])+(p.r+p.c))*max(.05,abs(t.v(k))))]);
        limits(k)=guard;
    end
    x=[position;t.v';t.yaw';t.yaw_rate';t.theta_l';t.omega_l';t.theta_r';t.omega_r'; ...
        t.pitch';t.pitch_rate';t.roll';t.roll_rate';t.height';t.height_rate'];
    ref=zeros(14,n);ref([2 3 4 5 7 13 14],:)=[t.cmd_v';heading;t.cmd_yaw_rate';refangle;goalH;rateH];
    for k=1:n
        K=wbr14_lookup(r.bank,L(:,k),angle(:,k),1);
        e=x(:,k)-ref(:,k);
        e(2)=weight(k)*e(2);
        phi=atan2(sin(e(3)),cos(e(3)));
        ratio=(K(1,3)-K(2,3))/(K(1,4)-K(2,4));
        scale=min(1,limits(k)/max(eps,abs(ref(4,k)-ratio*phi)));
        e(3)=phi*scale;e(4)=x(4,k)-scale*ref(4,k);
        raw(:,k)=[zeros(4,1);feed(:,k)]-K*e;
    end
    F=raw(5:6,:);
    B=min(p.hipLimit,max(-p.hipLimit,raw(3:4,:)));
    map=t{:,{'force_map0','force_map1','force_map2','force_map3','torque_map0','torque_map1','torque_map2','torque_map3', ...
        'spring0','spring1','spring2','spring3','gravity0','gravity1','gravity2','gravity3'}}';
    hip=map(1:4,:).*F([1 1 2 2],:)-map(5:8,:).*B([1 1 2 2],:)+map(9:12,:)+map(13:16,:);
    v=[x;L;t.ref_l';t.ref_r';t.ref_rate_l';t.ref_rate_r';t.cmd_v';t.cmd_yaw_rate';t.cmd_length'; ...
        map;ref;feed;limits;raw;min(p.wheelLimit,max(-p.wheelLimit,raw(1:2,:))); ...
        min(p.hipLimit,max(-p.hipLimit,hip));weight;phase];
    assert(isequal(size(v),[70 n]) && all(isfinite(v),'all'));
    put(f,n,'uint32');put(f,v,'double');
    fprintf('%d ticks, hip peak %.6f, force peak %.6f\n',n,max(abs(v(65:68,:)),[],'all'),max(abs(F),[],'all'));
end
clear cleanup
end

function put(f,x,type)
assert(fwrite(f,x,type)==numel(x));
end
