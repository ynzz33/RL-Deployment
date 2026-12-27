function id=wbr14_export_joint(tag)
% 只读 J1 全矩阵，不把旧控制器反馈值放进 C++ 输入。向量含两段实测姿态和目标重建。
p=wbr14_config();out=fullfile(p.out,'joint');
r=load(fullfile(out,[tag '.mat']),'bank','p');r.p.out=p.out;
assert(isequaln(r.p,p) && size(r.bank.K,3)==1);
payload=[p.dt;p.wheelLimit;p.hipLimit;r.bank.K(:)];
crc=java.util.zip.CRC32();crc.update(typecast(payload,'int8'));id=uint32(crc.getValue());
fprintf('J1 full joint CRC32 %08X\n',id);
assert(id==hex2dec('DB35614C') && isequal(size(r.bank.K),[84 6561]));
logs=fullfile(p.out,'..','..','..','日志与交接包_jetson');
src={fullfile(logs,'20261226_5800H_LQR14_R3_实车旁路','ride1-complete.csv'), ...
    fullfile(logs,'20261226_5800H_LQR14_R3_三档实车','normal-318.csv')};
f=fopen(fullfile(out,'joint_vectors.bin'),'w','ieee-le');assert(f>=0);
cleanup=onCleanup(@() fclose(f));
put(f,'WL14VJ01','uint8');put(f,[id uint32(2) uint32(68)],'uint32');
for j=1:2
    [t,s]=wbr14_stock_frames(src{j});
    n=height(t);
    assert(max(abs(s.residual),[],'all')<1.e-4 && all(diff(t.slot)==1));
    L=[t.length_l t.length_r]';angle=[t.theta_l t.theta_r]';
    refangle=[.5*max(.15,min(.31,L(1,:)))-.1045;.627*max(.15,min(.31,L(2,:)))-.1208];
    goalH=.5*sum([t.ref_l t.ref_r]'.*cos(refangle),1);
    rateH=.5*sum([t.ref_rate_l t.ref_rate_r]'.*cos(refangle),1);
    support=25.544*9.81*.5-70+62*min(1,max(0,(goalH-.14)/.19));
    turn=.2*25.544*(mean(L,1)+.07113).*t.v'.*t.yaw_rate'/.42551;
    feed=[support-turn;support+turn];
    % 按实际原车位置积分、航向锁定和每侧长度斜坡重建。K 的选取与旧算法没有数据依赖。
    position=zeros(1,n);targetS=position;heading=position;limits=position;
    armed=false;acc=0;prev=0;yaw=t.yaw(1);guard=inf;raw=zeros(6,n);
    for k=1:n
        if prev~=0 || abs(acc)>=3.5
            acc=0;armed=false;
        elseif all(abs(angle(:,k))<=.15)
            if ~armed && abs(t.v(k))<.15,armed=true;acc=0;end
            if armed,acc=acc+p.dt*t.v(k);end
        end
        prev=t.cmd_v(k);
        position(k)=acc;targetS(k)=.17*(armed && prev==0);
        if t.cmd_yaw_rate(k)~=0,yaw=t.yaw(k);end
        heading(k)=yaw;
        guard=min([5,guard+.003,9.81*.42551*.7/(2*(max([L(:,k);t.cmd_length(k)])+.07113)*max(.05,abs(t.v(k))))]);
        limits(k)=guard;
    end
    x=[position;t.v';t.yaw';t.yaw_rate';t.theta_l';t.omega_l';t.theta_r';t.omega_r'; ...
        t.pitch';t.pitch_rate';t.roll';t.roll_rate';t.height';t.height_rate'];
    ref=zeros(14,n);ref([1 2 3 4 5 7 13 14],:)=[targetS;t.cmd_v';heading;t.cmd_yaw_rate';refangle;goalH;rateH];
    for k=1:n
        K=wbr14_lookup(r.bank,L(:,k),angle(:,k),1);
        e=x(:,k)-ref(:,k);
        phi=atan2(sin(e(3)),cos(e(3)));
        ratio=(K(1,3)-K(2,3))/(K(1,4)-K(2,4));
        scale=min(1,limits(k)/max(eps,abs(ref(4,k)-ratio*phi)));
        e(3)=phi*scale;e(4)=x(4,k)-scale*ref(4,k);
        raw(:,k)=[zeros(4,1);feed(:,k)]-K*e;
    end
    F=raw(5:6,:)+max(0,-10-min(raw(5:6,:),[],1));
    B=min(p.hipLimit,max(-p.hipLimit,raw(3:4,:)));
    map=t{:,{'force_map0','force_map1','force_map2','force_map3','torque_map0','torque_map1','torque_map2','torque_map3', ...
        'spring0','spring1','spring2','spring3','gravity0','gravity1','gravity2','gravity3'}}';
    hip=map(1:4,:).*F([1 1 2 2],:)-map(5:8,:).*B([1 1 2 2],:)+map(9:12,:)+map(13:16,:);
    v=[x;L;t.ref_l';t.ref_r';t.ref_rate_l';t.ref_rate_r';t.cmd_v';t.cmd_yaw_rate';t.cmd_length'; ...
        map;ref;feed;limits;raw;min(p.wheelLimit,max(-p.wheelLimit,raw(1:2,:)));min(p.hipLimit,max(-p.hipLimit,hip))];
    assert(isequal(size(v),[68 n]) && all(isfinite(v),'all'));
    put(f,n,'uint32');put(f,v,'double');
    fprintf('%d ticks, hip peak %.6f, force peak %.6f\n',n,max(abs(v(65:68,:)),[],'all'),max(abs(F),[],'all'));
end
clear cleanup
copyfile(fullfile(out,[tag '.bin']),fullfile(out,'joint14.bin'));
end

function put(f,x,type)
assert(fwrite(f,x,type)==numel(x));
end
