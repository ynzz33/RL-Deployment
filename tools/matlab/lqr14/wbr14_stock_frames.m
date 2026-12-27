function [r,s]=wbr14_stock_frames(path)
% 逐拍重建旧版参考误差及四态共模/差模。仅用完整日志和原姿态、查表/锁点规则。
% 以实车记录中的原算式输出独立验算，跨段不复用航向、位移及偏航预算。
p=wbr14_config();r=readtable(path,'VariableNamingRule','preserve');
N=height(r);L=[r.length_l r.length_r]';world=[r.theta_l r.theta_r]';
e=[zeros(N,1) r.v r.yaw r.yaw_rate r.theta_l r.omega_l r.theta_r r.omega_r ...
   r.pitch r.pitch_rate r.roll r.roll_rate r.height r.height_rate]';
clamped=max(.15,min(.31,L));alpha=[.5*clamped(1,:)-.1045;.627*clamped(2,:)-.1208];
e([5 7],:)=e([5 7],:)-alpha;
goal=.5*(r.ref_l'.*cos(alpha(1,:))+r.ref_r'.*cos(alpha(2,:)));
rate=.5*(r.ref_rate_l'.*cos(alpha(1,:))+r.ref_rate_r'.*cos(alpha(2,:)));
e(13,:)=e(13,:)-goal;
e(14,:)=e(14,:)-rate;
feed=25.544*9.81*.5-70+62*min(1,max(0,(goal-.14)/.19));
turn=.2*25.544*(mean(L,1)+.07113).*r.v'.*r.yaw_rate'/.42551;
w=load(fullfile(p.out,'stock_cost','stock_cost.mat'),'bank');
bank=w.bank;
raw=zeros(6,N);coupled=raw;cross=raw;
for k=1:N
    if k==1 || r.segment(k)~=r.segment(k-1)
        pos=0;armed=false;yaw=r.yaw(k);guard=inf;last=[-1;-1];prev=0;
    end
    if any(abs(clamped(:,k)-last)>.0005)
        last=clamped(:,k);K=wbr14_legacy(last,p);
    end
    if prev~=0 || abs(pos)>=3.5
        pos=0;armed=false;
    elseif all(abs(world(:,k))<=.15)
        if ~armed && abs(r.v(k))<.15,armed=true;pos=0;end
        if armed,pos=pos+p.dt*r.v(k);end
    end
    prev=r.cmd_v(k);
    e(1,k)=pos-.17*(armed && prev==0);
    e(2,k)=r.v(k)-r.cmd_v(k);
    if r.cmd_yaw_rate(k)~=0,yaw=r.yaw(k);end
    phi=atan2(sin(r.yaw(k)-yaw),cos(r.yaw(k)-yaw));
    maxRate=min(5,9.81*.42551*.7/(2*(max([L(:,k);r.cmd_length(k)])+.07113)*max(.05,abs(r.v(k)))));
    guard=min(maxRate,guard+.003);
    ratio=(K(1,3)-K(2,3))/(K(1,4)-K(2,4));
    factor=min(1,guard/max(eps,abs(r.cmd_yaw_rate(k)-ratio*phi)));
    e(3,k)=factor*phi;e(4,k)=r.yaw_rate(k)-r.cmd_yaw_rate(k)*factor;
    K14=wbr14_lookup(bank,L(:,k),world(:,k),1);
    u0=[zeros(4,1);feed(k)-turn(k);feed(k)+turn(k)];
    raw(:,k)=u0-K*e(:,k);
    coupled(:,k)=u0-K14*e(:,k);
    cross(:,k)=-[K14(1:4,11:14)*e(11:14,k);K14(5:6,1:10)*e(1:10,k)];
end
applied=raw;
applied(1:2,:)=min(p.wheelLimit,max(-p.wheelLimit,raw(1:2,:)));
applied(3:4,:)=min(p.hipLimit,max(-p.hipLimit,raw(3:4,:)));
applied(5:6,:)=raw(5:6,:)+max(0,-10-min(raw(5:6,:),[],1));
old=[r.old_w_l r.old_w_r -r.old_tp_l -r.old_tp_r r.old_f_l r.old_f_r]';
s=struct('raw',raw,'coupled',coupled,'cross',cross,'e',e,'old',old,'residual',applied-old);
fprintf('reconstructed old peaks: ');fprintf('%.6f ',max(abs(s.residual),[],2));fprintf('\n');
fprintf('reconstructed old RMS: ');fprintf('%.6f ',sqrt(mean(s.residual.^2,2)));fprintf('\n');
end
