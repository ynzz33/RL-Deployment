function [result,tr] = wbr14_sim(p,bank,test,method,order,option)
% NORMAL 双轮接地的闭环试验，控制器只读 bank 中的名义增益，不读取对象真实惯量。
% Stock 组保留原配平，其余组统一零摆角与静态支撑力，仅用于分离反馈结构影响。
if nargin<5, order=2; end
% 第二、三轮 MATLAB 离线对照。未传入方案时沿用第一轮原路径。
if nargin<6, option=[]; end
trial = ~isempty(option);
if trial
    assert(all(isfinite([option.move option.lead option.angle option.support option.common option.diff])));
end
assert(ismember(order,[2 4]) && ismember(p.delay,[0 1]));
method = string(method);
joint = method=="Joint14";
lab=joint && isfield(test,'j2');
diagnostic = any(method==["TestNoAngle" "TestStaticForce" "TestNoBoth"]);
stock = any(method==["Stock14" "StockQR"]) || diagnostic || joint;
if joint
    assert(~trial && size(bank.K,3)==1,'完整联合解只读一张表，不使用制动调权');
end
useAngle = stock && ~any(method==["TestNoAngle" "TestNoBoth"]);
useForce = stock && ~any(method==["TestStaticForce" "TestNoBoth"]);
kind = 2;
if joint, kind=1;
elseif any(method==["FullQR" "StockQR" "NoVH_QR" "NoHV_QR" "MeanAngle_QR"]) || diagnostic, kind=4;
elseif method=="Unscaled", kind=5;
elseif ~any(method==["Stock14" "Full" "NoVH" "NoHV" "MeanAngle"])
    error('未知试验方法');
end
x = test.x; dt = p.dt; n = numel(test.time);
state = nan(14,n); effective = nan(6,n); raw = effective; hip = nan(4,n);
ref = nan(14,n); err = ref; leg = nan(2,n); sat = false(3,n);
filt = zeros(4,1); idx = [4 10 12 14]; alpha = [.6;.6;.01;.30];
longitudinal=[];yawTarget=x(3);
last = zeros(6,1); yawLimit = inf;
posDrive = 0; vPlan = 0;
slew = trial && isfield(option,'accel') && isfinite(option.accel);
window = trial && isfield(option,'window') && isfinite(option.window);
hasBias = isfield(test,'angleBias');
stopStudy = trial && isfield(option,'stop');
hasSpeedError = isfield(test,'speedError');
if stopStudy
    stopState=[]; stopDiag=nan(7,n);
    encoderState=[]; useEncoder=isfield(option.stop,'encoder') && option.stop.encoder;
end
resume = isfield(test,'initial');
if resume
    % 用相同的硬件延迟和滤波历史从快照继续，只供二轮/三轮闭环配对测试。
    assert(~isempty(test.initial));
    s0=test.initial;
    x=s0.x; filt=s0.filt;
    if isfield(s0,'longitudinal'), longitudinal=s0.longitudinal; end
    yawTarget=s0.yaw; last=s0.last; yawLimit=s0.limit; posDrive=s0.drive; vPlan=s0.plan;
end
if lab
    assert(~test.j2.historical,'历史记录只用于逐拍还原，新试验全部采用零位移目标');
    feedback=[];odometry=[];report=nan(11,n);pipeline=zeros(6,n);
    if isfield(test,'before')
        [~,~,~,feedback]=wbr14_j2_step(test.before,wbr14_lookup(bank,test.before(29:30),test.before([5 7]),1),test.j2,[],p);
    end
    hipLag=0;
    if isfield(test,'hipLag'),hipLag=test.hipLag;end
end
[X,U] = wbr14_cost();
status = "ok"; cost = 0;
for k=1:n
    theta = x([5 7]);
    L = (x(13)+[p.b;-p.b]*sin(x(11)))./(cos(x(11))*cos(theta));
    % 仅终止离线试验，防止将摔倒后或奇异点的数据当作双轮接地样本。
    if any(~isfinite(x)) || max(abs(x([5 7 9 11])))>.60 || ...
            min(L)<=abs(p.upper-p.lower)+1e-4 || max(L)>=p.upper+p.lower-1e-4
        status = "left_model"; break;
    end
    state(:,k) = x; leg(:,k) = L;
    filt = filt+alpha.*(x(idx)-filt);
    y = x; y(idx) = filt;
    if hasSpeedError, y(2)=y(2)+test.speedError(k); end
    % 默认使用理想融合速度，偏差试验另行注入。驻车使用本拍两路指令。
    if window
        % 只约束送入反馈的误差。轨迹评价始终对原始指令，避免把慢参考当成更好跟踪。
        gap=test.speed(k)-y(2);
        % 接近零速时连续过渡，顺着现有速度增加用起步窗口，逆向减速按需放宽。
        bound=option.window;
        if isfield(option,'brake')
            ratio=min(1,max(0,-sign(gap)*y(2))/option.brake);
            bound=bound+(option.brake-bound)*ratio;
        end
        vPlan=y(2)+min(bound,max(-bound,gap));
        if abs(gap)<=bound, vPlan=test.speed(k); end
        vPlan=min(3,max(-3,vPlan));
    elseif slew
        step = option.accel*dt;
        vPlan = min(vPlan+step,max(vPlan-step,test.speed(k)));
        if abs(vPlan)<1e-12, vPlan=0; end
    else
        vPlan = test.speed(k);
    end
    [pos,vWeight,longitudinal,phase]=wbr14_normal_reference(y(2),test.speed(k),test.yaw(k),longitudinal);
    armed=phase==3;
    y(1) = pos;
    goal = zeros(14,1);
    goal(2) = vPlan; goal(4) = test.yaw(k);
    if goal(4)~=0, yawTarget = x(3); end
    goal(3) = yawTarget; previous=goal(2);
    % 反向斜坡通过零点时指令仍在行驶，保留位移误差的连续性。
    if (slew || window) && vPlan==0 && test.speed(k)~=0, previous=test.speed(k); end
    goal(13:14) = test.height(:,k);
    if stock && previous==0 && armed
        % 与本地直连参数一致。锁定后相对目标为零。
        goal(1)=0;
        if trial
            if isfield(option,'parkFit')
                % 可选的离线定高驻车对照，横轴为公共斜坡参考，表外取端点。
                a=min(2,max(0,(test.height(1,k)-.19)/.05));
                j=min(1,floor(a));
                goal(1)=goal(1)+option.parkFit(j+1)+(a-j)*(option.parkFit(j+2)-option.parkFit(j+1));
            end
        end
    end
    if trial && option.move~=0 && previous~=0
        % 原 s 通道在行驶时跟踪相对位移误差。停杆时不追补已欠的路程。
        y(1)=option.move*(posDrive+option.lead*goal(2));
        % 输入受窗口约束时暂停误差累加，回到窗口内再跟踪恒速偏差。
        if ~window || abs(gap)<=bound
            weight=1;
            if window && isfield(option,'taper')
                % 大误差阶段降低积分追补，接近目标时恢复原位置作用。
                weight=1/(1+(gap/option.taper)^2);
            end
            posDrive=posDrive+dt*weight*(y(2)-goal(2));
        end
        if slew || window
            % 有限位置误差，防持续受阻后追补任意长的欠程。仅离线候选。
            posDrive=max(-option.lag,min(option.lag,posDrive));
        end
    else
        posDrive=0;
    end
    if hasBias
        % 只扰动被测腿角，实体几何、计算补偿和性能指标保持真值。
        y([5 7])=y([5 7])+test.angleBias;
    end
    if useAngle
        z = min(.31,max(.15,L));
        goal([5 7]) = [.5*z(1)-.1045;.627*z(2)-.1208];
        if trial, goal([5 7])=option.angle*goal([5 7]); end
        if isfield(test,'legRef') && ~stopStudy
            goal(13:14) = test.legRef(:,:,k)*cos(goal([5 7]))/2;
        else
            goal(13:14) = goal(13:14)*mean(cos(goal([5 7])));
        end
    end
    ref(:,k) = goal;
    angle = y([5 7]);
    if method=="MeanAngle" || method=="MeanAngle_QR", angle(:)=mean(theta); end
    K = wbr14_lookup(bank,L,angle,kind);
    if stopStudy && option.stop.braking && test.speed(k)==0 && k>=option.stop.start && ...
            isfield(option.stop,'bankPage') && option.stop.bankPage>0 && ...
            (isempty(stopState) || ~stopState.locked)
        % 制动专用姿态权重只在速度较高时介入，锁点前退回原增益。
        fraction=min(1,max(0,(abs(y(2))-option.stop.capture)/.30));
        if fraction>0
            braking=wbr14_lookup(bank,L,angle,option.stop.bankPage);
            K=K+fraction*(braking-K);
        end
    end
    if method=="NoVH" || method=="NoVH_QR", K(1:4,11:14)=0; end % 升降/横滚不修正轮矩和摆矩
    if method=="NoHV" || method=="NoHV_QR", K(5:6,1:10)=0; end   % 运动与俯仰状态不修正轴力
    % 原 Motion_Guard 正常分支，仅缩放偏航参考。
    guard = max([L;test.command(k)])+(p.r+p.c);
    limit = min(5,9.81*.42551*.7/(2*guard*max(abs(y(2)),.05)));
    yawLimit = min(limit,yawLimit+3*dt);
    e = y-goal;
    if joint && ~lab,e(2)=e(2)*vWeight;end
    e(3) = atan2(sin(e(3)),cos(e(3)));
    ratio = (K(1,3)-K(2,3))/(K(1,4)-K(2,4));
    factor = min(1,yawLimit/max(eps,abs(goal(4)-ratio*e(3))));
    e(3) = factor*e(3); e(4) = y(4)-factor*goal(4);
    if trial
        % 保留双向模型，只对运动与俯仰状态到轴力的反馈分解共模与差模。
        K = wbr14_axial(K,option);
    end
    % 第三轮仅在明确的零速试验请求接管，非零指令仍走第一、二轮原路径。
    if stopStudy
        if test.speed(k)==0 && k>=option.stop.start
            odo=nan;
            if useEncoder
                [odo,encoderState]=wbr14_stop_encoder(encoderState,x,y,L,p,test,k);
            end
            [e,stopState,stopDiag(:,k)]=wbr14_stop(e,K,y,test.height(1,k), ...
                stopState,option.stop,dt,p.wheelLimit,odo);
        else
            stopState=[]; encoderState=[];
        end
    end
    req = -K*e;
    turn = .2*25.544*(mean(L)+(p.r+p.c))*y(2)*y(4)/.42551;
    z = min(16,max(0,(test.height(1,k)-.15)*100));
    j = min(15,floor(z));
    f0 = bank.F(j+1)+(bank.F(j+2)-bank.F(j+1))*(z-j);
    f = f0;
    if useForce, f=25.544*9.81/2-70+62*min(1,max(0,(goal(13)-.14)/.19)); end
    if trial, f=f+option.support*(f0-f); end
    req(5:6) = req(5:6)+f+[-turn;turn];
    if lab
        [odo,odometry]=wbr14_stop_encoder(odometry,x,y,L,p,test,k);
        row=wbr14_j2_model_input(x,y,goal,L,[f-turn;f+turn],yawLimit,odo,p);
        [req,z,~,feedback,report(:,k)]=wbr14_j2_step(row,K,test.j2,feedback,p);
        [candidate,d]=wbr14_actuation(z,L,theta,p);
        d.wheelSat=report(8,k);d.hipSat=report(9,k);d.legFloor=report(10,k);
        pipeline(:,k)=candidate;
    else
        [candidate,d] = wbr14_actuation(req,L,theta,p);
    end
    uk = candidate;
    if p.delay==1 && (k>1 || resume), uk=last; end
    if lab && hipLag>0
        uk(3:6)=pipeline(3:6,max(1,k-hipLag));
    end
    last = candidate;
    raw(:,k)=req; effective(:,k)=uk; hip(:,k)=d.hip;
    sat(:,k) = [d.wheelSat;d.hipSat;d.legFloor];
    % 评价用一致的任务参考、物理真值和相同归一化尺度，不用各自调参后的 Q/R。
    er = x;
    er(1) = pos; er(2) = x(2)-test.speed(k); er(3) = x(3)-goal(3); er(4) = x(4)-goal(4);
    er(13:14) = x(13:14)-test.height(:,k);
    err(:,k) = er;
    effort = uk; effort(5:6) = effort(5:6)-f0;
    cost = cost+dt*(er'*X*er+effort'*U*effort);
    load = test.load(:,k);
    % 转弯时仅用一阶横向载荷近似，方向与原力差补偿相反，不自称完整三维转向。
    load(6) = load(6)+(p.mb+2*p.ml)*(x(13)+p.c)*x(2)*x(4);
    a = wbr14_plant(x,uk,p,load);
    b = wbr14_plant(x+dt/2*a,uk,p,load);
    if order==4
        c = wbr14_plant(x+dt/2*b,uk,p,load);
        d4 = wbr14_plant(x+dt*c,uk,p,load);
        x = x+dt/6*(a+2*b+2*c+d4);
    else
        x = x+dt*b;
    end
end
lastk = find(isfinite(state(1,:)),1,'last');
if isempty(lastk), error('试验初始状态无效'); end
if status~="ok", cost=inf; end
j = 1:lastk;
rmsval = sqrt(mean(err(:,j).^2,2));
peak = max(abs(err(:,j)),[],2);
ix = max(1,lastk-round(.2/dt)+1):lastk;
stop = find(test.speed~=0,1,'last');
if isempty(stop), stop=1; end
stop = min(stop+1,lastk);
travel = max(abs(state(1,stop:lastk)-state(1,stop)));
result = table(method,test.name,p.roll,p.delay,status,lastk*dt,cost, ...
    rmsval(13)*1000,peak(13)*1000,rmsval(11)*180/pi,peak(11)*180/pi, ...
    rmsval(9)*180/pi,peak(9)*180/pi,rmsval(2),rmsval(4),travel, ...
    mean(err(13,ix))*1000,max(abs(effective(1:2,j)),[],'all'),max(abs(hip(:,j)),[],'all'), ...
    sum(sat(1,:)),sum(sat(2,:)),sum(sat(3,:)),sum(any(leg(:,j)<.15|leg(:,j)>.31,1)), ...
    sum(any(abs(state([5 7],j))>bank.angle(end),1)),min(leg(:,j),[],'all'),max(leg(:,j),[],'all'), ...
    'VariableNames',{'method','test','Irest','delayTicks','status','seconds','cost', ...
    'heightRMSmm','heightPeakmm','rollRMSdeg','rollPeakdeg','pitchRMSdeg','pitchPeakdeg', ...
    'vxRMS','wzRMS','postTravelM','finalHeightBiasMm','wheelPeakNm','hipPeakNm', ...
    'wheelSatMs','hipSatMs','floorMs','outsideLengthMs','outsideAngleMs','minLength','maxLength'});
if nargout>1
    tr = struct('time',test.time,'state',state,'ref',ref,'error',err,'req',raw, ...
        'effective',effective,'hip',hip,'L',leg,'sat',sat,'name',test.name,'method',method);
    if slew || window, tr.command=test.speed; end
    if stopStudy, tr.stop=stopDiag; end
    if lab,tr.j2=report;end
    if isfield(test,'snapshot')
        assert(status=="ok" && ~stopStudy);
        tr.final = struct('x',x,'filt',filt,'longitudinal',longitudinal,'pos',pos,'armed',armed,'previous',previous, ...
            'yaw',yawTarget,'last',last,'limit',yawLimit,'drive',posDrive,'plan',vPlan);
    end
end
end
