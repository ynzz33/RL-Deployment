function cases = wbr14_cases(p)
% 未参与筛选的非线性试验。滚转正向抬高左髋，扭矩冲击单位 N·m。
% 初始值次序为 thetaL thetaR pitch roll droll。所有对象共用时间基准。
spec = {
    "stand",    .235, [0 0 0 0 0]
    "low_roll", .185, [0 0 0 .058 0]
    "high_roll",.285, [0 0 0 -.052 .12]
    "pitch",    .245, [0 0 .055 0 0]
    "split_leg",.235, [.105 -.075 .02 .045 -.16]
    "heave",    .205, [0 0 0 0 0]
    "brake",    .245, [0 0 0 0 0]
    "lift_run", .205, [0 0 0 0 0]
    "turn_lift",.22,  [0 0 0 0 0]
    "impact",   .255, [.04 .035 -.015 0 0]
    "reverse",  .265, [0 0 0 0 0]
    };
for i=1:size(spec,1)
    key = spec{i,1};
    h0 = spec{i,2};
    x = wbr14_trim(h0,p);
    x([5 7 9 11 12]) = spec{i,3}';
    time = (0:round(2.4/p.dt)-1)*p.dt;
    height = h0*ones(size(time)); speed = zeros(size(time)); yaw = speed;
    load = zeros(7,numel(time));
    if any(key==["heave" "lift_run" "turn_lift"])
        height(time>=.2 & time<1.12) = .272;
    end
    if any(key==["brake" "lift_run" "turn_lift"])
        speed(time>=.12 & time<1.27) = 1;
    end
    if key=="turn_lift"
        yaw(time>=.35 & time<1.08) = .85;
    elseif key=="impact"
        load(1,time>=.22 & time<.30) = 55;
        load(6,time>=.22 & time<.30) = 7;
        load(7,time>=.22 & time<.30) = -55;
    elseif key=="reverse"
        speed(time>=.12 & time<.82) = 1.5;
        speed(time>=.82 & time<1.48) = -1.5;
    end
    % 原 Normal_Length_Target_Update，给各组相同的参考。
    ref = zeros(2,numel(time)); ref(1,1) = h0;
    dt = p.dt; dv = 1.0*dt;
    for k=2:numel(time)
        d = height(k)-ref(1,k-1);
        before = ref(2,k-1);
        goal = sign(d)*min(1.3,sqrt(2*abs(d)+.25*dv^2)-.5*dv);
        after = min(before+dv,max(before-dv,goal));
        if abs(d)<=dv*dt && abs(d/dt-before)<=dv
            after = d/dt;
        end
        ref(:,k) = [ref(1,k-1)+dt*after;after];
    end
    cases(i) = struct('name',key,'x',x,'time',time,'speed',speed,'yaw',yaw, ...
        'command',height,'height',ref,'load',load); %#ok<AGROW>
end
end
