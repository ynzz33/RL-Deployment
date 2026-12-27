function c=wbr14_j2_options(name)
% J2 离线消融。所有版本共用 J1 的完整 14 态增益、前馈、五连杆几何及物理限矩。
name=string(name);
c=struct('name',name,'historical',name=="J1",'position',false,'speedLead',0,'yawLock',false, ...
    'yawGain',0,'yawRate',0,'relativeDamping',0,'allocate',false,'speedScale',.15, ...
    'positionRate',0,'holdReleaseYaw',false,'longitudinal',false,'heading',false,'projection',false);
switch name
    case {"J1","Zero"}
    case "Alloc",c.allocate=true;
    case "Origin",c.position=true;
    % Origin 仅测重新捕获。所有新方案都使用零相对位移目标。
    case "Position",c.position=true;c.speedLead=.35;
    case "YawLock",c.yawLock=true;
    case "Yaw",c.yawLock=true;c.yawGain=.6;c.yawRate=.25;
    case "YawFixed",c.yawGain=.6;c.yawRate=.25;
    case "Wheel",c.position=true;c.relativeDamping=2;
    case {"Combined","CombinedW","CombinedA","CombinedFixed"}
        c.position=true;c.speedLead=.35;
        c.yawLock=name~="CombinedFixed";c.yawGain=.6;c.yawRate=.25;
        c.allocate=name~="Combined";
        if name=="CombinedW",c.relativeDamping=2;end
    case {"Damp","Anchor","DampedHold","HoldAlloc","HoldCapture","PositionDamped"}
        % 位置外环按低档 |K_s/K_v|≈0.50 /s 设置，目标始终为捕获点。
        c.position=true;c.speedLead=1;
        if name~="Damp",c.positionRate=.5;end
        if name=="Anchor",c.speedLead=.35;end
        if any(name==["DampedHold","HoldAlloc","HoldCapture"])
            c.yawGain=.6;c.yawRate=.25;
            c.allocate=name=="HoldAlloc";c.holdReleaseYaw=name=="HoldCapture";
        end
    case {"Travel","Turn","Projected","Merged","MergedA","MergedP"}
        c.longitudinal=~any(name==["Turn","Projected"]);
        c.heading=~any(name==["Travel","Projected"]);
        c.allocate=any(name==["Projected","MergedA","MergedP"]);
        c.projection=any(name==["Projected","MergedP"]);
        if c.longitudinal,c.positionRate=.5;c.speedLead=1;end
        if c.heading,c.yawGain=.6;c.yawRate=.25;end
    case "PullBrake"
        % 2026-12-27 联合调参候选，仅本地。捕获当拍及以后目标均为相对零点。
        c=wbr14_j2_options("MergedP");
        c.name=name;
        c.positionRate=.75;c.speedLead=1.2;c.yawGain=.6;c.yawRate=1;
    otherwise,error('未知 J2 试验 %s',name);
end
end
