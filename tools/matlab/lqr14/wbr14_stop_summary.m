function paired = wbr14_stop_summary(t)
% 按测试编号配对。失败和越域均保留在明细，禁止把失败样本当作零距离。
names=["R2","ParkOnly","BrakeBaseK","R3","R3Encoder"];
x=t(t.label=="R2",:);paired=table;
for label=names
    y=t(t.label==label,:);
    assert(isequal(x.caseId,y.caseId) && isequal(x.entryV,y.entryV),'松杆初态不匹配');
    assert(all(y.hipNm<=40 & y.wheelNm<=6*15.3333333/19.2+1e-9));
    for subset=["v1" "v2" "v3" "nominal" "stress"]
        if subset=="stress"
            sel=x.condition~=0;
        elseif subset=="nominal"
            sel=x.condition==0;
        else
            sel=x.condition==0 & abs(x.request)==str2double(extractAfter(subset,1));
        end
        ok=sel & x.status=="ok" & y.status=="ok" & x.preOutside+y.preOutside+x.outside+y.outside==0 ...
            & x.measuredOutside+y.measuredOutside==0;
        assert(any(ok),'整组缺少可比较的有效样本');
        r=table(label,subset,sum(sel),sum(ok),sum(y.peakM(ok)<x.peakM(ok)), ...
            sum(y.settleS(ok)<x.settleS(ok)),sum(~isfinite(y.settleS(ok))), ...
            'VariableNames',{'method','subset','total','valid','shorter','faster','unsettled'});
        for col=["peakM" "pathM" "returnM" "firstS" "settleS" "driftAfterM" "pitchDeg" ...
                 "rollDeg" "pitchRMSdeg" "rollRMSdeg" "hipNm" "wheelSatMs" "tailSpeed" ...
                 "pitchRateDeg" "rollRateDeg" "heightRMSmm" "reverseV" ...
                 "axleM" "wheelReachM" "wheelStepNm"]
            r.(col)=mean(y{ok,col});
        end
        r.maxPitchDelta=max(y.pitchDeg(ok)-x.pitchDeg(ok));
        r.maxRollDelta=max(y.rollDeg(ok)-x.rollDeg(ok));
        r.maxSwing=max(y.swingRad(ok));
        r.maxReadAngle=max(y.measuredSwing(ok));r.maxHip=max(y.hipNm(ok));
        r.slower=sum(y.settleS(ok)>x.settleS(ok));
        r.recovered=sum(isfinite(y.settleS(ok)) & ~isfinite(x.settleS(ok)));
        r.totalWheelSat=sum(y.wheelSatMs(ok));
        paired=[paired;r]; %#ok<AGROW>
    end
end
disp(paired(ismember(paired.method,["R2","R3"]),{'method','subset','valid','shorter', ...
    'peakM','settleS','pitchDeg','rollDeg','maxSwing','totalWheelSat'}));
end
