function audit=wbr14_stop_audit(r,out)
% 按配对身份检查距离、姿态、域、有效停车和限幅，保留未停稳与负收益。
p=r.config;
assert(height(r.regression)==11 && all(r.regression.identical) && height(r.checks)==4);
assert(height(r.modes)==9*numel(p.sweep)*2 && all(r.modes{:,4:end}<1,'all'));
assert(height(r.data)==150 && height(r.edges)==64 && height(r.sensors)==63 ...
    && height(r.heights)==45 && height(r.transient)==16 && height(r.parking)==64 && height(r.loads)==36);
assert(isequaln(r.summary,wbr14_stop_summary(r.data)));
audit=table;
for key=["data","edges","heights","parking","sensors","loads"]
    d=r.(key);a=d(d.label=="R2",:);
    if key=="parking", name="Park";else,name="R3";end
    b=d(d.label==name,:);
    id=["caseId","height","request","condition","Irest","delay","entryV","preOutside"];
    assert(isequaln(a(:,id),b(:,id)) && height(unique(a(:,id)))==height(a));
    assert(all(d.hipNm<=p.hipLimit+1e-9 & d.wheelNm<=p.wheelLimit+1e-9));
    assert(all(b.correction<=r.option.stop.correction+eps));
    assert(all(b.status=="ok" & b.outside+b.preOutside+b.measuredOutside==0));
    assert(all(isfinite(b.captureS)) && all(isfinite(b.settleS)));
    assert(all(b.hipSatMs+b.wheelSatMs+b.floorMs==0));
    assert(all(b.forwardM(b.request~=0)<=b.peakM(b.request~=0)+eps));
    assert(all(b.pathM+1e-10>=b.peakM & b.peakM+1e-10>=abs(b.finalM)));
    assert(all(b.axleM<=b.wheelReachM+1e-10));
    keep=a.status=="ok" & a.outside+a.preOutside+a.measuredOutside==0;
    x=a(keep,:);y=b(keep,:);
    row=table(key,height(a),sum(keep),sum(y.peakM<x.peakM),sum(y.wheelReachM<x.wheelReachM), ...
        sum(y.pathM<x.pathM),sum(~isfinite(x.settleS)),sum(~isfinite(y.settleS)), ...
        max(y.peakM-x.peakM),max(y.pitchDeg-x.pitchDeg),max(y.rollDeg-x.rollDeg), ...
        max(y.swingRad),max(y.correction),max(y.tailSpeed), ...
        'VariableNames',{'suite','pairs','valid','shorter','wheelShorter','pathShorter', ...
        'oldUnsettled','newUnsettled','maxDeltaM','maxPitchDeltaDeg','maxRollDeltaDeg', ...
        'maxLegRad','maxCorrectionM','maxTailSpeed'});
    % ±0.05 m/s 的停车判据无法排除持续慢漂，单列末半秒超过 5 mm/s 的样本。
    row.oldTailOver5mmps=sum(x.tailSpeed>.005);
    row.newTailOver5mmps=sum(y.tailSpeed>.005);
    audit=[audit;row]; %#ok<AGROW>
end
q=r.transient(r.transient.label=="R3",:);
assert(all(q.status=="ok" & q.outsideLengthMs+q.outsideAngleMs==0));
assert(all(q.wheelPeakNm<=p.wheelLimit+1e-9 & q.hipPeakNm<=p.hipLimit+1e-9));
% 双向配对的每一行可复查，避免总均值掩盖负收益。
y=r.data(r.data.label=="R3",:);
x=r.data(r.data.label=="R2",:);
assert(all(abs(y.entryV-y.request)<.03));
delta=y(:,{'caseId','height','request','condition','entryV'});
for field=["peakM","pathM","axleM","wheelReachM","settleS","driftAfterM","returnM", ...
           "pitchDeg","rollDeg","pitchRateDeg","rollRateDeg","heightRMSmm","wheelStepNm"]
    delta.("R2_"+field)=x.(field);
    delta.("R3_"+field)=y.(field);
    delta.("delta_"+field)=y.(field)-x.(field);
end
writetable(delta,fullfile(out,'pairs.csv'));
writetable(audit,fullfile(out,'audit.csv'));
writetable(checkTurns(r,p),fullfile(out,'encoder_gap.csv'));
disp(audit);
end

function samples=checkTurns(r,p)
% 检查模拟源的连续计圈假设。rawGapMs 指原始编码器反馈间隔，区别于位置的读取周期。
% 比较每一个可能起始拍的两帧，错圈窗口可能互相重叠，不能直接当作丢帧次数。
d=r.data(r.data.label=="R3Encoder",:);
keys=fieldnames(r.traces);rows=cell(numel(keys),5);
for i=1:numel(keys)
    id=sscanf(keys{i},'run%d');t=r.traces.(keys{i}).R3Encoder;
    x=t.x;theta=x([5 7],:);
    L=(x(13,:)+[p.b;-p.b]*sin(x(11,:)))./(cos(x(11,:)).*cos(theta));
    motion=x(1,:)+[-p.b;p.b]*x(3,:)+L.*sin(theta)+p.r*(theta+2*x(9,:));
    count=round((motion-motion(:,1))*8192*15.3333333/(2*pi*p.r));
    raw=mod(count,8192);
    ix=find(d.caseId==id);assert(isscalar(ix) && isfinite(d.captureS(ix)));
    for step=1:5
        truth=count(:,step+1:end)-count(:,1:end-step);
        delta=raw(:,step+1:end)-raw(:,1:end-step);
        delta=delta-8192*(delta>4096)+8192*(delta< -4096);
        locked=t.time(1:end-step)>=d.captureS(ix);
        miss=any(delta~=truth,1);
        rows{i,step}=[id d.entryV(ix) step*p.dt*1000 max(abs(truth),[],'all') ...
            nnz(miss) max(abs(truth(:,locked)),[],'all') nnz(miss & locked)];
    end
end
samples=array2table(vertcat(rows{:}),'VariableNames',{'caseId','entryV','rawGapMs', ...
    'maxCounts','wrapWindows','maxCountsLocked','wrapWindowsLocked'});
samples=sortrows(samples,{'caseId','rawGapMs'});
end
