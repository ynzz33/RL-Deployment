function paired = wbr14_follow_audit(r,out)
% 成对比较时不对离开模型的尾段补零，任何一侧越域均剔除，并同时报告样本数。
methods=["Stock10" "StockQR" "Weights" "Track" "AllCross" "OtherPark" "Follow"];
part=cell(1,numel(methods)*3);
n=0;
for group=["actions" "long" "stress"]
    if group=="actions"
        t=r.summary;
    elseif group=="long"
        t=r.long;
    else
        t=r.extra;
    end
    assert(all(t.hipPeakNm<=40+eps & t.wheelPeakNm<=6*15.3333333/19.2+1e-9));
    for base=methods
        a=t(t.method==base,:); b=t(t.method=="Limited",:);
        if group=="long"
            ka=string(a.level)+"_"+string(a.goal);
            kb=string(b.level)+"_"+string(b.goal);
        else
            ka=a.test+"_"+string(a.Irest); kb=b.test+"_"+string(b.Irest);
        end
        assert(numel(unique(ka))==numel(ka) && numel(unique(kb))==numel(kb));
        [~,ia,ib]=intersect(ka,kb);
        if isempty(ia),continue;end
        a=a(ia,:); b=b(ib,:);
        valid=a.status=="ok" & b.status=="ok" & ...
            (a.outsideLengthMs+b.outsideLengthMs+a.outsideAngleMs+b.outsideAngleMs)==0;
        v=table(group,base,numel(ia),nnz(valid),'VariableNames',{'suite','baseline','pairs','valid'});
        cols=["heightRMSmm" "rollRMSdeg" "pitchRMSdeg" "vxRMS" "postTravelM" "hipPeakNm" ...
            "wheelSatMs" "absBias" "over" "sustainedRMS"];
        for name=cols
            if ismember(name,string(t.Properties.VariableNames))
                v.("base_"+name)=mean(a{valid,name});
                v.("test_"+name)=mean(b{valid,name});
            else
                v.("base_"+name)=nan; v.("test_"+name)=nan;
            end
        end
        n=n+1;
        part{n}=v;
    end
end
paired=vertcat(part{1:n});
writetable(paired,fullfile(out,'comparison.csv'));
for name=["drive1" "drive2" "drive3" "drive4" "drive5" "drive6" "extra_fast_reverse" "extra_sustained_reverse"]
    tr=r.traces.(name).Limited;
    k=isfinite(tr.state(1,:));
    assert(max(abs(tr.ref(2,k)))<=3+eps);
    assert(all(abs(tr.error(2,k)-(tr.state(2,k)-tr.command(k)))<1e-12));
end
fprintf('Window candidate in-domain completions: ');
for t={r.summary,r.long,r.extra}
    rows=t{1}; rows=rows(rows.method=="Limited",:);
    fprintf('%d/%d ',nnz(rows.status=="ok" & rows.outsideAngleMs+rows.outsideLengthMs==0),height(rows));
end
fprintf('\n');
end
