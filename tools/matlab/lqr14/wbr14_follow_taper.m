function [o,screen] = wbr14_follow_taper(p,bank,origin)
% 速度误差过大时减弱而非加快位移积累，筛选等效积分时间。Inf 为无衰减对照。
widths=[inf .06 .10 .15 .20 .30 .45];
n=numel(widths);
conditions=[.195 -.86;.216 .88;.257 -.93;.283 .98;.245 -.80;.242 .80];
rows=cell(n,size(conditions,1));
for i=1:size(conditions,1)
    test=wbr14_drive_case(p,conditions(i,1),conditions(i,2),4.8,1.7);
    a=p;
    if i>=5
        test.angleBias=(-1)^i*[.017;.009];
        a.delay=1; test.load(7,:)=40;
    end
    for j=1:n
        z=origin; z.taper=widths(j);
        r=wbr14_drive_metrics(a,bank,test,"StockQR",z);
        r.width=widths(j); r.motion=i;
        r.score=(r.absBias/.025)^2+(r.over/.08)^2+(r.sustainedRMS/.30)^2+ ...
            (r.postTravelM/.65)^2+.08*r.wheelSatMs;
        if r.status~="ok" || r.outsideAngleMs+r.outsideLengthMs>0 || ~isfinite(r.score)
            r.score=inf;
        end
        rows{j,i}=r;
    end
end
screen=vertcat(rows{:});
loss=reshape(screen.score,n,[]);
score=.5*mean(loss,2)+.5*max(loss,[],2);
screen.totalScore=repmat(score,size(conditions,1),1);
[~,idx]=min(score);
assert(isfinite(score(idx)));
o=origin; o.taper=widths(idx);
disp([widths' score max(reshape(screen.over,n,[]),[],2) max(reshape(screen.absBias,n,[]),[],2)]);
end
