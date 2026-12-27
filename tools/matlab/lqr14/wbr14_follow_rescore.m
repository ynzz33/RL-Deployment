function [chosen,o,results,summary] = wbr14_follow_rescore(p,tuned,ranked,base)
% 三个初筛靠前的不同速度权重，再加低速度代价的候选。检查近静态、高腿、松杆和反向。
% 只用下面定义的标定动作。最后另用未参与打分的多组反向、高度和惯量做检查。
[~,idx]=unique(ranked.velQ,'stable');
weights=[ranked{idx(1:4),1:2}; 4 4;9 8;16 16];
weights=unique(weights,'rows','stable');
grid=wbr14_follow_bank(p,tuned,weights,true);
parts=cell(size(weights,1),3,2,6);
tests=cell(6,1);
tests{1}=wbr14_drive_case(p,.216,.94,4.6,1.6);
tests{2}=wbr14_drive_case(p,.264,-.93,4.6,1.6);
tests{3}=wbr14_drive_case(p,.226,0,2,0);
tests{4}=wbr14_drive_case(p,.279,0,2,0);
tests{4}.x(11)=.05;
tests{5}=wbr14_drive_case(p,.252,0,2.2,0);
tests{5}.speed(tests{5}.time>=.1 & tests{5}.time<.95)=1.3;
tests{5}.speed(tests{5}.time>=.95 & tests{5}.time<1.7)=-1.3;
tests{6}=wbr14_drive_case(p,.238,.90,3.6,1.3);
tests{6}.angleBias=[.018;-.005];tests{6}.load(7,:)=48;
leads=[.3 .6 .9];
for j=1:size(weights,1)
    bank=grid; bank.K=grid.K(:,:,[j j j j]);
    for k=1:3
        for z=1:2
            candidate=base;
            candidate.lead=leads(k);
            if z==2
                % 比较静止时保留 0.17 与按 sqrt(Qs) 抵消位置权重放大两种方式。
                candidate.park=1/sqrt(weights(j,1));
            end
            for i=1:6
                a=p; test=tests{i};
                if i==6, a.delay=1; end
                [r,tr]=wbr14_sim(a,bank,test,"StockQR",2,candidate);
                endError=0; over=0; stop=r.postTravelM;
                if ismember(i,[1 2 6])
                    run=find(test.speed~=0);
                    goal=test.speed(run(1));
                    endError=abs(mean(tr.state(2,run(end-499:end)))-goal);
                    over=max(0,max(sign(goal)*tr.state(2,run))-abs(goal));
                end
                sat=r.wheelSatMs;
                % 单独看到反向工况的饱和时间，不让少数艰难工况被均值淹没。
                loss=(endError/.045)^2+(over/.13)^2+(stop/.58)^2+(r.pitchPeakdeg/1.6)^2 ...
                    + (r.vxRMS/.55)^2+(sat/4)^2+.04*(r.outsideAngleMs+r.outsideLengthMs+r.hipSatMs);
                if r.status~="ok" || ~isfinite(loss), loss=inf;end
                parts{j,k,z,i}=[weights(j,:) candidate.lead candidate.park i endError over stop ...
                    r.vxRMS r.pitchPeakdeg sat r.outsideLengthMs loss];
            end
        end
    end
    fprintf('Rescore %d/%d\n',j,size(weights,1));
end
raw=vertcat(parts{:});
results=array2table(raw,'VariableNames',{'posQ','velQ','lead','park','scenario','absBias','over', ...
    'travel','vxRMS','pitchPeak','satMs','outsideMs','score'});
scores=reshape(raw(:,end),[],6);
value=.5*mean(scores,2)+.5*max(scores,[],2);
summary=results(1:numel(value),1:4);
summary.score=value;
summary=sortrows(summary,'score');
chosen=summary(1,:);
assert(isfinite(chosen.score));
o=base; o.lead=chosen.lead; o.park=chosen.park;
disp(summary(1:5,:));
end
