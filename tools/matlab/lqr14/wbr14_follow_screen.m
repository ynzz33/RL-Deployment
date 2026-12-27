function [winner,ranked,details] = wbr14_follow_screen(p,tuned)
% 纵向 Q/R 与参考位置一起筛选。试验档位和速度不使用末轮标准考题。
% move=1 采用完整的原位移增益，lead 的单位为秒。未引入力观测或偏置学习。
weights=[1 1; 2 4; 4 8; 9 16; 16 32; 25 64];
leads=[0 .3 .6 .9];
coarse=wbr14_follow_bank(p,tuned,weights,true);
trials=[.199 .85 0 0;.260 -.8 0 0;.249 .90 .012 35;.219 -.95 -.014 35];
parts=cell(size(weights,1),numel(leads),size(trials,1));
for j=1:size(weights,1)
    bank=coarse; bank.K=coarse.K(:,:,[j j j j]);
    for k=1:numel(leads)
        opt=wbr14_option(1,leads(k),1,0,1,1);
        for i=1:size(trials,1)
            t=wbr14_drive_case(p,trials(i,1),trials(i,2),5,1.9);
            t.angleBias=trials(i,3)*ones(2,1);
            t.load(7,:)=trials(i,4);
            a=p;
            if i>2, a.delay=1; end
            if mod(i,2)==0, a.roll=max(p.sweep); else, a.roll=min(p.sweep); end
            row=wbr14_drive_metrics(a,bank,t,"StockQR",opt);
            row.posQ=weights(j,1); row.velQ=weights(j,2); row.lead=leads(k);
            row.angleError=trials(i,3); row.verticalLoad=trials(i,4);
            % 量纲归一化的试验偏好。松杆窗口仅用于初筛，完整验收另看长窗口。
            row.score=(row.absBias/.04)^2+(row.over/.13)^2+(row.sustainedRMS/.32)^2+ ...
                (row.postTravelM/.60)^2+(row.pitchPeakdeg/1.5)^2+(.20*row.wheelSatMs)+ ...
                .02*(row.outsideAngleMs+row.outsideLengthMs)+.03*row.hipSatMs;
            if row.status~="ok" || ~isfinite(row.score), row.score=inf; end
            parts{j,k,i}=row;
        end
    end
    fprintf('Drive screen %d/%d\n',j,size(weights,1));
end
details=vertcat(parts{:});
ranked=table;
for i=1:size(weights,1)*numel(leads)
    rows=details(i:size(weights,1)*numel(leads):end,:);
    value=.5*mean(rows.score)+.5*max(rows.score);
    row=table(rows.posQ(1),rows.velQ(1),rows.lead(1),value,max(rows.absBias), ...
        max(rows.over),max(rows.postTravelM),sum(rows.wheelSatMs), ...
        'VariableNames',{'posQ','velQ','lead','score','maxAbsBias','maxOver','maxTravel','satMs'});
    ranked=[ranked;row]; %#ok<AGROW>
end
ranked=sortrows(ranked,'score');
assert(isfinite(ranked.score(1)));
winner=ranked(1,:);
disp(ranked(1:4,:));
end
