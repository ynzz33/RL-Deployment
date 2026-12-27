function [data,shown] = wbr14_stop_hold(p,b,base,o)
% 14 s 定高、组合偏差、升降、初始倾斜、外推及速度零偏。全程零速，不使用位置真值反馈。
shown=struct;
fit=base; fit.parkFit=o.stop.heightRef; % 旧版历史拟合对照，初始目标已为零。
plain=o; plain.stop.integral=0;
ctrl={base,fit,plain,o};
names=["R2" "Fit" "NoI" "Park"];
heights=[.185 .205 .235 .275 .285];
rows=cell(16,4);
for j=1:size(rows,1)
    if j<=5
        H=heights(j); cond=0;
    elseif j<=11
        H=heights(2+mod(j-6,3)); cond=1-2*(j>=9);
    else
        H=.235; cond=0;
    end
    [t,a]=wbr14_stop_fixture(p,b,base,H,0,14,cond);
    t.name="still";
    if j==12
        t.name="tilt";t.x([11 12])=[.05;-.1];
    elseif j==13
        t.name="lift"; t.x(13)=.205;
        c=wbr14_cases(p); source=c(6);
        t.height(1,:)=.205; t.command(:)=.205;
        k=1000+(1:numel(source.time));
        t.height(:,k)=source.height;t.command(k)=source.command;
    elseif j==14
        t.name="push";t.load(1,t.time>=1&t.time<1.09)=35;
        t.load(6,t.time>=1&t.time<1.09)=3;
    elseif j==15
        t.name="speedBias";t.speedError=.01*ones(size(t.time));
    elseif j==16
        t.name="noise";t.speedError=.008*sin(2*pi*4*t.time)+.004*cos(2*pi*11*t.time);
    end
    for i=1:numel(ctrl)
        [r,tr]=wbr14_stop_metrics(a,b,t,ctrl{i},names(i));
        r.caseId=j;r.test=t.name;
        rows{j,i}=r;
        if ismember(j,[2 3 4 10 13 14 15])
            shown.(sprintf('park%d',j)).(names(i))=tr;
        end
    end
    if mod(j,4)==0,fprintf('Parking validation %d/16\n',j);end
end
data=struct2table(vertcat(rows{:}));
end
