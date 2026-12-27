function [data,examples] = wbr14_stop_sensors(p,b,base,w)
% 轮角通道诊断。分开施加速度偏差、轮地相对滑移和共同误差；量化前假设计圈连续。
wheel=w;wheel.stop.encoder=true;
ctrl={base,w,wheel}; names=["R2" "R3" "R3Encoder"];
rows=cell(7,3,3); examples=struct;levels=[.205 .235 .275];
for i=1:7
    for j=1:numel(levels)
        [t,actual]=wbr14_stop_fixture(p,b,base,levels(j),0,14,0);
        t.encoderPeriod=2;
        t.name="ideal";
        if i==2 || i==3
            t.name="speedBias";
            t.speedError=(5-2*i)*.01*ones(size(t.time));
        elseif i==4
            t.name="commonBias";
            t.speedError=.01*ones(size(t.time));t.wheelSlip=t.speedError;
        elseif i==5
            t.name="wheelSlip";
            t.wheelSlip=.05*double(t.time>=.6 & t.time<1.2);
        elseif i==6
            t.name="disturbed";
            t.angleBias=[.015;.021]; t.load(7,:)=50;
            t.speedError=.01+.008*sin(2*pi*4*t.time);
            t.encoderPeriod=5;
            actual.roll=max(p.sweep);actual.delay=1;
            actual.springScale=.95;actual.gravityScale=1.05;
        elseif i==7
            t.name="push";
            t.load(1,t.time>=1&t.time<1.09)=35;
            t.load(6,t.time>=1&t.time<1.09)=3;
        end
        for k=1:numel(ctrl)
            [r,tr]=wbr14_stop_metrics(actual,b,t,ctrl{k},names(k));
            r.caseId=i;r.test=t.name;rows{i,j,k}=r;
            if j==2
                examples.(sprintf('test%d',i)).(names(k))=struct('time',tr.time,'x',tr.state);
            end
        end
    end
    fprintf('Sensor suite %d/7\n',i);
end
data=struct2table(vertcat(rows{:}));
end
