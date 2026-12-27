function [trials,traces,sensitivity] = wbr14_trials(p,bank)
% 改对象参数，保持控制器、指令、限幅和初值一致。主试验外单列反例和压力试验。
cases = wbr14_cases(p);
methods = ["Stock10","Stock14","StockSplitQR","StockQR","Trim10","Split","Full","SplitQR","FullQR"];
ablation = ["NoVH","NoHV","MeanAngle","NoVH_QR","NoHV_QR","MeanAngle_QR","Unscaled"];
parts = cell(1,numel(p.sweep)+1);
traces = struct;
for j=1:numel(p.sweep)
    actual = p; actual.roll=p.sweep(j);
    selected = methods;
    if actual.roll==p.roll, selected=[methods ablation]; end
    rows = cell(numel(selected),numel(cases));
    for i=1:numel(cases)
        for k=1:numel(selected)
            [r,tr] = wbr14_sim(actual,bank,cases(i),selected(k));
            if selected(k)=="Unscaled"
                r.group = "raw_weights";
            else
                r.group = "nominal";
            end
            rows{k,i}=r;
            if actual.roll==p.roll
                traces.(cases(i).name).(selected(k))=tr;
            end
        end
    end
    parts{j} = vertcat(rows{:});
    fprintf('nonlinear Irest %.2f: %d rollouts, %d left model\n',actual.roll,numel(rows),nnz(parts{j}.status~="ok"));
end

% 在额外测试里，实体弹簧比固定模型弱 5%，腿重补偿有 5% 误差，并引入 1 ms 命令延迟。
selected = ["Stock10" "StockQR" "Trim10" "SplitQR" "FullQR"];
rows = {};
for m=[min(p.sweep) max(p.sweep)]
    actual=p; actual.roll=m; actual.springScale=.95; actual.gravityScale=1.05; actual.delay=1;
    for i=[2 3 5 7 9 10 11]
        for k=1:numel(selected)
            r = wbr14_sim(actual,bank,cases(i),selected(k));
            r.group = "stress";
            rows{end+1,1} = r; %#ok<AGROW>
        end
    end
end
parts{end} = vertcat(rows{:});
trials = vertcat(parts{:});
% 步长误差：同一 1 ms 控制拍内换 RK4 积分，保持原输入。
for i=[5 8 9]
    [~,ref]=wbr14_sim(p,bank,cases(i),"FullQR",4);
    base = traces.(cases(i).name).FullQR;
    deviation=max(abs(ref.state-base.state),[],2);
    fprintf('RK2/RK4 %s: dh %.4g m, droll %.4g rad, dv %.4g m/s\n', ...
        cases(i).name,deviation(13),deviation(11),deviation(2));
    assert(deviation(13)<1e-4 && deviation(11)<1e-4 && deviation(2)<1e-3);
end
assert(max(trials.hipPeakNm)<=p.hipLimit && max(trials.wheelPeakNm)<=p.wheelLimit);
sensitivity = table;
for m=p.sweep
    for method=methods
        r=trials(trials.Irest==m & trials.method==method & trials.group=="nominal",:);
        assert(height(r)==numel(cases));
        legal=r.status=="ok" & r.outsideAngleMs==0 & r.outsideLengthMs==0;
        t = table(m,method,sum(r.status=="ok"),sum(legal),sum(r.hipSatMs),sum(r.wheelSatMs), ...
            mean(r.cost),mean(r.heightRMSmm),mean(r.rollRMSdeg),mean(r.pitchRMSdeg),mean(r.vxRMS), ...
            max(r.hipPeakNm),max(r.wheelPeakNm), ...
            'VariableNames',{'Irest','method','completed','inDomain','hipSatMs','wheelSatMs', ...
            'meanCost','heightRMSmm','rollRMSdeg','pitchRMSdeg','vxRMS','hipPeakNm','wheelPeakNm'});
        sensitivity=[sensitivity;t]; %#ok<AGROW>
    end
end
end
