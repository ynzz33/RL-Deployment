function [data,traces] = wbr14_stop_trials(p,b,base,w)
% 由完全相同的二轮入场，分离制动/驻车收益。预跑跨出参数域时单独标识。
% 18 组名义正反向，加 12 组外载、角度偏差、剩余惯量和 1 ms 迟延。
[height,velocity]=ndgrid([.205 .235 .275],[1 -1 2 -2 3 -3]);
spec=[height(:) velocity(:) zeros(numel(height),1)];
for cond=[1 -1]
    spec=[spec;.205 1 cond;.235 -1 cond;.275 1 cond; ...
        .205 -3 cond;.235 3 cond;.275 -3 cond]; %#ok<AGROW>
end
holdOnly=w; holdOnly.stop.braking=false;
noWeight=w; noWeight.stop.bankPage=0;
enc=w; enc.stop.encoder=true;
opts={base,holdOnly,noWeight,w,enc};
methods=["R2" "ParkOnly" "BrakeBaseK" "R3" "R3Encoder"];
rows=cell(size(spec,1),numel(opts));traces=struct;
for j=1:size(spec,1)
    [t,a]=wbr14_stop_fixture(p,b,base,spec(j,1),spec(j,2),8,spec(j,3));
    t.encoderPeriod=2;
    for i=1:numel(opts)
        [r,tr]=wbr14_stop_metrics(a,b,t,opts{i},methods(i));
        r.caseId=j;rows{j,i}=r;
        assert(isequal(tr.state(:,1),t.initial.x));
        if ismember(j,[1 2 5 8 14 15 16 17 18 23 30])
            traces.(sprintf('run%d',j)).(methods(i))=struct('time',tr.time, ...
                'x',tr.state,'u',tr.effective,'req',tr.req);
        end
    end
    if mod(j,5)==0,fprintf('Matched stops %d/%d\n',j,size(spec,1));end
end
data=struct2table(vertcat(rows{:}));
end
