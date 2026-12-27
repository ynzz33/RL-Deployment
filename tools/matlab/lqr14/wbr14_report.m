function results = wbr14_report(results)
% 试验输出仅保存在已忽略的 out/lqr14。所有比较显式记录共同有效样本数。
p=results.config;
if ~isfolder(p.out), mkdir(p.out); end
names = ["linear","selection","margin","trials","sensitivity","probe","forecast"];
for key=names
    writetable(results.(key),fullfile(p.out,key+".csv"));
end
[results.inertia,results.points]=wbr14_matrices(p,results.tuned,results.bank);
writetable(results.inertia,fullfile(p.out,'inertia.csv'));
points=results.points;
save(fullfile(p.out,'points.mat'),'points');
T=results.trials;
W=results.tuned;
weights = table((1:14)',diag(p.Q),diag(W.Q),[diag(p.R);nan(8,1)],[diag(W.R);nan(8,1)], ...
    'VariableNames',{'index','Q0','Qfinal','R0','Rfinal'});
writetable(weights,fullfile(p.out,'weights.csv'));
pairs=["Stock10" "Stock14";"Stock10" "StockQR";"StockSplitQR" "StockQR"; ...
    "Trim10" "Split";"Trim10" "Full";"Trim10" "FullQR"; ...
    "Split" "Full";"SplitQR" "FullQR";"Full" "FullQR"; ...
    "NoVH" "Full";"NoHV" "Full";"MeanAngle" "Full"; ...
    "NoVH_QR" "FullQR";"NoHV_QR" "FullQR";"MeanAngle_QR" "FullQR"];
summary=table;
for g=["nominal" "stress"]
    for j=1:size(pairs,1)
        a=pairs(j,1); b=pairs(j,2);
        A=T(T.group==g & T.method==a,:); B=T(T.group==g & T.method==b,:);
        if isempty(A)||isempty(B), continue; end
        [~,ia,ib]=intersect(A.test+"_"+string(A.Irest),B.test+"_"+string(B.Irest));
        A=A(ia,:); B=B(ib,:);
        valid=A.status=="ok" & B.status=="ok" & (A.outsideAngleMs+B.outsideAngleMs+ ...
            A.outsideLengthMs+B.outsideLengthMs)==0;
        % 按工况等时累加；不求接近零基准的逐项百分比。
        m = ["cost","heightRMSmm","rollRMSdeg","pitchRMSdeg","vxRMS","wzRMS"];
        v = [mean(A{valid,m},1);mean(B{valid,m},1)];
        row = table(g,a,b,height(A),nnz(valid),'VariableNames', ...
            {'group','baseline','candidate','paired','inDomain'});
        for k=1:numel(m)
            row.("base_"+m(k))=v(1,k);
            row.("candidate_"+m(k))=v(2,k);
        end
        summary=[summary;row]; %#ok<AGROW>
    end
end
writetable(summary,fullfile(p.out,'comparison.csv'));
nominal=T(T.Irest==p.roll & T.group=="nominal",:);
writetable(nominal,fullfile(p.out,'nominal.csv'));
save(fullfile(p.out,'results.mat'),'-struct','results');
fprintf('Report: %s\n',p.out);
disp(results.sensitivity(results.sensitivity.method=="FullQR",:));
wbr14_plots(results);
end
