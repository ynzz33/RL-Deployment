function r=run_lqr14_stop(mode)
% 第三轮仅限 MATLAB。full 全量，design 仅筛选，evaluate 用同一候选复测，report 复核并重画。
if nargin==0,mode="full";end
mode=string(mode);
assert(isscalar(mode) && any(mode==["full","design","evaluate","report"]),'模式为 full、design、evaluate 或 report');
design=any(mode==["full","design"]);
p=wbr14_config();
folder=fullfile(p.out,'follow');
assert(isfile(fullfile(folder,'stage2bank.mat')) && isfile(fullfile(folder,'data.mat')), ...
    '请先完成同一工程的 run_lqr14() 和 run_lqr14_follow()');
if design
    wbr14_park_study();
end
[p,b,o,base,out]=wbr14_stop_config();
if design
    [q,scan,rank]=wbr14_stop_park(p,b,o);
    writeScan(out,'park',scan,rank);
    [q,scan,rank]=wbr14_stop_brake(p,b,base,q);
    writeScan(out,'brake',scan,rank);
    [q,b,scan,rank]=wbr14_stop_tune(p,b,base,q);
    writeScan(out,'pitch',scan,rank);
    [q,bank,scan,rank]=wbr14_stop_balance(p,b,base,q);
    writeScan(out,'pose',scan,rank);
    [q,scan,rank]=wbr14_stop_refine(p,bank,base,q);
    writeScan(out,'refine',scan,rank);
    [q,scan,rank]=wbr14_stop_reserve(p,bank,base,q);
    writeScan(out,'reserve',scan,rank);
    [q,scan,rank]=wbr14_stop_capture(p,bank,base,q);
    writeScan(out,'lock',scan,rank);
    [option,scan,rank]=wbr14_stop_onset(p,bank,base,q);
    writeScan(out,'onset',scan,rank);
    option.stop.extend=true;
    save(fullfile(out,'candidate.mat'),'p','bank','base','option');
    if mode=="design",r=option;return;end
else
    d=load(fullfile(out,'candidate.mat'));
    d.p.out=p.out;bank=d.bank;option=d.option;
    assert(isequaln(p,d.p) && isequaln(base,d.base) && ...
        isequal(b.K(:,:,4),bank.K(:,:,4)) && isequal(o.stop.heightRef,option.stop.heightRef), ...
        '候选与当前模型或第二轮数据不一致，请重跑 full');
end
if mode=="report"
    r=load(fullfile(out,'data.mat'));
    r.config.out=p.out;
    assert(isequaln(r.option,option) && isequaln(r.config,p) && isequaln(r.base,base));
else
    r=wbr14_stop_evaluate(p,bank,base,option,out);
end
r.audit=wbr14_stop_audit(r,out);
wbr14_stop_plot(r,out);
end

function writeScan(out,name,scan,rank)
writetable(scan,fullfile(out,[name '_screen.csv']));
writetable(rank,fullfile(out,[name '_rank.csv']));
assert(~isempty(rank));
if ismember('passed',rank.Properties.VariableNames)
    assert(rank.passed(1)==height(scan)/height(rank),'某组筛选没有合格候选，见 %s_rank.csv',name);
end
end
