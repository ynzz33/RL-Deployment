function r = wbr14_follow_finish(p,old,bank,C,margin,o,ramp,chosen,out)
% 保存最终候选的全量动作、增益和图形。不可用于电机发送。
[summary,long,extra,traces]=wbr14_follow_trials(p,old,bank,o,ramp);
r=struct('summary',summary,'long',long,'extra',extra,'traces',traces, ...
    'chosen',chosen,'o',o,'ramp',ramp,'margin',margin);
writetable(summary,fullfile(out,'actions.csv'));
writetable(long,fullfile(out,'long.csv'));
writetable(extra,fullfile(out,'stress.csv'));
writetable(margin,fullfile(out,'margin.csv'));
save(fullfile(out,'stage2bank.mat'),'o','ramp','C','chosen');
save(fullfile(out,'data.mat'),'-struct','r');
wbr14_follow_plot(r,out);
end
