function r = run_lqr14_follow()
% 第二轮 MATLAB 离线试验。需要先在同一工程执行 run_lqr14()，不改首轮结果。
p=wbr14_config();
path=fullfile(p.out,'results.mat');
assert(isfile(path),'请先执行 run_lqr14() 生成首轮增益');
d=load(path,'config','tuned','bank');
d.config.out=p.out;
assert(isequaln(d.config,p),'首轮与当前模型配置不一致，请按默认配置重新运行');
out=fullfile(p.out,'follow');
if ~isfolder(out), mkdir(out); end
[winner,ranked,details]=wbr14_follow_screen(p,d.tuned);
writetable(ranked,fullfile(out,'drive_screen.csv'));
writetable(details,fullfile(out,'drive_screen_all.csv'));
pre=wbr14_follow_bank(p,d.tuned,[winner.posQ winner.velQ],false);
b=pre;
b.K=d.bank.K;
b.K(:,:,4)=pre.K;
[initial,support,feedback]=wbr14_follow_select(p,b,winner.lead);
writetable(support,fullfile(out,'support.csv'));
writetable(feedback,fullfile(out,'feedback.csv'));
[chosen,o,retest,scores]=wbr14_follow_rescore(p,d.tuned,ranked,initial);
writetable(scores,fullfile(out,'rescore.csv'));
writetable(retest,fullfile(out,'rescore_all.csv'));
if chosen.posQ==winner.posQ && chosen.velQ==winner.velQ
    C=pre;
else
    C=wbr14_follow_bank(p,d.tuned,[chosen.posQ chosen.velQ],false);
end
[bank,margin]=wbr14_follow_verify(p,d.bank,C,o);
% 固定斜率及对称窗口是参照组，最终选型须满足短窗实际反向和长平台末速要求。
[~,rates]=wbr14_follow_ramp(p,bank,o,0);
[~,window]=wbr14_follow_ramp(p,bank,o,1);
[plan,asymmetric]=wbr14_follow_ramp(p,bank,o,2);
writetable(rates,fullfile(out,'rates.csv'));
writetable(window,fullfile(out,'window.csv'));
writetable(asymmetric,fullfile(out,'asymmetric.csv'));
assert(~isempty(plan),'没有通过速度参考筛选的候选，不能把无效方案当作最终结果');
[limited,taper]=wbr14_follow_taper(p,bank,plan);
writetable(taper,fullfile(out,'taper.csv'));
r=wbr14_follow_finish(p,d.bank,bank,C,margin,o,limited,chosen,out);
r.comparison=wbr14_follow_audit(r,out);
end
