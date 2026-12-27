function r=wbr14_stock_cost()
% 只比较一个明确的基准。沿用车上 Q/R 比例，四态和轴力代价按同一因子换算。
% 归一化后仍会改变联合问题的权衡，不能宣称闭环与分离控制器等价。
p=wbr14_config();
out=fullfile(p.out,'stock_cost');
if ~isfolder(out),mkdir(out);end
c=p;
factor=1/p.R(5,5);
assert(factor==10000 && p.R(5,5)==p.R(6,6));
c.Q(11:14,11:14)=factor*p.Q(11:14,11:14);
c.R(5:6,5:6)=factor*p.R(5:6,5:6);
bank=wbr14_follow_bank(p,c,[1 1],false);
lengths=[.15 .235 .31];
rows=cell(numel(lengths),1);
for k=1:numel(lengths)
    h=lengths(k);
    K=wbr14_lookup(bank,[h;h],[0;0],1);
    diffK=.5*(K(5,:)-K(6,:));
    commonK=.5*(K(5,:)+K(6,:));
    rows{k}=[h diffK(11:12) commonK(13:14) norm(K(1:4,11:14),'fro') norm(K(5:6,1:10),'fro')];
end
gains=array2table(vertcat(rows{:}),'VariableNames',{'height','roll','rollRate','H','rateH','upperCross','lowerCross'});
r=struct('bank',bank,'gains',gains,'Q',diag(c.Q),'R',diag(c.R),'factor',factor,'id',p.gainID);
save(fullfile(out,'stock_cost.mat'),'-struct','r');
writetable(gains,fullfile(out,'gains.csv'));
disp(gains);
disp(r.Q');disp(r.R');
end
