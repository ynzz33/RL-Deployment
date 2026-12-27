function wbr14_follow_plot(r,out)
% 可独立重画：wbr14_follow_plot(load(fullfile(out,'data.mat')),out)
fig=figure('Visible','off','Color','w','Position',[20 20 1240 855]);
cleanup=onCleanup(@() close(fig));
font='Microsoft YaHei';
if ~any(strcmp(listfonts,font)), font=get(groot,'DefaultAxesFontName');end
colors=[.34 .38 .46; .77 .31 .08; .03 .43 .43; .37 .32 .74];
styles={':','--','-','-.'};
sets=["StockQR" "Follow" "Limited"];
labels={'首轮 14 态','二轮跟踪','二轮误差窗口'};
if ~isfield(r.ramp,'window'), labels{3}='二轮限速率';end
tl=tiledlayout(fig,2,2,'TileSpacing','compact','Padding','compact');
sgtitle(tl,'双轮支撑 · 保留原腿角偏置    /    同一对象的响应','FontName',font,'FontSize',17,'FontWeight','bold');
keys=["drive3" "drive6" "reverse" "turn_lift"];
heading=["23.5 cm · 前进及松杆" "27.5 cm · 后退及松杆" "反向时的速度" "行驶转弯时的高度误差"];
for i=1:4
    ax=nexttile(tl); hold(ax,'on');
    for j=1:numel(sets)
        t=r.traces.(keys(i)).(sets(j));
        if i==4
            y=t.error(13,:)*1000; label='误差 (mm)';
        else
            y=t.state(2,:); label='速度 (m/s)';
        end
        plot(ax,t.time,y,styles{j},'Color',colors(j,:),'LineWidth',1.9);
    end
    if i<4
        cmd=r.traces.(keys(i)).StockQR;
        plot(ax,cmd.time,cmd.ref(2,:),'Color',[.62 .65 .68],'LineWidth',1.05);
    end
    xlim(ax,[0 t.time(end)]); grid(ax,'on');title(ax,heading(i));ylabel(ax,label);xlabel(ax,'时间 (s)');
    set(ax,'FontName',font,'FontSize',11);
    if i==1
        lg=legend(ax,[labels {'速度指令'}],'Orientation','horizontal','Box','off');lg.Layout.Tile='south';
    end
end
exportgraphics(fig,fullfile(out,'responses.png'),'Resolution',140);
clf(fig);
tl=tiledlayout(fig,2,2,'TileSpacing','compact','Padding','compact');
sgtitle(tl,'压力测试 · 超出模型时曲线中止    /    命令延迟 1 ms，补偿误差 5%', ...
    'FontName',font,'FontSize',17,'FontWeight','bold');
titles=["短时反向 · 原始指令与实速" "短时反向 · 最大腿角绝对值" ...
    "持续反向 · 原始指令与实速" "持续反向 · 最大腿角绝对值"];
for i=1:4
    ax=nexttile(tl); hold(ax,'on');
    if i<=2, key="extra_fast_reverse";else,key="extra_sustained_reverse";end
    for j=1:numel(sets)
        t=r.traces.(key).(sets(j));
        if mod(i,2)==0
            y=max(abs(t.state([5 7],:)),[],1);unit='腿角 (rad)';
        else
            y=t.state(2,:);unit='速度 (m/s)';
        end
        plot(ax,t.time,y,styles{j},'Color',colors(j,:),'LineWidth',1.7);
    end
    if mod(i,2)==0
        yline(ax,.4,'--','表域 0.40 rad','Color',[.45 .46 .5],'FontName',font);
    else
        % 基线提前退出后，完整外部指令仍取独立输入。
        plot(ax,t.time,t.command,'Color',[.6 .6 .6]);
    end
    title(ax,titles(i));xlim(ax,[0 t.time(end)]);grid(ax,'on');
    xlabel(ax,'时间 (s)');ylabel(ax,unit);set(ax,'FontName',font,'FontSize',11);
    if i==1
        lg=legend(ax,[labels {'原始指令'}],'Orientation','horizontal','Box','off');lg.Layout.Tile='south';
    end
end
exportgraphics(fig,fullfile(out,'stress.png'),'Resolution',140);
end
