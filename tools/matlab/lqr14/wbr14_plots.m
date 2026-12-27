function wbr14_plots(r)
% 闭环对照和真实惯量扰动。只画 MATLAB 结果，未调用板端程序。
font='Microsoft YaHei';
if ~any(strcmp(listfonts,font)), font=get(groot,'DefaultAxesFontName'); end
p=r.config;
fig=figure('Visible','off','Units','pixels','Position',[10 10 1230 835],'Color','w');
cleanup=onCleanup(@() close(fig));
l=tiledlayout(fig,2,2,'TileSpacing','compact','Padding','compact');
colors=[.32 .37 .43; .79 .33 .10; .00 .42 .48];
methods=["Trim10" "SplitQR" "FullQR"];
labels={'原 10+4 反馈','新模型分离反馈 · 调权','14 态联合反馈 · 调权'};
sgtitle(l,sprintf('同一配平下的闭环响应    /    I_{rest} = %.2f kg·m²',p.roll), ...
    'FontName',font,'FontSize',18,'FontWeight','bold');
cases=["turn_lift" "turn_lift" "impact" "split_leg"];
titles=["行驶转弯时升降 · 横滚角" "行驶转弯时升降 · 高度误差" ...
    "组合外力冲击 · 横滚角" "两腿反向摆动 · 高度误差"];
for j=1:4
    ax=nexttile(l); hold(ax,'on');
    for k=1:3
        tr=r.traces.(cases(j)).(methods(k));
        if mod(j,2)
            y = tr.state(11,:)*180/pi; unit='角度 (°)';
        else
            y = tr.error(13,:)*1000; unit='误差 (mm)';
        end
        styles={'-','--','-'};
        plot(ax,tr.time,y,styles{k},'Color',colors(k,:),'LineWidth',1.65);
    end
    title(ax,titles(j)); xlabel(ax,'时间 (s)'); ylabel(ax,unit);
    set(ax,'FontName',font,'FontSize',11); grid(ax,'on'); xlim(ax,[0 2.4]);
    if j==1, lg=legend(ax,labels,'Orientation','horizontal','Box','off');lg.Layout.Tile='south';end
end
exportgraphics(fig,fullfile(p.out,'closed_loop.png'),'Resolution',155);
clf(fig);
l=tiledlayout(fig,2,2,'TileSpacing','compact','Padding','compact');
sgtitle(l,'固定控制器，只改变对象的剩余横滚惯量    /    双轮接地仿真', ...
    'FontName',font,'FontSize',18,'FontWeight','bold');
T=r.trials;
sc=["low_roll" "high_roll" "turn_lift" "impact"];
ttl=["低腿侧倾" "高腿侧倾" "行驶转弯升降" "组合冲击"];
for j=1:4
    ax=nexttile(l); hold(ax,'on');
    for k=1:3
        rows=T(T.method==methods(k) & T.group=="nominal" & T.test==sc(j),:);
        shapes={'-o','--s','-^'};
        plot(ax,rows.Irest,rows.rollRMSdeg,shapes{k},'Color',colors(k,:),'LineWidth',1.6);
    end
    title(ax,ttl(j));xlabel(ax,'剩余横滚惯量 (kg·m²)');ylabel(ax,'横滚 RMS (°)');
    set(ax,'FontName',font,'FontSize',11,'XTick',p.sweep); grid(ax,'on');
    xlim(ax,[min(p.sweep)-.025 max(p.sweep)+.025]);
    if j==1, lg=legend(ax,labels,'Orientation','horizontal','Box','off');lg.Layout.Tile='south';end
end
exportgraphics(fig,fullfile(p.out,'sensitivity.png'),'Resolution',155);

% 保留原车参考，直接比较原控制、等尺度联合和最终调权。与理想配平组明确分开。
clf(fig);
l=tiledlayout(fig,2,2,'TileSpacing','compact','Padding','compact');
sgtitle(l,'保留原配平与补偿    /    正常双轮接地仿真','FontName',font,'FontSize',18,'FontWeight','bold');
methods=["Stock10" "Stock14" "StockQR"];
labels={'存档 10+4','14 态 · 匹配代价尺度','14 态 · 最终候选 Q/R'};
cases=["turn_lift" "turn_lift" "lift_run" "reverse"];
titles=["转弯升降 · 横滚角" "转弯升降 · 高度误差" "直行升降 · 俯仰角" "反向 · 前进速度"];
for j=1:4
    ax=nexttile(l); hold(ax,'on');
    for k=1:3
        tr=r.traces.(cases(j)).(methods(k));
        switch j
            case 1
                y=tr.state(11,:)*180/pi; unit='角度 (°)';
            case 2
                y=tr.error(13,:)*1000; unit='误差 (mm)';
            case 3
                y=tr.state(9,:)*180/pi; unit='角度 (°)';
            case 4
                y=tr.state(2,:); unit='速度 (m/s)';
        end
        plot(ax,tr.time,y,styles{k},'Color',colors(k,:),'LineWidth',1.6);
    end
    if j==4
        plot(ax,tr.time,tr.ref(2,:),':','LineWidth',1.5,'Color',[.4 .4 .4]);
        text(ax,.4,1.34,'点线为指令','FontName',font,'HorizontalAlignment','center');
    end
    title(ax,titles(j));xlabel(ax,'时间 (s)');ylabel(ax,unit);
    set(ax,'FontName',font,'FontSize',11);grid(ax,'on');xlim(ax,[0 2.4]);
    if j==1,lg=legend(ax,labels,'Orientation','horizontal','Box','off');lg.Layout.Tile='south';end
end
exportgraphics(fig,fullfile(p.out,'original_reference.png'),'Resolution',155);
end
