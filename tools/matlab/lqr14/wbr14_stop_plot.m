function wbr14_stop_plot(r,out)
% 只读离线轨迹重画。所有位置以仿真实体为准，不用控制器的积分值作纵轴。
fig=figure('Visible','off','Color','w','Position',[20 20 1160 670]);
cleanup=onCleanup(@() close(fig));
font='Microsoft YaHei';
if ~any(strcmp(listfonts,font)),font=get(groot,'DefaultAxesFontName');end
set(fig,'DefaultAxesFontName',font,'DefaultTextFontName',font,'DefaultLegendFontName',font, ...
    'DefaultAxesFontSize',12,'DefaultAxesColorOrder',[.73 .32 .08;.02 .40 .43;.31 .34 .61]);
old=[.73 .32 .08];new=[.02 .40 .43];other=[.31 .34 .61];
keys=["R2","R3"];names={'第二轮 Limited','第三轮制动与驻车'};
tl=layout(fig,'第二轮与第三轮的松杆响应  /  同一入场状态，直行参考高度 23.5 cm');
for i=1:4
    ax=nexttile(tl);hold(ax,'on');
    for k=1:2
        if i==1
            t=r.traces.run2.(keys(k));y=t.x(1,:)-t.x(1,1);
            ttl='前进 1 m/s 后松杆';unit='机身位移 (m)';right=4;
        elseif i==2
            t=r.traces.run14.(keys(k));y=t.x(1,:)-t.x(1,1);
            ttl='前进 3 m/s 后松杆';unit='机身位移 (m)';right=4;
        elseif i==3
            t=r.traces.run14.(keys(k));y=180/pi*t.x(9,:);
            ttl='3 m/s 松杆瞬间';unit='俯仰角 (°)';right=.40;
        else
            t=r.tests.case1.(keys(k));y=180/pi*t.x(11,:);
            ttl='转弯后同时松杆 · 23.7 cm';unit='横滚角 (°)';right=1;
        end
        curve(ax,t.time,y,k);
    end
    finish(ax,ttl,'松杆后时间 (s)',unit,[0 right]);
    if i==1,lg=legend(ax,names,'Orientation','horizontal','Box','off');lg.Layout.Tile='south';end
    if i==4,ylim(ax,[-.67 .15]);end
end
saveFig(fig,out,'braking.png');
set(fig,'Position',[20 20 1160 752]);
tl=layout(fig,'停车漂移  /  14 s 真实位移，高度档位为指令值');
ax=nexttile(tl); hold(ax,'on');
for k=1:2
    d=r.heights(r.heights.test=="cold" & r.heights.label==keys(k),:);
    curve(ax,d.height*100,d.peakM*1000,k,'o');
end
set(ax,'YScale','log','YLim',[.2 450]);yticks(ax,[.3 1 3 10 30 100 300]);
yticklabels(ax,{'0.3','1','3','10','30','100','300'});
finish(ax,'各高度静置最大位移 · 对数轴','参考高度 (cm)','最大位移 (mm)',[16.7 30.3]);
legend(ax,names,'Box','off','Location','northoutside','Orientation','horizontal');
ax=nexttile(tl);hold(ax,'on');
t=r.profile.R3;
plot(ax,t.time,t.command*100,'-','Color',other,'LineWidth',1.9);
plot(ax,t.time,t.x(13,:)*100,'--','Color',new,'LineWidth',1.9);
finish(ax,'两次升降 · 零速请求','时间 (s)','高度 (cm)',[0 14]);
legend(ax,{'高度指令','实际髋高'},'Box','off','Location','northoutside','Orientation','horizontal');
ax=nexttile(tl);hold(ax,'on');
for k=1:2
    t=r.profile.(keys(k));curve(ax,t.time,(t.x(1,:)-t.x(1,1))*1000,k);
end
finish(ax,'升降时的水平移动','时间 (s)','机身位移 (mm)',[0 14]);
legend(ax,names,'Box','off','Location','northoutside','Orientation','horizontal');
ax=nexttile(tl);hold(ax,'on');
labels=["R2" "Park" "Fit"];
for k=1:3
    t=r.shown.park10.(labels(k));
    curve(ax,t.time,(t.state(1,:)-t.state(1,1))*1000,k);
end
finish(ax,'23.5 cm · 负向测角偏差和外载','时间 (s)','机身位移 (mm)',[0 14]);
legend(ax,{'第二轮','第三轮','只换参考表'},'Box','off','Location','northoutside','Orientation','horizontal');
saveFig(fig,out,'parking.png');
set(fig,'Position',[20 20 1160 365]);
tl=layout(fig,'驻车位置来源  /  23.5 cm，合成误差诊断');
for i=1:2
    ax=nexttile(tl);hold(ax,'on');
    if i==1,examples=r.examples.test2;ttl='仅测速偏高 0.01 m/s';
    else,examples=r.examples.test4;ttl='测速与轮角同向偏差 0.01 m/s';end
    t=examples.R3;
    plot(ax,t.time,1000*t.x(1,:),'-','LineWidth',3.5,'Color',new);
    t=examples.R3Encoder;
    plot(ax,t.time,1000*t.x(1,:),'--','LineWidth',2,'Color',old);
    finish(ax,ttl,'时间 (s)','机身位移 (mm)',[0 14]);ylim(ax,[-150 15]);
    if i==1
        lg=legend(ax,{'第三轮 · 速度积分','第三轮 · 轮角位移诊断'},'Orientation','horizontal','Box','off');
        lg.Layout.Tile='south';
    end
end
saveFig(fig,out,'sensing.png');
end

function tl=layout(fig,name)
clf(fig);
rows=1+(fig.Position(4)>500);
tl=tiledlayout(fig,rows,2,'TileSpacing','compact','Padding','compact');
title(tl,name,'FontName',get(fig,'DefaultAxesFontName'),'FontSize',16,'FontWeight','bold');
end

function curve(ax,x,y,k,marker)
if nargin<5, marker='none';end
colors=[.73 .32 .08;.02 .40 .43;.31 .34 .61];style={'--','-',':'};
plot(ax,x,y,'LineStyle',style{k},'Marker',marker,'MarkerSize',5,'Color',colors(k,:), ...
    'MarkerFaceColor','w','LineWidth',2);
end

function finish(ax,name,xname,yname,range)
grid(ax,'on');xlim(ax,range);title(ax,name,'FontSize',13);xlabel(ax,xname);ylabel(ax,yname);
ax.GridAlpha=.13;ax.XColor=[.19 .26 .33];ax.YColor=ax.XColor;ax.Box='off';ax.TickDir='out';
end

function saveFig(fig,out,name)
exportgraphics(fig,fullfile(out,name),'Resolution',138,'BackgroundColor','white');
end
