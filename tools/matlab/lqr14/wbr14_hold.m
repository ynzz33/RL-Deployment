function holdResults = wbr14_hold(results)
% 附加长时对照。可直接执行 wbr14_hold() 读取最近一次 run_lqr14 的已生成增益。
if nargin==0
    cfg = wbr14_config();
    results = load(fullfile(cfg.out,'results.mat'),'config','bank');
    results.config.out = cfg.out;
end
p=results.config; bank=results.bank;
assert(bank.roll==p.roll);
% 1 m/s 持续 6 s，随后松杆 7.6 s。另测高姿态受扰及静置。
time=(0:round(14/p.dt)-1)*p.dt;
n=numel(time);
methods=["Stock10","StockQR","SplitQR","FullQR"];
part=cell(3,numel(methods),3);
for i=1:3
    H=[.235 .235 .285];
    name=["cruise" "idle" "highReturn"];
    x = wbr14_trim(H(i),p);
    speed=zeros(1,n);
    if i==1, speed(time>=.4 & time<6.4)=1; end
    if i==3, x(11)=-.052; x(12)=.12; end
    t=struct('name',name(i),'x',x,'time',time,'speed',speed,'yaw',zeros(1,n), ...
        'command',H(i)*ones(1,n),'height',[H(i)*ones(1,n);zeros(1,n)],'load',zeros(7,n));
    for k=1:3
        values=[min(p.sweep) p.roll max(p.sweep)]; actual=p; actual.roll=values(k);
        for j=1:numel(methods)
            [row,tr]=wbr14_sim(actual,bank,t,methods(j));
            endsec=tr.time>=13;
            row.preReleaseMps=mean(tr.state(2,tr.time>=5.9 & tr.time<6.4));
            row.lastVabsMps=max(abs(tr.state(2,endsec)));
            row.lastPitchAbsDeg=max(abs(tr.state(9,endsec)))*180/pi;
            row.lastRollAbsDeg=max(abs(tr.state(11,endsec)))*180/pi;
            row.lastRangeMm=1000*(max(tr.state(1,endsec))-min(tr.state(1,endsec)));
            row.finalPositionM=tr.state(1,end);
            row.peakTravelM=max(abs(tr.state(1,:)));
            part{i,j,k}=row;
        end
    end
    fprintf('Long test %s complete\n',name(i));
end
holdResults=vertcat(part{:});
writetable(holdResults,fullfile(p.out,'hold.csv'));
disp(holdResults(holdResults.Irest==p.roll,{'test','method','preReleaseMps','lastVabsMps', ...
    'lastRangeMm','finalPositionM','finalHeightBiasMm'}));
end
