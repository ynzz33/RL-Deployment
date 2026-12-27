function modes=wbr14_stop_local(p,b,w)
% 冻结直立点的局部增量检验。包括原低通；固定参考、力补偿和 K，无饱和及参考切换。
% 驻车多一个有限位置积分状态；制动阶段平移坐标不反馈，排除其恒等模态。
H=[.17 .185 .205 .225 .235 .255 .275 .285 .30];
rows=cell(numel(H),numel(p.sweep),2);
for i=1:numel(H)
    [x,u]=wbr14_trim(H(i),p);
    K0=wbr14_axial(wbr14_lookup(b,[H(i);H(i)],[0;0],4),w);
    K1=K0;
    if w.stop.bankPage~=0
        K1=wbr14_axial(wbr14_lookup(b,[H(i);H(i)],[0;0],w.stop.bankPage),w);
    end
    for j=1:numel(p.sweep)
        a=p; a.roll=p.sweep(j);
        m=wbr14_linear(x,u,a);
        for delay=0:1
            K=K0;
            K(:,1)=w.stop.gain*K0(:,1);
            K(:,2)=w.stop.holdVel*K0(:,2);
            F=wbr14_loop(m,K,delay);
            if delay==0
                extra=[-m.Bd*K0(:,1);zeros(4,1)];
            else
                extra=[zeros(18,1);-K0(:,1)];
            end
            closed=[F extra; w.stop.integral*p.dt zeros(1,size(F,1)-1) 1];
            closed(1,:)=0;closed(1,1:2)=[1 p.dt];
            poles=zeros(1,3);
            for k=1:3
                K=K0+.5*(k-1)*(K1-K0);
                K(:,1)=0;K(:,2)=K(:,2)*w.stop.speedGain;
                A=wbr14_loop(m,K,delay);
                poles(k)=max(abs(eig(A(2:end,2:end))));
            end
            rows{i,j,delay+1}=[H(i),a.roll,delay,max(abs(eig(closed))),poles];
        end
    end
end
modes=array2table(vertcat(rows{:}),'VariableNames',{'H','Irest','delay','park','brakeK0','brakeMix','brakeK1'});
fprintf('Frozen upper pole moduli: '); fprintf(' %.9f',max(modes{:,4:end},[],1));fprintf('\n');
assert(all(isfinite(modes{:,4:end}),'all'));
end
