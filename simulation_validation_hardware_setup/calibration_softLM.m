function [b, calibration] = calibration_softLM(filename, limb, c, fit_alpha)
% Static origin-constrained fit and optional transient alpha identification.
% [b,cal] = calibration_softLM(filename,limb)
% [b,cal] = calibration_softLM(filename,limb,c,true)
if nargin<3, c=[]; end
if nargin<4 || isempty(fit_alpha), fit_alpha=false; end
if ~ismember(limb,[1 2]), error('Limb must be 1 or 2.'); end

%% Settings (static settings preserved)
p_min=0; p_max=200; pressure_tol=2; command_tol=1e-6;
dq_static_tol=0.002; min_hold_time=5; equilibrium_window=2;
min_static_samples=5; exclude_zero_command=true;
s.lb=[0.01;-10]; s.ub=[10;-0.01];
s.qeq_tol=deg2rad(2); s.q_tol=deg2rad(1);
s.min_samples=5; s.validation_fraction=0.20;
s.max_iterations=100; s.plot_results=true;
s.max_time=5; s.min_motion=deg2rad(0.5); s.z_min=1e-3;
s.max_gap=0.5; s.max_step=0.02;

%% Load data
if ~isfile(filename)
    resolved=which(filename);
    if isempty(resolved), error('Calibration file not found: %s',filename); end
    filename=resolved;
end
opts=detectImportOptions(filename,'NumHeaderLines',2,'VariableNamingRule','preserve');
data=readtable(filename,opts);
time=column(data,'Test time'); time=time-time(1);
if numel(time)<3, error('Insufficient experimental data.'); end
[p,cmd,baseline]=pressures(data,limb,command_tol);
q=column(data,sprintf('smoothed_q_%d',limb-1));
dq=column(data,sprintf('smoothed_dq_%d',limb-1));
q_deg=rad2deg(q);
valid=isfinite(time)&all(isfinite([p,cmd,q,dq]),2)& ...
    all(p>=p_min-pressure_tol & p<=p_max+pressure_tol,2);
plateau_id=cumsum([true;any(abs(diff(cmd,1,1))>command_tol,2)]);
ids=unique(plateau_id); n=numel(ids);
P_eq=nan(n,2); Q_eq=nan(n,1); plateau_valid=false(n,1);
static_sample_mask=false(size(time));

%% Static equilibrium extraction (one observation per plateau)
for k=1:n
    idx=find(plateau_id==ids(k));
    if exclude_zero_command && all(abs(cmd(idx(1),:))<command_tol), continue; end
    t_start=time(idx(1)); t_end=time(idx(end));
    if t_end-t_start<min_hold_time+equilibrium_window, continue; end
    win=idx(time(idx)>=t_end-equilibrium_window & time(idx)>=t_start+min_hold_time);
    if numel(win)<min_static_samples || ~all(valid(win)), continue; end
    if ~all(abs(dq(win))<=dq_static_tol), continue; end
    P_eq(k,:)=mean(p(win,:),1); Q_eq(k)=mean(q_deg(win));
    plateau_valid(k)=true; static_sample_mask(win)=true;
end
P=P_eq(plateau_valid,:); Q=Q_eq(plateau_valid);
if numel(Q)<3, error('Insufficient equilibrium points for limb %d.',limb); end
if rank(P)<2, error('Rank-deficient calibration data for limb %d.',limb); end
gamma=P\Q; Qpred=P*gamma; b=deg2rad(gamma(:));
ss=sum((Q-mean(Q)).^2); R2=NaN;
if ss>0, R2=1-sum((Q-Qpred).^2)/ss; end
calibration=struct('filename',filename,'limb',limb,'gamma_deg',gamma, ...
    'b_rad',b,'R2',R2,'RMSE_deg',sqrt(mean((Q-Qpred).^2)), ...
    'P1_static',P(:,1),'P2_static',P(:,2),'Q_static',Q,'Q_pred',Qpred, ...
    'num_plateaus',n,'num_valid_plateaus',sum(plateau_valid), ...
    'p1_zero',baseline(1),'p2_zero',baseline(2), ...
    'alpha',[],'alpha_fitted',false,'alpha_results',[]);
if ~fit_alpha, return; end

%% Optional transient identification
required={'alpha','k1','k2','l1','l2','m2','m6','damping'};
for k=1:numel(required)
    if ~isfield(c,required{k}), error('Missing c.%s',required{k}); end
end
if ~isequal(size(c.alpha),[2 4]), error('c.alpha must be 2x4.'); end
if isempty(which('fmincon')), error('Alpha fitting requires Optimization Toolbox (fmincon).'); end
if isempty(which('dynamics_softLM')), error('dynamics_softLM is not on the MATLAB path.'); end
ix=2*limb-1:2*limb; other=3-limb; ox=2*other-1:2*other;
if any(c.alpha(2,1:2)~=0) || any(c.alpha(1,3:4)~=0)
    error('This calibration assumes limb-local actuation (block diagonal c.alpha).');
end
U=zeros(numel(time),4); U(:,ix)=p;
[Uother,~,~]=pressures(data,other,command_tol); U(:,ox)=Uother;
X=[column(data,'smoothed_q_0'),column(data,'smoothed_q_1'), ...
   column(data,'smoothed_dq_0'),column(data,'smoothed_dq_1')];
qeq=p*b;
mask=valid & ~static_sample_mask & all(isfinite([X,U]),2) & ...
    all(U>=p_min-pressure_tol & U<=p_max+pressure_tol,2) & ...
    abs(qeq)>=s.qeq_tol & all(abs(X(:,1:2))>s.q_tol,2);
segments=struct('t',{},'u',{},'x',{},'plateau',{});
for k=1:n
    idx=find(plateau_id==ids(k));
    idx=idx(time(idx)<=time(idx(1))+s.max_time & mask(idx));
    if numel(idx)<s.min_samples, continue; end
    gaps=diff(time(idx));
    cuts=find(diff(idx)>1 | gaps<=0 | gaps>s.max_gap | ...
        diff(sign(qeq(idx)))~=0 | any(diff(sign(X(idx,1:2)),1,1)~=0,2));
    starts=[1;cuts+1]; stops=[cuts;numel(idx)];
    for j=1:numel(starts)
        ii=idx(starts(j):stops(j));
        if numel(ii)<s.min_samples || range_local(X(ii,limb))<s.min_motion, continue; end
        segments(end+1)=struct('t',time(ii)-time(ii(1)), ...
            'u',U(ii,:),'x',X(ii,:),'plateau',ids(k)); %#ok<AGROW>
    end
end
usable=unique([segments.plateau]);
if numel(usable)<3
    error(['Only %d usable transient plateaus. Both measured limb angles must stay ', ...
        'outside the PCC exclusion region; do not silently clamp angles.'],numel(usable));
end
nv=min(numel(usable)-2,max(1,round(s.validation_fraction*numel(usable))));
vi=unique(round(linspace(2,numel(usable),nv)));
isval=ismember([segments.plateau],usable(vi));
train=segments(~isval); val=segments(isval);
A=[]; Phi=[];
for k=1:numel(train)
    u=train(k).u(:,ix); qe=u*b;
    A=[A;-u./qe]; %#ok<AGROW>
    Phi=[Phi;(1-train(k).x(:,limb)./qe).*u]; %#ok<AGROW>
end
if rank(Phi)<2, error('Transient regressor is rank deficient.'); end
rhs=-s.z_min*ones(size(A,1),1);
a_original=c.alpha(limb,ix).';
opt=optimoptions('fmincon','Algorithm','sqp','Display','none', ...
    'MaxIterations',s.max_iterations,'MaxFunctionEvaluations',20*s.max_iterations, ...
    'FiniteDifferenceStepSize',1e-4,'OutputFcn',@progress);
a0=a_original;
if any(A*a0>rhs) || any(a0<s.lb | a0>s.ub)
    [a0,~,flag]=fmincon(@(a)sum((a-a_original).^2),a0,A,rhs,[],[],s.lb,s.ub,[], ...
        optimoptions('fmincon','Display','none','Algorithm','sqp'));
    if flag<=0 || any(A*a0>rhs+1e-7), error('No feasible initial alpha found.'); end
end
history=[];
fprintf('\nLimb %d alpha calibration: %d training, %d validation segments\n',limb,numel(train),numel(val));
fprintf('Transient regressor condition number: %.4g\n',cond(Phi));
initial=evaluate(a_original,train,b,limb,c,s);
initial_val=evaluate(a_original,val,b,limb,c,s);
start=evaluate(a0,train,b,limb,c,s);
if ~all(start.success), error('Initial feasible alpha cannot simulate all training segments. Check model and singularities.'); end
[a,J,flag,out]=fmincon(@(a)objective(a,train,b,limb,c,s),a0,A,rhs,[],[],s.lb,s.ub,[],opt);
final=evaluate(a,train,b,limb,c,s); final_val=evaluate(a,val,b,limb,c,s);
if flag<=0 || ~all(final.success) || any(A*a>rhs+1e-7) || any(a<s.lb-1e-7 | a>s.ub+1e-7)
    error('Alpha optimization failed or did not converge (exit flag %d).',flag);
end
calibration.alpha=a; calibration.alpha_fitted=true;
calibration.alpha_results=struct('alpha_initial',a_original,'alpha_start',a0, ...
    'alpha_optimized',a,'objective',J,'exitflag',flag,'output',out, ...
    'training_initial',initial,'training_optimized',final, ...
    'validation_initial',initial_val,'validation_optimized',final_val, ...
    'training_segments',train,'validation_segments',val,'history',history, ...
    'regressor_condition',cond(Phi),'settings',s, ...
    'num_usable_plateaus',numel(usable),'num_excluded_plateaus',n-numel(usable), ...
    'validation_passed',all(final_val.success));
fprintf('Initial alpha:   [% .8f, % .8f]\n',a_original);
fprintf('Optimized alpha: [% .8f, % .8f]\n',a);
fprintf('Training RMSE:   %.6f -> %.6f deg\n',initial.RMSE_deg,final.RMSE_deg);
fprintf('Validation RMSE: %.6f -> %.6f deg\n',initial_val.RMSE_deg,final_val.RMSE_deg);
fprintf('Training segment RMSE min/max: %.6f / %.6f deg\n',min(final.segment_RMSE_deg),max(final.segment_RMSE_deg));
fprintf('Excluded plateaus: %d of %d\n',n-numel(usable),n);
if ~all(final_val.success), warning('Optimized alpha failed on %d validation segments.',sum(~final_val.success)); end
if s.plot_results, plot_results(train,val,initial,final,initial_val,final_val,history,limb); end
    function stop=progress(~,ov,state)
        stop=false;
        if strcmp(state,'iter')
            history(end+1,:)=[ov.iteration,rad2deg(sqrt(max(0,ov.fval)))];
            fprintf('Iteration %d | objective RMSE %.6f deg\n',history(end,:));
        end
    end
end

function y=column(data,name)
if ~ismember(name,data.Properties.VariableNames), error('Missing CSV column: %s',name); end
y=data.(name); y=y(:);
if ~isnumeric(y), error('CSV column %s must be numeric.',name); end
end

function [p,cmd,baseline]=pressures(data,limb,tol)
i=2*(limb-1);
raw=[column(data,sprintf('MPRpressure_%d',i)),column(data,sprintf('MPRpressure_%d',i+1))];
cmd=[column(data,sprintf('u_t(%d)',i)),column(data,sprintf('u_t(%d)',i+1))];
zero=all(abs(cmd)<tol,2)&all(isfinite(raw),2);
if ~any(zero), error('No zero-command samples for limb %d baseline.',limb); end
baseline=median(raw(zero,:),1,'omitnan'); p=raw-baseline;
end

function r=range_local(x)
r=max(x)-min(x);
end

function J=objective(a,segments,b,limb,c,s)
r=evaluate(a,segments,b,limb,c,s);
if all(r.success), J=mean(deg2rad(r.segment_RMSE_deg).^2); else, J=1e4; end
end

function r=evaluate(a,segments,b,limb,c,s)
n=numel(segments); r.success=false(n,1); r.segment_RMSE_deg=nan(n,1); r.X_sim=cell(n,1);
for k=1:n
    [x,ok]=simulate(a,segments(k),b,limb,c,s);
    r.success(k)=ok; r.X_sim{k}=x;
    if ok, r.segment_RMSE_deg(k)=rad2deg(sqrt(mean((x(:,limb)-segments(k).x(:,limb)).^2))); end
end
r.RMSE_deg=NaN;
if all(r.success), r.RMSE_deg=sqrt(mean(r.segment_RMSE_deg.^2)); end
end

function [x,ok]=simulate(a,seg,b,limb,c,s)
ix=2*limb-1:2*limb; z0=[c.k1;c.k2];
alpha=c.alpha; alpha(limb,ix)=a(:).';
qe=seg.u(:,ix)*b; z=seg.u(:,ix)*a(:)./qe;
x=nan(size(seg.x)); ok=false;
if any(~isfinite(z) | z<s.z_min-1e-8), return; end
F=cell(4,1);
for k=1:4, F{k}=griddedInterpolant(seg.t,seg.u(:,k),'linear','nearest'); end
opts=odeset('RelTol',1e-6,'AbsTol',1e-8,'MaxStep',s.max_step,'Events',@event);
try
    [t,xx]=ode15s(@rhs,seg.t,seg.x(1,:).',opts);
    if numel(t)~=numel(seg.t) || any(~isfinite(xx(:))) || any(any(abs(xx(:,1:2))<s.q_tol)), return; end
    x=xx; ok=true;
catch
    return;
end
    function dx=rhs(t,xstate)
        u=zeros(4,1);
        for j=1:4, u(j)=F{j}(t); end
        v=alpha*u; z=z0; z(limb)=v(limb)/(b.'*u(ix));
        [~,dx]=dynamics_softLM(xstate,c,[v;z]);
        if any(~isfinite(dx)), error('Nonfinite dynamics.'); end
    end
    function [value,isterminal,direction]=event(~,xstate)
        value=abs(xstate(1:2))-s.q_tol;
        isterminal=[1;1]; direction=[-1;-1];
    end
end

function plot_results(train,val,ri,rf,vi,vf,history,limb)
figure('Name',sprintf('Limb %d alpha trajectories',limb));
tiledlayout(2,1);
sets={train,val}; before={ri,vi}; after={rf,vf}; names={'Identification','Validation'};
for j=1:2
    nexttile; hold on; offset=0;
    for k=1:numel(sets{j})
        seg=sets{j}(k); t=seg.t+offset;
        plot(t,rad2deg(seg.x(:,limb)),'k','HandleVisibility','off');
        plot(t,rad2deg(before{j}.X_sim{k}(:,limb)),'--','Color',[.85 .33 .1],'HandleVisibility','off');
        plot(t,rad2deg(after{j}.X_sim{k}(:,limb)),'Color',[0 .45 .74],'HandleVisibility','off');
        offset=t(end)+0.2;
    end
    plot(nan,nan,'k','DisplayName','Measured'); plot(nan,nan,'--','Color',[.85 .33 .1],'DisplayName','Initial alpha');
    plot(nan,nan,'Color',[0 .45 .74],'DisplayName','Optimized alpha');
    legend('Location','best'); grid on; title(names{j}); ylabel('q (deg)'); xlabel('Concatenated segment time (s)');
end
figure('Name','Alpha segment RMSE'); tiledlayout(2,1);
for j=1:2
    nexttile; bar([before{j}.segment_RMSE_deg,after{j}.segment_RMSE_deg]);
    title(names{j}); xlabel('Segment'); ylabel('RMSE (deg)'); legend('Initial','Optimized'); grid on;
end
figure('Name','Alpha optimization convergence');
if ~isempty(history), plot(history(:,1),history(:,2),'o-'); end
xlabel('Iteration'); ylabel('Objective RMSE (deg)'); grid on;
end
