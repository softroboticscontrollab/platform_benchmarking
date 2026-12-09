%% environment_feasibilityLM.m
% Task-dependent triangular inner approximations, one per calibrated limb.
% Positive/negative symmetry is an assumed model, not a hardware validation.
clear; clc; close all;

%% Parameters
c.l1=0.122; c.l2=0.122;
c.k1=147.55762; c.k2=253.56177;
c.F_max=0.16; c.k_env=11.16;
V=[0.35,0.0322;0,0.159627;0,-0.1963;0.35,0.00577];
[H,h]=polygon_halfspaces(V);
k0=[c.k1;c.k2];
p_max=[200;200]; % equal chamber limits within each limb
q_min=deg2rad(1);
q2_fixed=deg2rad(1);
contact_margin=deg2rad(1);
force_factor=1.25; % limb 2 only
num_q=10001; num_tangents=10001;
q_search_max=deg2rad(90);
% Optional finite stiffness ceiling: reduces tangent search range, not
% necessarily apex stiffness. Inf leaves the exact angle-limited range.
load('input_feasibilityLM_results.mat','results');
convex=cell(2,1); environment=cell(2,1);
status=repmat({''},2,1);

%% Construct each limb in task order
for limb=1:2
    if numel(results)<limb || isempty(results{limb})
        status{limb}='Calibration unavailable';
        fprintf('\nLimb %d skipped: %s\n',limb,status{limb});
        continue;
    end
    if limb==2 && isempty(convex{1})
        status{limb}='Limb 1 contact configuration unavailable';
        fprintf('\nLimb 2 skipped: %s\n',status{limb});
        continue;
    end
    b=results{limb}.b(:); a=results{limb}.alpha(:);
    try
        map=reference_map(a,b,k0(limb),p_max(limb),q_min);
    catch ME
        status{limb}=ME.message;
        warning('Limb %d: %s',limb,ME.message); continue;
    end
    if limb==1
        fixed=q2_fixed;
        target=0;
        q_start=q_min;
    else
        % Keep limb 1 at its initial contact equilibrium, not its maximum.
        fixed=convex{1}.task_direction*convex{1}.q_contact;
        target=force_factor*c.F_max/c.k_env;
        q_start=abs(q2_fixed);
    end
    E=scan_environment(limb,fixed,q_start,q_search_max,num_q,H,h,c,map.q_max,target,contact_margin,q2_fixed);
    environment{limb}=E;
    plot_environment(E,limb,V,map.q_max,c,force_factor);
    fprintf('\nLIMB %d: maximum available bending %.4f deg\n',limb,rad2deg(map.q_max));
    for j=1:2
        fprintf('Direction %+d: contact %.4f deg, required %.4f deg, peak geometric force %.4f N, feasible %d\n',E(j).direction,rad2deg(E(j).q_contact),rad2deg(E(j).q_required),E(j).F_peak,E(j).feasible);
    end
    best=[]; sweeps=cell(2,1);
    for j=1:2
        if ~E(j).feasible, continue; end
        [candidate,sweeps{j}]=select_triangle(map,k0(limb),q_min,E(j),num_tangents);
        if ~isempty(candidate) && (isempty(best) || candidate.delta_z_contact>best.delta_z_contact)
            best=candidate;
        end
    end
    if isempty(best)
        status{limb}='No triangle satisfies the task bending requirement';
        warning('Limb %d: %s',limb,status{limb}); continue;
    end
    best.limb=limb; best.fixed_other_angle=fixed;
    best.alpha=a; best.b=b; best.map=map;
    best.sweeps=sweeps;
    best=validate_pressures(best,p_max(limb));
    convex{limb}=best; status{limb}='Constructed';
    plot_triangle(best,E,map,k0(limb),limb);
    fprintf('Selected direction %+d; tangent z %.4f\n',best.task_direction,best.z_tangent);
    fprintf('Maximum bending %.4f deg; maximum stiffness %.4f\n',rad2deg(best.q_max),best.z_max);
    fprintf('Stiffness increase at design contact %.2f %%\n',100*best.delta_z_contact/k0(limb));
    fprintf('Reconstructed pressure range %.6f to %.6f hPa\n',best.pressure_range);
end
save('environment_feasibilityLM_results.mat','convex','environment','status','c','H','h','q2_fixed','contact_margin','force_factor');
fprintf('\nResults saved.\n');

%% Local functions
function M=reference_map(a,b,k,P,qmin)
% General linear fractional map with opposite signed coefficients.
% In magnitude coordinates r=|v|, Q=r/z, write u = L*[r;Q].
% Select a branch where both pressure coefficients are nonnegative for
% z>=k, and each pressure increases with r at fixed z. The active pressure
% upper bound must have a convex decreasing r(z) boundary.
    A=[a.';b.'];
    assert(all(isfinite(A(:))) && rcond(A)>1e-12,'Singular or invalid input mapping.');
    assert(a(1)>0 && a(2)<0 && b(1)>0 && b(2)<0,'Expected opposite signed chamber coefficients.');
    M=[];
    for sigma=[-1,1]
        L=A\(sigma*eye(2));
        % At fixed z, u_j=r*(L(j,1)+L(j,2)/z).
        % Nonnegativity on [k,infinity) follows from endpoint checks.
        if any(L(:,1)<-1e-10) || any(L(:,1)+L(:,2)/k<-1e-10), continue; end
        % For this branch the dominant chamber must bound the other
        % throughout z>=k. Equal pressure limits are assumed.
        for j=1:2
            other=3-j;
            if L(j,1)<=0 || L(j,2)>=0, continue; end
            if L(j,1)-L(other,1)<-1e-10 || (L(j,1)-L(other,1))+(L(j,2)-L(other,2))/k<-1e-10, continue; end
            C=L(j,1); D=L(j,2);
            if C*k+D<=0, continue; end
            qmax=P/(C*k+D);
            zend=(P/qmin-D)/C;
            if qmax<=qmin || zend<=k, continue; end
            M=struct('A',A,'L',L,'sigma',sigma,'C',C,'D',D,'P',P,'q_max',qmax,'z_end',zend,'active_chamber',j);
            return;
        end
    end
    error('No supported stiffening branch above baseline. Check calibration or use a more general inner approximation.');
end

function E=scan_environment(limb,fixed,qstart,qend,N,H,h,c,qmax,target,margin,q2fixed)
    Q=linspace(qstart,qend,N);
    E=struct([]);
    for j=1:2
        sigma=2*j-3;
        ee=zeros(2,N); pen=zeros(1,N);
        for i=1:N
            if limb==1, q=[sigma*Q(i);fixed]; else, q=[fixed;sigma*Q(i)]; end
            ee(:,i)=pcc_ee(q,c.l1,c.l2);
            pen(i)=max(H*ee(:,i)-h);
        end
        qc=first_crossing(Q,pen,0);
        qf=first_crossing(Q,pen,c.F_max/c.k_env);
        if limb==1
            qr=qc+margin;
            % Require an approach from free space and a contact margin.
            valid=isfinite(qc) && pen(1)<0 && qr<=qmax && qr<=qend && interp1(Q,pen,qr)>=0;
        else
            % Limb 2 starts at +1 deg in the actual task. A negative
            % branch would require a separate zero-crossing strategy.
            qr=first_crossing(Q,pen,target);
            % If already in contact at the start, use that configuration.
            valid=isfinite(qc) && isfinite(qr) && qr>=qc && qr<=qmax && sigma==sign(q2fixed) && pen(1)<=c.F_max/c.k_env;
        end
        reachable=Q<=qmax;
        E(j).direction=sigma; E(j).q_mag=Q; E(j).ee=ee;
        E(j).penetration=pen; E(j).F_env=c.k_env*max(0,pen);
        E(j).q_contact=qc; E(j).q_force_limit=qf; E(j).q_required=qr;
        E(j).realizable=reachable; E(j).feasible=valid;
        E(j).F_peak=max([0,E(j).F_env(reachable)]);
    end
end

function [B,T]=select_triangle(M,k,qmin,E,N)
    % r_boundary=P*z/(C*z+D), convex decreasing for D<0.
    zt=linspace(k,M.z_end,N);
    rt=M.P*zt./(M.C*zt+M.D);
    m=-M.P*M.D./(M.C*zt+M.D).^2;
    d=rt+m.*zt;
    qmax=(d-m*k)/k;
    zmax=d./(m+qmin);
    qc=max(qmin,E.q_contact);
    zc=d./(m+qc);
    valid=qmax>=E.q_required & qmax>=qc & zmax>k & zc>=k;
    T=struct('z_tangent',zt,'q_max',qmax,'z_max',zmax,'delta_z_contact',zc-k,'valid',valid);
    B=[]; ids=find(valid);
    if isempty(ids), return; end
    [~,ii]=max(zc(ids)); i=ids(ii);
    B.k0=k; B.q_min=qmin; B.z_tangent=zt(i); B.r_tangent=rt(i);
    B.m_t=m(i); B.d_t=d(i); B.q_max=qmax(i); B.z_max=zmax(i);
    B.q_contact=E.q_contact; B.q_force_limit=E.q_force_limit; B.q_required=E.q_required;
    B.task_direction=E.direction; B.z_contact_max=zc(i);
    B.delta_z_contact=zc(i)-k; B.delta_z_max=zmax(i)-k;
    B.z_required_max=d(i)/(m(i)+E.q_required);
    B.delta_z_required=B.z_required_max-k;
    B.z_force_limit_max=NaN; B.delta_z_force_limit=NaN;
    if isfinite(E.q_force_limit) && E.q_force_limit>=qmin && E.q_force_limit<=B.q_max
        B.z_force_limit_max=d(i)/(m(i)+E.q_force_limit);
        B.delta_z_force_limit=B.z_force_limit_max-k;
    end
    B.vertices_mag=[d(i)-m(i)*k,k;qmin*k,k;qmin*zmax(i),zmax(i)];
    R=diag([-1,1]); B.vertices_pos=B.vertices_mag; B.vertices_neg=B.vertices_mag*R;
    B.A_mag=[0,-1;-1,qmin;1,m(i)]; B.A_pos=B.A_mag; B.A_neg=B.A_mag*R;
    B.d=[-k;0;d(i)];
end

function B=validate_pressures(B,P)
    % Analytic containment follows from tangent below convex boundary.
    % Sample interior as an additional numerical check.
    U=zeros(2,5151); n=0; V=B.vertices_mag;
    for i=0:100
        for j=0:100-i
            w=(i*V(1,:)+j*V(2,:)+(100-i-j)*V(3,:)).'/100;
            n=n+1; U(:,n)=B.map.L*[w(1);w(1)/w(2)];
        end
    end
    assert(all(U(:)>=-1e-6 & U(:)<=P+1e-6),'Pressure validation failed.');
    B.pressure_range=[min(U(:)),max(U(:))]; B.pressure_validation_passed=true;
    % Reconstruction: u_ref=L*[abs(v);abs(v)/z]. Swap chambers if
    % sign(v) differs from map.sigma. Never command negative pressures.
end

function plot_environment(E,limb,V,qmax,c,force_factor)
    figure('Name',sprintf('Limb %d environment',limb)); tiledlayout(2,1);
    nexttile; hold on; K=convhull(V(:,1),V(:,2));
    patch(V(K,1),V(K,2),[.8,.8,.8],'FaceAlpha',.15,'DisplayName','Workspace');
    for j=1:2
        ix=E(j).realizable; plot(E(j).ee(1,ix),E(j).ee(2,ix),'LineWidth',1.5,'DisplayName',sprintf('Direction %+d',E(j).direction));
    end
    axis equal; grid on; xlabel('x (m)'); ylabel('y (m)'); legend('Location','best');
    nexttile; hold on;
    for j=1:2
        plot(rad2deg(E(j).q_mag),E(j).F_env,'LineWidth',1.5,'DisplayName',sprintf('Direction %+d',E(j).direction));
    end
    xline(rad2deg(qmax),'k--','DisplayName','Maximum realizable bending');
    yline(c.F_max,'r--','DisplayName','Force limit');
    if limb==2, yline(force_factor*c.F_max,'m--','DisplayName','Required geometric force'); end
    xlabel('Bending magnitude (deg)'); ylabel('Geometric force (N)'); grid on; legend('Location','best');
end

function plot_triangle(B,E,M,k,limb)
    figure('Name',sprintf('Limb %d convex subsets',limb)); hold on;
    z=linspace(k,M.z_end,2000); r=M.P*z./(M.C*z+M.D);
    for s=[-1,1]
        patch(s*[B.q_min*z,fliplr(r)],[z,fliplr(z)],[.7,.7,.7],'FaceAlpha',.15,'EdgeColor','none','HandleVisibility','off');
    end
    patch(B.vertices_neg(:,1),B.vertices_neg(:,2),[0,.447,.741],'FaceAlpha',.25,'DisplayName','Negative subset');
    patch(B.vertices_pos(:,1),B.vertices_pos(:,2),[.85,.325,.098],'FaceAlpha',.25,'DisplayName','Positive subset');
    plot([-B.r_tangent,B.r_tangent],[B.z_tangent,B.z_tangent],'ko','MarkerFaceColor','k','DisplayName','Tangency');
    zz=linspace(k,B.z_max,500);
    for j=1:2
        if isfinite(E(j).q_contact), plot(E(j).direction*E(j).q_contact*zz,zz,'g--','HandleVisibility','off'); end
    end
    plot(B.task_direction*B.q_required*zz,zz,'m--','DisplayName','Required bending');
    yline(k,'k:','DisplayName','Baseline'); xlim(1.1*[-r(1),r(1)]); ylim([.95*k,1.1*B.z_max]);
    xlabel('v'); ylabel('z'); grid on; legend('Location','best');
    figure('Name',sprintf('Limb %d stiffness authority',limb)); tiledlayout(2,1);
    nexttile; hold on;
    T=B.sweeps{find([E.direction]==B.task_direction,1)};
    plot(T.z_tangent,rad2deg(T.q_max),'LineWidth',1.5); yline(rad2deg(B.q_required),'r--'); xline(B.z_tangent,'k--');
    xlabel('Tangency stiffness'); ylabel('Maximum bending (deg)'); grid on;
    nexttile; hold on; Q=linspace(B.q_min,B.q_max,1000); Z=B.d_t./(Q+B.m_t);
    patch([rad2deg(Q),fliplr(rad2deg(Q))],[k*ones(size(Q)),fliplr(Z)],[0,.447,.741],'FaceAlpha',.2,'EdgeColor','none');
    plot(rad2deg(Q),Z,'LineWidth',1.5); xline(rad2deg(B.q_contact),'g--'); xline(rad2deg(B.q_required),'m--');
    xlabel('Equilibrium bending magnitude (deg)'); ylabel('Available stiffness'); grid on;
end

function r=pcc_ee(q,l1,l2)
    [S1,C1]=pcc_terms(q(1)); [S2,C2]=pcc_terms(q(2));
    r=[l1*S1+l2*(cos(q(1))*S2-sin(q(1))*C2);l1*C1+l2*(sin(q(1))*S2+cos(q(1))*C2)];
end
function [S,C]=pcc_terms(q)
    if abs(q)<1e-6, S=1-q^2/6+q^4/120; C=q/2-q^3/24+q^5/720;
    else, S=sin(q)/q; C=(1-cos(q))/q; end
end
function [H,h]=polygon_halfspaces(V)
    K=convhull(V(:,1),V(:,2)); P=V(K(1:end-1),:); center=mean(P,1).'; N=size(P,1);
    H=zeros(N,2); h=zeros(N,1);
    for i=1:N
        a=P(i,:).'; e=P(mod(i,N)+1,:).'-a; n=[e(2);-e(1)]; n=n/norm(n); d=n.'*a;
        if n.'*center>d, n=-n; d=-d; end
        H(i,:)=n.'; h(i)=d;
    end
end
function q=first_crossing(Q,Y,target)
    q=NaN;
    if Y(1)>=target-1e-10, q=Q(1); return; end
    i=find(Y(1:end-1)<target & Y(2:end)>=target,1);
    if ~isempty(i), q=Q(i)+(target-Y(i))*(Q(i+1)-Q(i))/(Y(i+1)-Y(i)); end
end
