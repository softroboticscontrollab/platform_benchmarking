%% Transformed input feasibility -- independent limb calibration
clear; clc; close all;
main_dir = fileparts(mfilename('fullpath'));
basedir = fullfile(main_dir,'..');
addpath(genpath(basedir));
data_dir = fullfile(basedir,'soft_plotting_code','self_stiffening','data');
if isfolder(data_dir), addpath(data_dir); end

%% Configuration (match main_simulation_LM.m)
filename = {fullfile(data_dir,'ezloophw_self_stiffening_2026-11-12_modelcalib.csv'); ''};
% Set filename{2} to the second limb CSV when available.
alpha = [1 -1; 1 -1]; % Assumed actuation coefficients, one row per limb
p_min = [0 0; 0 0];
p_max = [200 200; 200 200];
pressure_step = 1; % hPa, visualization grid only
qeq_tol = 1e-4; % rad, provisional exclusion of ratio singularity
z_min = [0;0]; z_max = [Inf;Inf]; % optional additional stiffness limits
qeq_max = [Inf;Inf]; % optional validated absolute angle limits (rad)
p_tol = 1e-8; % numerical pressure tolerance (hPa)
c.k1 = 147.55762; c.k2 = 253.56177;
c.variable_stiffness = ~cellfun(@isempty,filename);
c.z_constant = [c.k1;c.k2];
c.v_constant = [60;c.k2*deg2rad(10)];
c.q_eq_des = deg2rad([30;10]);
c.z_step_values = [100 150 200 250;c.k2 c.k2 c.k2 c.k2];
c.z_step_duration = 5;
c.v_amplitude = [40;30]; c.v_period = [20;10];
c.v_offset = [60;50]; c.v_phase = [0;0];
c.z_nominal = [c.k1;c.k2]; c.z_amplitude = [75;0];
c.z_period = [10;10]; c.z_phase = [0;0];
% Keep limb 2 nominal inputs fixed for the original experiments, even
% when its calibration becomes available. Edit trajectory parameters later.
c.variable_stiffness = [true;false];
t = 0:0.01:20;
W = cell(3,1);
for j = 1:3
    c.trajectory_type = j;
    W{j} = zeros(4,numel(t));
    for k = 1:numel(t)
        W{j}(:,k) = w_nominal_trajectoryLM(t(k),c);
    end
end
results = cell(2,1);
colors = lines(3);

%% Characterize each limb independently
for i = 1:2
    if isempty(filename{i})
        fprintf('\nLimb %d: skipped (no calibration file).\n',i); continue;
    end
    file = filename{i};
    if ~isfile(file), file = which(file); end
    if isempty(file) || ~isfile(file)
        error('Calibration file for limb %d not found: %s',i,filename{i});
    end
    [b,cal] = calibration_softLM(file,i);
    b = b(:); a = alpha(i,:).'; A = [a.';b.'];
    % Normalize rows for conditioning check (different physical units).
    if any(vecnorm(A,2,2)==0) || rcond(A./vecnorm(A,2,2)) < 1e-10
        error('Limb %d: input transformation is singular or nearly singular.',i);
    end
    p1 = unique([p_min(i,1):pressure_step:p_max(i,1),p_max(i,1)]);
    p2 = unique([p_min(i,2):pressure_step:p_max(i,2),p_max(i,2)]);
    [P1,P2] = meshgrid(p1,p2); U = [P1(:).';P2(:).'];
    V = a.'*U; Q = b.'*U; Z = nan(size(V));
    defined = abs(Q)>=qeq_tol;
    Z(defined) = V(defined)./Q(defined);
    valid = defined & isfinite(Z) & Z>0 & Z>=z_min(i) & Z<=z_max(i) & abs(Q)<=qeq_max(i);
    if ~any(valid), error('Limb %d: no valid grid samples.',i); end
    Urec = A\[V(valid);V(valid)./Z(valid)];
    reconstruction_error = max(abs(Urec-U(:,valid)),[],'all');
    fprintf('\nLIMB %d\n',i);
    fprintf('b (rad/hPa): [% .8g, % .8g]\n',b);
    fprintf('alpha: [% .8g, % .8g]\n',a);
    fprintf('Valid grid samples: %d / %d\n',nnz(valid),numel(valid));
    fprintf('Sampled v range: [%g, %g]\n',min(V(valid)),max(V(valid)));
    fprintf('Sampled z range: [%g, %g]\n',min(Z(valid)),max(Z(valid)));
    fprintf('Maximum inverse reconstruction error: %.3e hPa\n',reconstruction_error);
    r = struct('limb',i,'filename',file,'calibration',cal,'A',A,'alpha',a,'b',b, ...
        'pressure_min',p_min(i,:).','pressure_max',p_max(i,:).', ...
        'qeq_tol',qeq_tol,'qeq_max',qeq_max(i),'z_min',z_min(i),'z_max',z_max(i), ...
        'U',U,'v',V,'z',Z,'qeq',Q,'valid',valid,'reconstruction_error',reconstruction_error);
    %% Pressure space
    figure('Name',sprintf('Limb %d - Pressure space',i),'Color','w');
    scatter(U(1,~valid),U(2,~valid),5,[.8 .8 .8],'filled'); hold on;
    scatter(U(1,valid),U(2,valid),7,rad2deg(Q(valid)),'filled');
    cb=colorbar; cb.Label.String='Equilibrium angle (deg)';
    xlabel('p^+ (hPa)'); ylabel('p^- (hPa)'); title(sprintf('Limb %d: admissible pressure samples',i)); axis equal tight; grid on;
    %% Transformed space
    figure('Name',sprintf('Limb %d - Transformed space',i),'Color','w');
    scatter(V(valid),Z(valid),7,rad2deg(Q(valid)),'filled');
    cb=colorbar; cb.Label.String='Equilibrium angle (deg)';
    xlabel('v'); ylabel('z'); title(sprintf('Limb %d: sampled feasible inputs',i)); grid on;
    ylim([0 500]);
    %% Three-dimensional representation
    figure('Name',sprintf('Limb %d - 3D feasibility',i),'Color','w');
    scatter3(V(valid),Z(valid),rad2deg(Q(valid)),7,rad2deg(Q(valid)),'filled');
    xlabel('v'); ylabel('z'); zlabel('Equilibrium angle (deg)'); grid on; view(3);
    title(sprintf('Limb %d: transformed inputs and equilibrium',i));
    ylim([0 500]);
    %% Check nominal trajectories using exact inverse, not grid membership
    fig = figure('Name',sprintf('Limb %d - Nominal feasibility',i),'Color','w');
    scatter(V(valid),Z(valid),5,[.75 .75 .75],'filled','DisplayName','Feasible grid'); hold on;
    xlabel('v'); ylabel('z'); grid on;
    title(sprintf('Limb %d: nominal trajectories',i));
    figp = figure('Name',sprintf('Limb %d - Reconstructed pressures',i),'Color','w');
    tl = tiledlayout(figp,3,1,'TileSpacing','compact');
    for j=1:3
        v=W{j}(i,:); z=W{j}(i+2,:);
        qeq=nan(size(v)); p=nan(2,numel(v));
        ok=isfinite(v)&isfinite(z)&z>0;
        qeq(ok)=v(ok)./z(ok); p(:,ok)=A\[v(ok);qeq(ok)];
        pressure_ok=all(isfinite(p)&p>=p_min(i,:).'-p_tol & p<=p_max(i,:).'+p_tol,1);
        feasible=ok & pressure_ok & abs(qeq)>=qeq_tol & abs(qeq)<=qeq_max(i) & z>=z_min(i) & z<=z_max(i);
        fprintf('Trajectory %d: %.2f%% feasible samples (%d/%d)\n',j,100*mean(feasible),nnz(feasible),numel(t));
        figure(fig); plot(v,z,'Color',colors(j,:),'LineWidth',1.5,'DisplayName',sprintf('Trajectory %d',j));
        scatter(v(~feasible),z(~feasible),12,'r','x','HandleVisibility','off');
        ax=nexttile(tl); plot(ax,t,p(1,:),t,p(2,:),'LineWidth',1.1); hold(ax,'on');
        for h=unique([p_min(i,:),p_max(i,:)])
            yline(ax,h,'k--','HandleVisibility','off');
        end
        ylabel(ax,'Pressure (hPa)'); title(ax,sprintf('Trajectory %d',j)); grid(ax,'on');
        legend(ax,'p^+','p^-','Location','best');
        r.trajectory(j)=struct('t',t,'v',v,'z',z,'qeq',qeq,'pressure',p,'feasible',feasible);
    end
    figure(fig); scatter(nan,nan,12,'r','x','DisplayName','Infeasible samples'); legend('Location','best');
    xlabel(tl,'Time (s)');
    ylim([0 500]);
    results{i}=r;
end
%% Save independently of the main simulation
output_file=fullfile(main_dir,'input_feasibilityLM_results.mat');
save(output_file,'results','c','alpha','filename','p_min','p_max','qeq_tol','qeq_max','z_min','z_max');
fprintf('\nSaved feasibility results: %s\n',output_file);
