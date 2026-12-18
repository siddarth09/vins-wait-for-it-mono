%% EECE 5554 - VINS-Mono EuRoC MH_01_easy evaluation
% Local VIO vs pose-graph output from ONE run (loop closure enabled).
% Requires base MATLAB (R2020a or later for exportgraphics); no extra toolbox.
% Evaluate both estimates at common keyframe times, with no scale correction.
clear; clc; close all;

%% 1. Paths and evaluation settings
proj = fileparts(fileparts(fileparts(mfilename('fullpath'))));
runDir = fullfile(proj,'results','euroc','MH_01_easy'); % change to archived run if desired
analysisDir = fullfile(proj,'analysis','euroc');
figDir = fullfile(analysisDir,'figures');
if ~exist(figDir,'dir'), mkdir(figDir); end
refFile = fullfile(analysisDir,'groundtruth','MH_01_easy_groundtruth.csv');
matchTol = 0.001;       % seconds: loop-to-local timestamp matching
maxRefGap = 0.015;     % seconds: reject interpolation over reference gaps
rpeDelta = 1.0;        % seconds
rpeTol = 0.05;         % seconds: allowed deviation from the RPE interval
bagDuration = 184.043250775; % seconds, from ros2 bag info

%% 2. Read position and scalar-first quaternion columns
% VINS CSVs have trailing commas; only first eight columns are required.
G = readmatrix(refFile,'NumHeaderLines',1);
V = readmatrix(fullfile(runDir,'vins_result_no_loop.csv'));
L = readmatrix(fullfile(runDir,'vins_result_loop.csv'));
G = cleanPose(G,'reference'); V = cleanPose(V,'local VIO'); L = cleanPose(L,'pose graph');
% Subtract a common epoch before converting nanoseconds to seconds.
% IEEE double timestamp rounding at this epoch is ~256 ns, negligible here.
t0 = G(1,1);
tg = (G(:,1)-t0)*1e-9; tv = (V(:,1)-t0)*1e-9; tl = (L(:,1)-t0)*1e-9;
pg = G(:,2:4); pv = V(:,2:4); pl = L(:,2:4);
qg = continuousQuat(G(:,5:8)); qv = continuousQuat(V(:,5:8)); ql = continuousQuat(L(:,5:8));
fprintf('\nRaw pose counts: reference %d, local %d, graph %d\n',numel(tg),numel(tv),numel(tl));
fprintf('Time spans (s): reference %.3f, local %.3f, graph %.3f\n',rangeBasic(tg),rangeBasic(tv),rangeBasic(tl));
fprintf('Local VIO span / bag duration: %.2f%% (span, not verified tracking uptime)\n',100*rangeBasic(tv)/bagDuration);
fprintf('Largest local VIO output gap: %.4f s\n',max(diff(tv)));
fprintf('Local VIO gaps > 0.2 s: %d\n',nnz(diff(tv)>0.2+1e-6));

%% 3. Match actual graph keyframes to actual local poses
% Use graph timestamps as the common evaluation grid. No extrapolation.
iv = interp1(tv,(1:numel(tv))',tl,'nearest',NaN);
% Keep only matches inside reference and local support.
keep = isfinite(iv) & tl>=tg(1) & tl<=tg(end);
 il = find(keep); iv = iv(keep);
keep = abs(tv(iv)-tl(il))<=matchTol;
il = il(keep); iv = iv(keep);
% Reject timestamps inside unusually large gaps in the reference.
lo = interp1(tg,(1:numel(tg))',tl(il),'previous');
hi = interp1(tg,(1:numel(tg))',tl(il),'next');
keep = (tg(hi)-tg(lo))<=maxRefGap;
il = il(keep); iv = iv(keep);
assert(numel(il)>=10,'Too few matched poses; inspect time units and timestamps.');
assert(numel(unique(iv))==numel(iv),'Duplicate local matches; inspect timestamp spacing.');
t = tl(il); time = t-t(1);
Pgt = interp1(tg,pg,t,'linear');
Qgt = interp1(tg,qg,t,'linear'); Qgt = Qgt./sqrt(sum(Qgt.^2,2)); % normalized linear quaternion interpolation at ~200 Hz
Pvio = pv(iv,:); Ploop = pl(il,:); Qvio = qv(iv,:); Qloop = ql(il,:);
fprintf('\nCommon evaluation poses: %d of %d graph poses (%.2f%%)\n',numel(t),numel(tl),100*numel(t)/numel(tl));
fprintf('Common time span: %.3f s; largest VIO/graph time mismatch: %.6f s\n',rangeBasic(t),max(abs(tv(iv)-t)));

%% 4. Independent rigid SE(3) alignment, no scale fitting
% P_aligned = (R * P_original' + translation)' for column-vector convention.
% Fit each estimate on the SAME matched reference timestamps.
[Rv,dv] = rigidAlign(Pvio,Pgt); [Rl,dl] = rigidAlign(Ploop,Pgt);
Av = applyAlign(Pvio,Rv,dv); Al = applyAlign(Ploop,Rl,dl);
AvFull = applyAlign(pv,Rv,dv); AlFull = applyAlign(pl,Rl,dl);
fprintf('\nAlignment determinant: local %.6f, graph %.6f\n',det(Rv),det(Rl));
fprintf('Alignment scale: 1 (fixed)\n');

%% 5. Absolute trajectory error (ATE)
ev = sqrt(sum((Av-Pgt).^2,2)); el = sqrt(sum((Al-Pgt).^2,2));
ateV = rmsBasic(ev); ateL = rmsBasic(el);
if ateV>0, improvement = 100*(ateV-ateL)/ateV; else, improvement=NaN; end

%% 6. Relative pose error (RPE) at approximately one second
% For T=[R p;0 1], relative translation is R_i'*(p_j-p_i).
% Norm of the translation of (T_gt_i^-1*T_gt_j)^-1*(T_est_i^-1*T_est_j)
% equals the norm of the difference of these relative translations.
% Global rigid alignment cancels in relative pose; use original poses.
j = interp1(t,(1:numel(t))',t+rpeDelta,'nearest',NaN);
i = find(isfinite(j)); j = j(i);
keep = j>i & abs(t(j)-t(i)-rpeDelta)<=rpeTol;
i = i(keep); j = j(keep);
assert(~isempty(i),'No valid RPE pairs; inspect timing or adjust interval.');
dg = relativeTranslations(Pgt,Qgt,i,j);
dvR = relativeTranslations(Pvio,Qvio,i,j);
dlR = relativeTranslations(Ploop,Qloop,i,j);
rv = sqrt(sum((dvR-dg).^2,2)); rl = sqrt(sum((dlR-dg).^2,2));
fprintf('RPE pairs: %d, interval range %.3f to %.3f s\n',numel(i),min(t(j)-t(i)),max(t(j)-t(i)));

%% 7. Numerical summary and CSV exports
% Lengths use the same irregular common sample grid; do not interpret as
% full-rate path lengths or direct measurements of tracking uptime.
lenG = pathLength(Pgt); lenV = pathLength(Pvio); lenL = pathLength(Ploop);
metrics = {'Common poses';'Common duration (s)';'ATE RMSE (m)';'Mean position error (m)';...
    'Median position error (m)';'Max position error (m)';'RPE translation RMSE (m)';...
    'RPE pairs';'Matched-grid path length (m)';'Reference matched-grid path length (m)';...
    'Start-to-end displacement (m)';'Reference start-to-end displacement (m)'};
local = [numel(t);rangeBasic(t);ateV;mean(ev);median(ev);max(ev);rmsBasic(rv);numel(i);lenV;lenG;norm(Pvio(end,:)-Pvio(1,:));norm(Pgt(end,:)-Pgt(1,:))];
loop = [numel(t);rangeBasic(t);ateL;mean(el);median(el);max(el);rmsBasic(rl);numel(i);lenL;lenG;norm(Ploop(end,:)-Ploop(1,:));norm(Pgt(end,:)-Pgt(1,:))];
summary = table(metrics,local,loop,'VariableNames',{'Metric','Local_VIO','Pose_graph'});
disp(summary);
fprintf('ATE RMSE reduction (local to graph): %.2f%% (negative = worse)\n',improvement);
writetable(summary,fullfile(analysisDir,'euroc_metrics.csv'));
T = table(time,Pgt(:,1),Pgt(:,2),Pgt(:,3),Av(:,1),Av(:,2),Av(:,3),Al(:,1),Al(:,2),Al(:,3),ev,el,...
    'VariableNames',{'time_s','ref_x','ref_y','ref_z','vio_x','vio_y','vio_z','graph_x','graph_y','graph_z','vio_error_m','graph_error_m'});
writetable(T,fullfile(analysisDir,'euroc_matched_poses.csv'));
writetable(table(time(i),t(j)-t(i),rv,rl,'VariableNames',{'time_s','delta_s','vio_rpe_m','graph_rpe_m'}),fullfile(analysisDir,'euroc_rpe.csv'));

%% 8. Figures (common timestamps unless otherwise stated)
labels = {'Reference','Local VIO','Pose graph'};
c = [0.10 0.10 0.10; 0.85 0.33 0.10; 0.00 0.50 0.32];
F=figure('Name','Raw 3D trajectories','Color','w');
plot3(pg(:,1),pg(:,2),pg(:,3),'Color',c(1,:),'LineWidth',1.4); hold on;
plot3(pv(:,1),pv(:,2),pv(:,3),'Color',c(2,:)); plot3(pl(:,1),pl(:,2),pl(:,3),'Color',c(3,:));
axis equal; grid on; view(3); xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)'); title('Unaligned trajectories (full available data)'); legend(labels,'Location','best'); saveFig(F,figDir,'01_raw_3d');

F=figure('Name','Aligned 3D trajectories','Color','w');
plot3(Pgt(:,1),Pgt(:,2),Pgt(:,3),'Color',c(1,:),'LineWidth',1.8); hold on;
plot3(Av(:,1),Av(:,2),Av(:,3),'Color',c(2,:),'LineWidth',1.2); plot3(Al(:,1),Al(:,2),Al(:,3),'Color',c(3,:),'LineWidth',1.2);
axis equal; grid on; view(3); xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)'); title('SE(3)-aligned trajectories (common poses)'); legend(labels,'Location','best'); saveFig(F,figDir,'02_aligned_3d');

F=figure('Name','XY trajectories','Color','w');
plot(Pgt(:,1),Pgt(:,2),'Color',c(1,:),'LineWidth',1.8); hold on;
plot(Av(:,1),Av(:,2),'Color',c(2,:),'LineWidth',1.2); plot(Al(:,1),Al(:,2),'Color',c(3,:),'LineWidth',1.2);
axis equal; grid on; xlabel('X (m)'); ylabel('Y (m)'); title('Top-down trajectory comparison'); legend(labels,'Location','best'); saveFig(F,figDir,'03_aligned_xy');

F=figure('Name','XYZ vs time','Color','w'); tiledlayout(3,1,'TileSpacing','compact');
xyz={'X (m)','Y (m)','Z (m)'};
for k=1:3
    nexttile; plot(time,Pgt(:,k),'Color',c(1,:),'LineWidth',1.4); hold on;
    plot(time,Av(:,k),'Color',c(2,:)); plot(time,Al(:,k),'Color',c(3,:)); grid on; ylabel(xyz{k});
    if k==1, title('Aligned position components'); legend(labels,'Location','best'); end
    if k==3, xlabel('Time from first common pose (s)'); end
end
saveFig(F,figDir,'04_position_components');

F=figure('Name','Absolute position error','Color','w');
plot(time,ev,'Color',c(2,:),'LineWidth',1.2); hold on; plot(time,el,'Color',c(3,:),'LineWidth',1.2);
grid on; xlabel('Time from first common pose (s)'); ylabel('Position error (m)'); title('Absolute position error vs time'); legend(labels(2:3),'Location','best'); saveFig(F,figDir,'05_ate_vs_time');

F=figure('Name','ATE RMSE','Color','w'); b=bar([ateV ateL],'FaceColor','flat'); b.CData=c(2:3,:);
set(gca,'XTick',1:2,'XTickLabel',labels(2:3)); ylabel('ATE RMSE (m)'); title(sprintf('ATE RMSE: reduction %.2f%%',improvement)); grid on; saveFig(F,figDir,'06_ate_rmse');

F=figure('Name','Relative pose error','Color','w');
plot(time(i),rv,'Color',c(2,:),'LineWidth',1.2); hold on; plot(time(i),rl,'Color',c(3,:),'LineWidth',1.2);
grid on; xlabel('Time from first common pose (s)'); ylabel('Relative translation error (m)'); title('RPE: approximately 1-second interval'); legend(labels(2:3),'Location','best'); saveFig(F,figDir,'07_rpe_vs_time');

F=figure('Name','Position error CDF','Color','w');
stairs([0;sort(ev)],[0;(1:numel(ev))'/numel(ev)],'Color',c(2,:),'LineWidth',1.5); hold on;
stairs([0;sort(el)],[0;(1:numel(el))'/numel(el)],'Color',c(3,:),'LineWidth',1.5);
grid on; xlabel('Position error (m)'); ylabel('Fraction of common poses'); title('Empirical cumulative distribution of position error'); legend(labels(2:3),'Location','best'); saveFig(F,figDir,'08_error_cdf');
fprintf('\nSaved metrics, matched poses, RPE and 8 figures in %s\n',analysisDir);

%% Local functions
function X=cleanPose(X,name)
    assert(size(X,2)>=8,'Expected >=8 numeric columns in %s.',name);
    X=X(:,1:8); valid=all(isfinite(X),2)&X(:,1)>0&sqrt(sum(X(:,5:8).^2,2))>0;
    if any(~valid), warning('%s: removed %d invalid rows.',name,nnz(~valid)); end
    X=X(valid,:); assert(size(X,1)>=2,'Not enough poses in %s.',name);
    if any(diff(X(:,1))<0), warning('%s: timestamps out of order; sorting.',name); end
    X=sortrows(X,1); [~,idx]=unique(X(:,1),'last');
    if numel(idx)~=size(X,1), warning('%s: duplicate timestamps; keeping last row.',name); end
    X=X(idx,:); assert(size(X,1)>=2,'Not enough unique poses in %s.',name);
    assert(median(X(:,1))>1e17,'Expected epoch nanoseconds in %s.',name);
end
function Q=continuousQuat(Q)
    Q=Q./sqrt(sum(Q.^2,2));
    for k=2:size(Q,1), if dot(Q(k-1,:),Q(k,:))<0, Q(k,:)=-Q(k,:); end, end
end
function [R,d]=rigidAlign(P,G)
    mp=mean(P,1); mg=mean(G,1); H=(P-mp)'*(G-mg);
    [U,~,V]=svd(H); D=eye(3); D(3,3)=sign(det(V*U')); R=V*D*U'; d=mg'-R*mp';
end
function A=applyAlign(P,R,d), A=(R*P'+d)'; end
function x=rmsBasic(x), x=sqrt(mean(x.^2)); end
function s=rangeBasic(t), s=t(end)-t(1); end
function s=pathLength(P), s=sum(sqrt(sum(diff(P,1,1).^2,2))); end
function D=relativeTranslations(P,Q,i,j)
    D=zeros(numel(i),3);
    for k=1:numel(i)
        R=quatRotation(Q(i(k),:)); D(k,:)=(R'*(P(j(k),:)-P(i(k),:))')';
    end
end
function R=quatRotation(q)
    q=q/norm(q); w=q(1); x=q(2); y=q(3); z=q(4);
    R=[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y);...
       2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x);...
       2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)];
end
function saveFig(F,folder,name)
    exportgraphics(F,fullfile(folder,[name '.png']),'Resolution',250);
end
