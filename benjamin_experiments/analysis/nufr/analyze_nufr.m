%% NUFR-M3F: VINS-Mono trajectory and continuity analysis
% Half-speed merged recording; no external reference trajectory available.
% All times are sensor/dataset seconds, not wall-clock playback seconds.
% Compare local VIO and pose-graph estimates from the SAME run at matched
% timestamps. No spatial alignment or scaling is applied: both outputs are
% assumed to be expressed in the shared VINS world frame for this run.
% Their separation is NOT localization error or ground-truth ATE/RPE.
clear; clc; close all;

%% 1. Paths and experiment settings
proj = fileparts(fileparts(fileparts(mfilename('fullpath'))));
runDir = fullfile(proj,'results','nufr','NU_all_bags_half_speed');
outDir = fullfile(proj,'analysis','nufr');
figDir = fullfile(outDir,'figures');
if ~isfolder(figDir), mkdir(figDir); end
bagDuration = 112.529886822;
bagStartNs = 1678810394000280932; % double resolution ~256 ns here
playbackRate = 0.5;
matchTol = 0.001; % seconds; timestamps may be rounded in VINS CSVs
cLocal = [0.85 0.33 0.10]; cGraph = [0.00 0.50 0.35];

%% 2. Import and validate trajectories
local = readmatrix(fullfile(runDir,'vins_result_no_loop.csv'));
graph = readmatrix(fullfile(runDir,'vins_result_loop.csv'));
assert(size(local,2)>=11 && size(graph,2)>=8,'Unexpected VINS CSV format.');
assert(all(all(isfinite(local(:,1:11)))) && all(all(isfinite(graph(:,1:8)))), ...
    'Missing or nonfinite required data in trajectory files.');
assert(size(local,1)>1 && size(graph,1)>1,'Not enough poses.');
% Subtract a shared epoch before converting to seconds to avoid plotting
% large absolute timestamps. Rounding at the original epoch is negligible
% compared with the 1 ms association tolerance.
tL = (local(:,1)-bagStartNs)*1e-9;
tG = (graph(:,1)-bagStartNs)*1e-9;
pL = local(:,2:4); pG = graph(:,2:4);
vL = local(:,9:11); speed = vecnorm(vL,2,2);
dtL = diff(tL); dtG = diff(tG);
assert(all(dtL>0) && all(dtG>0),'Non-increasing timestamps: inspect resets/duplicates before analysis.');

%% 3. Match graph keyframes to nearest local VIO pose
% Matching is one-to-one; no interpolation across possible tracking gaps.
idx = interp1(tL,(1:numel(tL))',tG,'nearest',NaN);
valid = isfinite(idx);
matchError = NaN(size(tG));
matchError(valid) = abs(tL(idx(valid))-tG(valid));
valid = valid & matchError<=matchTol;
ig = find(valid); il = idx(valid);
assert(numel(ig)>1,'Too few common poses. Check timestamps.');
assert(numel(unique(il))==numel(il),'Duplicate local pose association.');
t = tG(ig);
pl = pL(il,:); pg = pG(ig,:);
delta = pg-pl;
separation = vecnorm(delta,2,2);

%% 4. Compute geometry, continuity and same-time discrepancies
pathLength = @(p) sum(vecnorm(diff(p,1,1),2,2));
displacement = @(p) norm(p(end,:)-p(1,:));
spanL = tL(end)-tL(1); spanG = tG(end)-tG(1);
metrics = {
    'Bag duration', bagDuration, 's';
    'Playback rate', playbackRate, 'x';
    'Local VIO poses', numel(tL), 'poses';
    'Pose graph poses', numel(tG), 'poses';
    'Local VIO duration', spanL, 's';
    'Pose graph duration', spanG, 's';
    'Local VIO span / bag duration', 100*spanL/bagDuration, '%';
    'First local output relative to bag start', tL(1), 's';
    'Last local output to bag end', bagDuration-tL(end), 's';
    'Local median output interval', median(dtL), 's';
    'Local average output rate', (numel(tL)-1)/spanL, 'Hz';
    'Local maximum output gap', max(dtL), 's';
    'Local gaps greater than 0.2 s', sum(dtL>0.200001), 'gaps';
    'Graph median keyframe interval', median(dtG), 's';
    'Graph maximum keyframe interval', max(dtG), 's';
    'Local full path length', pathLength(pL), 'm';
    'Graph full path length', pathLength(pG), 'm';
    'Local full start-to-end displacement', displacement(pL), 'm';
    'Graph full start-to-end displacement', displacement(pG), 'm';
    'Local vertical range', max(pL(:,3))-min(pL(:,3)), 'm';
    'Graph vertical range', max(pG(:,3))-min(pG(:,3)), 'm';
    'Local vertical RMS change from first pose', sqrt(mean((pL(:,3)-pL(1,3)).^2)), 'm';
    'Mean estimated speed (pose samples)', mean(speed), 'm/s';
    'Maximum estimated speed', max(speed), 'm/s';
    'Common poses', numel(t), 'poses';
    'Matched graph poses', 100*numel(t)/numel(tG), '%';
    'Common duration', t(end)-t(1), 's';
    'Maximum timestamp mismatch', max(matchError(valid)), 's';
    'Local matched path length', pathLength(pl), 'm';
    'Graph matched path length', pathLength(pg), 'm';
    'Local matched start-to-end displacement', displacement(pl), 'm';
    'Graph matched start-to-end displacement', displacement(pg), 'm';
    'Mean local/graph separation', mean(separation), 'm';
    'Median local/graph separation', median(separation), 'm';
    'RMS local/graph separation', sqrt(mean(separation.^2)), 'm';
    'Maximum local/graph separation', max(separation), 'm';
    'Final common-pose separation', separation(end), 'm';
    };
T = table(string(metrics(:,1)),cell2mat(metrics(:,2)),string(metrics(:,3)), ...
    'VariableNames',{'Metric','Value','Unit'});
fprintf('\nNUFR merged recording — half-speed run\n');
disp(T);
fprintf('No external reference: separation is NOT localization error.\n');
fprintf('Keyframe spacing is not a measure of tracker uptime.\n');
writetable(T,fullfile(outDir,'nufr_metrics.csv'));
M = table(t,tL(il),matchError(valid),pl(:,1),pl(:,2),pl(:,3), ...
    pg(:,1),pg(:,2),pg(:,3),delta(:,1),delta(:,2),delta(:,3),separation, ...
    'VariableNames',{'graph_time_s','local_time_s','time_mismatch_s', ...
    'local_x_m','local_y_m','local_z_m','graph_x_m','graph_y_m','graph_z_m', ...
    'delta_x_m','delta_y_m','delta_z_m','separation_m'});
writetable(M,fullfile(outDir,'nufr_matched_poses.csv'));

%% 5. Export six figures
f = figure('Color','w','Name','3D trajectory');
plot3(pL(:,1),pL(:,2),pL(:,3),'-','Color',cLocal,'LineWidth',1.5); hold on;
plot3(pG(:,1),pG(:,2),pG(:,3),'--','Color',cGraph,'LineWidth',1.5);
plot3(pL(1,1),pL(1,2),pL(1,3),'ko','MarkerFaceColor','k');
plot3(pL(end,1),pL(end,2),pL(end,3),'ks','MarkerFaceColor','k');
axis equal; grid on; view(3); xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
title('NUFR estimated 3D trajectories (no reference)');
legend('Local VIO','Pose graph','Local start','Local end','Location','best');
exportgraphics(f,fullfile(figDir,'01_nufr_3d.png'),'Resolution',250);

f = figure('Color','w','Name','Top-down trajectory');
plot(pL(:,1),pL(:,2),'-','Color',cLocal,'LineWidth',1.5); hold on;
plot(pG(:,1),pG(:,2),'--','Color',cGraph,'LineWidth',1.5);
plot(pL(1,1),pL(1,2),'ko','MarkerFaceColor','k');
plot(pL(end,1),pL(end,2),'ks','MarkerFaceColor','k');
axis equal; grid on; xlabel('X (m)'); ylabel('Y (m)');
title('NUFR estimated horizontal trajectory');
legend('Local VIO','Pose graph','Local start','Local end','Location','best');
exportgraphics(f,fullfile(figDir,'02_nufr_xy.png'),'Resolution',250);

f = figure('Color','w','Name','Position components');
labels = {'X (m)','Y (m)','Z (m)'};
for k=1:3
    subplot(3,1,k);
    plot(tL,pL(:,k),'-','Color',cLocal,'LineWidth',1.2); hold on;
    plot(tG,pG(:,k),'.','Color',cGraph,'MarkerSize',7);
    ylabel(labels{k}); grid on;
    if k==1, title('Estimated position components'); legend('Local VIO','Graph keyframes','Location','best'); end
    if k==3, xlabel('Dataset time from bag start (s)'); end
end
exportgraphics(f,fullfile(figDir,'03_nufr_position.png'),'Resolution',250);

f = figure('Color','w','Name','Estimated speed');
plot(tL,speed,'Color',cLocal,'LineWidth',1.2); grid on;
xlabel('Dataset time from bag start (s)'); ylabel('Speed (m/s)');
title('Estimated local VIO speed (velocity-vector magnitude)');
exportgraphics(f,fullfile(figDir,'04_nufr_speed.png'),'Resolution',250);

f = figure('Color','w','Name','Local and graph separation');
plot(t,separation,'.','Color',cGraph,'MarkerSize',9); grid on;
xlabel('Dataset time from bag start (s)'); ylabel('Position separation (m)');
title('Same-time local VIO / pose-graph separation (not accuracy error)');
exportgraphics(f,fullfile(figDir,'05_nufr_separation.png'),'Resolution',250);

f = figure('Color','w','Name','Output continuity');
subplot(2,1,1); plot(tL(2:end),dtL,'.','Color',cLocal); hold on;
yline(0.1,'--k','Nominal 10 Hz'); grid on; ylabel('Interval (s)');
title('Local VIO output intervals');
subplot(2,1,2); plot(tG(2:end),dtG,'.','Color',cGraph); grid on;
ylabel('Interval (s)'); xlabel('Dataset time from bag start (s)');
title('Pose-graph keyframe spacing (variable by design)');
exportgraphics(f,fullfile(figDir,'06_nufr_intervals.png'),'Resolution',250);
fprintf('\nSaved metrics, matched poses and six figures in %s\n',outDir);
