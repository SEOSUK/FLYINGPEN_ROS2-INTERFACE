%% Exp. 2 CSV plotter (one or two overlaid recordings, no GUI)
clear; close all; clc;

%% User settings
dataDir=activeScriptDirectory();
timeRangesSec=[NaN NaN]; % one [start final] row per CSV; NaN uses file limits
geometryWindowSizeIn=[5.7 7.0]; % XY+normal and 3-row EE tracking
fiveRowWindowSizeIn=[5.7 3.5];  % original paper default

[csvFiles,selectedPath]=uigetfile( ...
    {'flyingpen_normal_*.csv','Normal-estimator CSVs (flyingpen_normal_*.csv)'; ...
     '*.csv','All CSV files (*.csv)'}, ...
    'Select one or two Exp. 2 CSV files',dataDir,'MultiSelect','on');
if isequal(csvFiles,0), return; end
if ischar(csvFiles)||isstring(csvFiles), csvFiles=cellstr(csvFiles); end
csvFiles=sort(csvFiles);
assert(ismember(numel(csvFiles),[1 2]),'Select one or two CSV files.');
if size(timeRangesSec,1)==1&&numel(csvFiles)==2
    timeRangesSec=repmat(timeRangesSec,2,1);
end
assert(isequal(size(timeRangesSec),[numel(csvFiles) 2]), ...
    'timeRangesSec must have one [start final] row per CSV.');

records=struct([]);
for fileIndex=1:numel(csvFiles)
    csvPath=fullfile(selectedPath,csvFiles{fileIndex});
    assert(isfile(csvPath),'CSV not found: %s',csvPath);
    fprintf('Loading %s\n',csvPath);
    record=loadRecord(csvPath,csvFiles{fileIndex});
    if isempty(records), records=record; else, records(end+1)=record; end %#ok<SAGROW>
end

cfg.arrow_spacing_pct=5/3;
cfg.arrow_length_m=0.10;
cfg.a_bar_n=0.009;
cfg.filter_cutoff_hz=1.0;
cfg.forward_direction=1;
cfg.timestamp_gap_s=0.10;
cfg.max_projection_step_m=0.10;
cfg.progress_grid=(0:0.25:100)';
cfg.colors=[0.00 0.30 0.90;0.90 0.10 0.10];
cfg.colors=cfg.colors(1:numel(records),:);
cfg.small_radius_m=0.280;
cfg.large_radius_m=0.420;
% Paper-figure styling copied from data_2nd_Exp_overlay_aligned.m.
cfg.plot2_size_in=fiveRowWindowSizeIn;
cfg.plot2_row_weights=[1 0.75 1.35 1.15 1.0];
cfg.plot2_row_gaps_in=[0.216 0.216 0.216 0.216];
cfg.plot2_response_line_width=1.2;
cfg.plot2_command_line_width=1.0;
cfg.plot2_reference_line_width=1.2;
cfg.plot2_y_limits=[0 6;0 1.1;0 0.25;0 35;0 35];
cfg.plot2_show_legend=false;
cfg.geometry_boundary_line_width=1.7;
cfg.geometry_arrow_line_width=1.08;
cfg.calibration_file=fullfile(dataDir,'flyingpen_normal_20261118_041115.csv');
if ~isfile(cfg.calibration_file)
    error('True-normal calibration CSV not found: %s',cfg.calibration_file);
end
calibrationRecord=loadRecord(cfg.calibration_file, ...
    'flyingpen_normal_20261118_041115.csv');
cfg.reference_geometry=fitTrueNormalReference(calibrationRecord,cfg);
for fileIndex=1:numel(records)
    [translation,registrationRmse,registrationStatus]= ...
        fitReferenceTranslation(records(fileIndex),cfg.reference_geometry);
    records(fileIndex).registration_translation=translation;
    records(fileIndex).registration_rmse_m=registrationRmse;
    records(fileIndex).registration_status=registrationStatus;
    fprintf('  %s | translation [%.4f %.4f] m | RMSE %.3f mm | %s\n', ...
        records(fileIndex).label,translation,1e3*registrationRmse,registrationStatus);
end
fprintf(['True-normal fit | centers [%.9f %.9f], [%.9f %.9f] m | ' ...
    'radii %.3f / %.3f m | calibration RMSE %.3f mm\n'], ...
    cfg.reference_geometry.q(1:4),cfg.reference_geometry.q(5:6), ...
    1e3*cfg.reference_geometry.calibration_rmse_m);

resolvedRanges=timeRangesSec;
for fileIndex=1:numel(records)
    missing=~isfinite(resolvedRanges(fileIndex,:));
    resolvedRanges(fileIndex,missing)=records(fileIndex).time_limits(missing);
    assert(resolvedRanges(fileIndex,1)<resolvedRanges(fileIndex,2)&& ...
        resolvedRanges(fileIndex,1)>=records(fileIndex).time_limits(1)&& ...
        resolvedRanges(fileIndex,2)<=records(fileIndex).time_limits(2), ...
        'Invalid time range for %s.',records(fileIndex).label);
end
prepared=prepareWindow(records(1),resolvedRanges(1,:),cfg);
for fileIndex=2:numel(records)
    prepared(fileIndex)=prepareWindow(records(fileIndex),resolvedRanges(fileIndex,:),cfg);
end
createGeometryFigure(prepared,cfg,geometryWindowSizeIn);
createResponseFigure(prepared,cfg,fiveRowWindowSizeIn);

%% Local functions
function fig=createGeometryFigure(records,cfg,sizeIn)
fig=createStyledFigure('Exp. 2: XY trajectory + estimated normal', ...
    'Exp2_geometry',sizeIn);
plotAxes=gobjects(4,1);
plotAxes(1)=axes(fig,'Units','normalized','Position',[0.12 0.56 0.83 0.40]);
trackingBottom=[0.37 0.22 0.07];
for row=1:3
    plotAxes(row+1)=axes(fig,'Units','normalized', ...
        'Position',[0.12 trackingBottom(row) 0.83 0.12]);
end
drawGeometry(plotAxes,records,cfg);
end

function fig=createResponseFigure(records,cfg,sizeIn)
fig=createStyledFigure('Exp. 2: path-aligned five-row response', ...
    'Exp2_response',sizeIn);
plotAxes=gobjects(5,1);
left=0.24; right=0.975; bottom=0.08; top=0.94;
rowGaps=cfg.plot2_row_gaps_in(:)/sizeIn(2);
rowWeights=cfg.plot2_row_weights(:)/sum(cfg.plot2_row_weights);
availableHeight=top-bottom-sum(rowGaps);
assert(availableHeight>0,'Five-row window is too short for the configured gaps.');
rowHeights=availableHeight*rowWeights;
upper=top;
for row=1:5
    plotAxes(row)=axes(fig,'Units','normalized', ...
        'Position',[left upper-rowHeights(row) right-left rowHeights(row)]);
    if row<5, upper=upper-rowHeights(row)-rowGaps(row); end
end
drawFiveRows(plotAxes,records,cfg);
end

function fig=createStyledFigure(windowName,tag,sizeIn)
validateattributes(sizeIn,{'numeric'},{'vector','numel',2,'finite','positive'});
fig=figure('Name',windowName,'NumberTitle','off','Color','w','Tag',tag, ...
    'Units','inches','Position',[0.5 0.5 sizeIn]);
set(fig,'DefaultAxesFontName','Times New Roman','DefaultAxesFontSize',9, ...
    'DefaultTextFontName','Times New Roman','DefaultTextFontSize',9, ...
    'DefaultAxesLabelFontSizeMultiplier',10/9, ...
    'DefaultAxesTitleFontSizeMultiplier',10/9, ...
    'DefaultAxesTitleFontWeight','normal','DefaultAxesLineWidth',0.75, ...
    'DefaultAxesBox','on','DefaultAxesTickDir','out', ...
    'DefaultAxesGridAlpha',0.10,'DefaultAxesGridLineStyle',':', ...
    'DefaultAxesLayer','top','DefaultLineLineWidth',1.35);
end

function drawGeometry(ax,records,cfg)
geometryAxis=ax(1); trackingAxes=ax(2:4);
for axisIndex=1:numel(ax), cla(ax(axisIndex)); hold(ax(axisIndex),'on'); end
for k=1:numel(records)
    r=records(k); c=cfg.colors(k,:);
    faint=0.62+0.38*c;
    fittedBoundary=sampleSurfaceBoundary(cfg.reference_geometry,360);
    fittedBoundary=fittedBoundary+r.registration_translation;
    plot(geometryAxis,fittedBoundary(:,2),fittedBoundary(:,1),':', ...
        'Color',[0.38 0.38 0.38], ...
        'LineWidth',cfg.geometry_boundary_line_width,'HandleVisibility','off');
    plot(geometryAxis,r.ee_pos(:,2),r.ee_pos(:,1),'Color',c, ...
        'LineWidth',cfg.plot2_response_line_width, ...
        'DisplayName',r.label);
    arrows=progressSpacedIndices(r.progress, ...
        r.projection_valid&all(isfinite(r.ee_pos(:,1:2)),2)& ...
        all(isfinite(r.n_hat(:,1:2)),2), ...
        cfg.arrow_spacing_pct,0.45*(k-1)*cfg.arrow_spacing_pct);
    quiver(geometryAxis,r.ee_pos(arrows,2),r.ee_pos(arrows,1), ...
        cfg.arrow_length_m*r.n_hat(arrows,2), ...
        cfg.arrow_length_m*r.n_hat(arrows,1),0, ...
        'Color',c,'LineWidth',cfg.geometry_arrow_line_width, ...
        'MaxHeadSize',0.8,'HandleVisibility','off');
    quiver(geometryAxis,r.ee_pos(arrows,2),r.ee_pos(arrows,1), ...
        cfg.arrow_length_m*r.n_ref(arrows,2), ...
        cfg.arrow_length_m*r.n_ref(arrows,1),0, ...
        'Color',[0.20 0.20 0.20],'LineStyle','--', ...
        'LineWidth',cfg.geometry_arrow_line_width, ...
        'MaxHeadSize',0.55,'HandleVisibility','off');
    for component=1:3
        plot(trackingAxes(component),r.plot_progress,r.ee_cmd_plot(:,component),'--', ...
            'Color',faint,'LineWidth',cfg.plot2_command_line_width, ...
            'DisplayName',[r.label ' cmd']);
        plot(trackingAxes(component),r.plot_progress,r.ee_pos_plot(:,component),'-', ...
            'Color',c,'LineWidth',cfg.plot2_response_line_width, ...
            'DisplayName',[r.label ' meas']);
    end
end
axis(geometryAxis,'equal'); grid(geometryAxis,'on'); box(geometryAxis,'on');
xlabel(geometryAxis,'EE y [m]'); ylabel(geometryAxis,'EE x [m]');
title(geometryAxis,'XY trajectory: estimated and fitted true normal');
plot(geometryAxis,nan,nan,'--','Color',[0.20 0.20 0.20], ...
    'LineWidth',cfg.plot2_reference_line_width, ...
    'DisplayName','dashed arrows: fitted true normal');
legend(geometryAxis,'Location','best','Interpreter','none');
componentNames={'x','y','z'};
for component=1:3
    grid(trackingAxes(component),'on'); box(trackingAxes(component),'on');
    ylabel(trackingAxes(component),sprintf('EE %s [m]',componentNames{component}));
    xlim(trackingAxes(component),[0 100]);
end
title(trackingAxes(1),'End-effector command vs. measurement');
xlabel(trackingAxes(3),'Path progress [%]');
set(trackingAxes(1:2),'XTickLabel',[]); linkaxes(trackingAxes,'x');
legend(trackingAxes(1),'Location','best','Interpreter','none','FontSize',7);
end

function drawFiveRows(ax,records,cfg)
for row=1:5, cla(ax(row)); hold(ax(row),'on'); end
for k=1:numel(records)
    r=records(k); c=cfg.colors(k,:);
    plot(ax(1),r.plot_progress,r.kappa_hat_plot,'Color',c, ...
        'LineWidth',cfg.plot2_response_line_width, ...
        'DisplayName',r.label);
    plot(ax(2),r.plot_progress,r.alpha_star_plot,'Color',c, ...
        'LineWidth',cfg.plot2_response_line_width, ...
        'DisplayName',r.label);
    plot(ax(3),r.plot_progress,r.alpha_star_plot.*r.u1_des_plot,'--','Color',c, ...
        'LineWidth',cfg.plot2_command_line_width,'HandleVisibility','off');
    plot(ax(3),r.plot_progress,r.v_t1_plot,'Color',c, ...
        'LineWidth',cfg.plot2_response_line_width, ...
        'DisplayName',r.label);
    plot(ax(4),r.plot_progress,1e3*r.fn_hat_plot,'Color',c, ...
        'LineWidth',cfg.plot2_response_line_width, ...
        'DisplayName',r.label);
    plot(ax(5),r.plot_progress,r.normal_error_deg_plot,'Color',c, ...
        'LineWidth',cfg.plot2_response_line_width, ...
        'DisplayName',r.label);
end
reference=records(1);
plot(ax(1),reference.plot_progress,reference.path_curvature_plot,'k:', ...
    'LineWidth',cfg.plot2_reference_line_width,'DisplayName','Reference');
plot(ax(3),reference.plot_progress,reference.u1_des_plot,':','Color',[0.10 0.10 0.10], ...
    'LineWidth',cfg.plot2_reference_line_width,'DisplayName','Nominal command');
plot(ax(4),reference.plot_progress,1e3*reference.force_desired_plot,'k:', ...
    'LineWidth',cfg.plot2_reference_line_width,'DisplayName','Desired force');

ylabel(ax(1),{'$\hat{\kappa}_n$';'(m$^{-1}$)'},'Interpreter','latex');
title(ax(1),'Directional curvature');
ylabel(ax(2),{'$\alpha^\star$';'(-)'},'Interpreter','latex');
title(ax(2),'Modulation factor');
ylabel(ax(3),{'$v_t$';'(m/s)'},'Interpreter','latex');
title(ax(3),'Tangential speed');
ylabel(ax(4),{'$\hat{f}_n$';'(mN)'},'Interpreter','latex');
title(ax(4),'Normal force');
ylabel(ax(5),{'$e_n$';'(deg)'},'Interpreter','latex');
title(ax(5),'Normal angle error');
xlabel(ax(5),'Path progress [%]');
for row=1:5
    set(ax(row),'FontName','Times New Roman','FontSize',9, ...
        'XTick',0:20:100,'TickDir','out','LineWidth',0.75, ...
        'GridAlpha',0.10,'GridLineStyle',':','Layer','top');
    grid(ax(row),'on'); box(ax(row),'on'); xlim(ax(row),[0 100]);
    ylim(ax(row),cfg.plot2_y_limits(row,:));
    xline(ax(row),50,'-','Color',[0.55 0.55 0.55], ...
        'LineWidth',0.65,'HandleVisibility','off');
end
addCurvatureLevelShading(ax,reference.plot_progress,reference.path_curvature_plot);
set(ax(1:4),'XTickLabel',[]); linkaxes(ax,'x');
if cfg.plot2_show_legend&&numel(records)>1
    legend(ax(1),'Location','northoutside','Orientation','horizontal', ...
        'Box','off','FontName','Times New Roman','FontSize',8,'Interpreter','none');
else
    legend(ax(1),'off');
end
end

function record=loadRecord(csvPath,fileName)
opts=detectImportOptions(csvPath,'Delimiter',',');
T=readtable(csvPath,opts);
required=["t_sec","fp_normal_eePosX","fp_normal_eePosY", ...
    "fp_normal_nHatX","fp_normal_nHatY","fp_normal_kappaHat"];
available=string(T.Properties.VariableNames);
missing=required(~arrayfun(@(name)any(strcmpi(available,name)),required));
if ~isempty(missing)
    error('CSV %s is missing required columns: %s',fileName,strjoin(cellstr(missing),', '));
end
record.path=csvPath;
record.label=regexprep(fileName,'\.csv$','','ignorecase');
record.t=safeColumn(T,'t_sec');
record.ee_pos=columnsXYZ(T,'fp_normal_eePos');
record.ee_cmd=columnsXYZ(T,'fp_normal_eeCmd');
record.vc=columnsXYZ(T,'fp_normal_vc');
record.t1=columnsXYZ(T,'fp_normal_t1');
record.n_hat=normalizeRows(columnsXYZ(T,'fp_normal_nHat'));
record.kappa_hat=safeColumn(T,'fp_normal_kappaHat');
record.u1_des=safeColumn(T,'u1_des');
record.u2_des=safeColumn(T,'u2_des');
record.force_desired=safeColumn(T,'forceDesired');
record.fn_hat=safeColumn(T,'fp_normal_fnHat');
validTime=record.t(isfinite(record.t));
if numel(validTime)<2, error('CSV %s has fewer than two finite time samples.',fileName); end
record.time_limits=[min(validTime),max(validTime)];
end

function r=prepareWindow(record,timeRange,cfg)
mask=isfinite(record.t)&record.t>=timeRange(1)&record.t<=timeRange(2);
if nnz(mask)<10, error('The selected range for %s contains fewer than 10 samples.',record.label); end
r.registration_translation=record.registration_translation;
referencePosition=record.ee_pos;
referencePosition(:,1:2)=referencePosition(:,1:2)-r.registration_translation;
[surfaceCoordinate,referenceGap,nRef,pathCurvature]= ...
    projectToSurface(referencePosition(:,1:2),cfg.reference_geometry);
firstMotion=find(record.u1_des>0.03&record.u1_des<0.09,1);
if isempty(firstMotion), firstMotion=1; end
surfaceCoordinate(1:firstMotion-1)=nan;
[progress,~,projectionValid]=geometricProgress(record.t,surfaceCoordinate, ...
    cfg.reference_geometry,cfg.reference_geometry.path_s0_m, ...
    cfg.forward_direction,cfg);

r.label=record.label;
r.t=record.t(mask);
r.progress=progress(mask);
r.projection_valid=projectionValid(mask)&r.progress>=0&r.progress<=100;
r.ee_pos=record.ee_pos(mask,:);
r.ee_cmd=record.ee_cmd(mask,:);
r.vc=record.vc(mask,:);
r.t1=normalizeRows(record.t1(mask,:));
r.n_hat=record.n_hat(mask,:);
r.kappa_hat=zeroPhaseSmooth(record.kappa_hat(mask),r.t,cfg.filter_cutoff_hz);
r.u1_des=record.u1_des(mask);
r.u2_des=record.u2_des(mask);
r.force_desired=record.force_desired(mask);
r.fn_hat=zeroPhaseSmooth(record.fn_hat(mask),r.t,cfg.filter_cutoff_hz);
r.reference_gap=referenceGap(mask);
r.n_ref=nRef(mask,:);
r.path_curvature=pathCurvature(mask);

speedCommand=hypot(r.u1_des,r.u2_des);
denominator=abs(r.kappa_hat).*speedCommand.^2;
r.alpha_star=ones(size(denominator));
valid=isfinite(denominator)&denominator>1e-8;
r.alpha_star(valid)=min(1,sqrt(cfg.a_bar_n./denominator(valid)));
r.alpha_star=zeroPhaseSmooth(r.alpha_star,r.t,cfg.filter_cutoff_hz);
r.true_t1=[-r.n_ref(:,2),r.n_ref(:,1),zeros(size(r.n_ref,1),1)];
r.v_t1=zeroPhaseSmooth(sum(r.vc.*r.true_t1,2),r.t,cfg.filter_cutoff_hz);
r.normal_error_deg=angleBetweenRowsDeg(r.n_ref,r.n_hat);
r.plot_progress=cfg.progress_grid;
r.ee_pos_plot=spatialResample(r.progress,r.t,r.ee_pos,r.projection_valid,r.plot_progress,cfg);
r.ee_cmd_plot=spatialResample(r.progress,r.t,r.ee_cmd,r.projection_valid,r.plot_progress,cfg);
r.kappa_hat_plot=spatialResample(r.progress,r.t,r.kappa_hat,r.projection_valid,r.plot_progress,cfg);
r.path_curvature_plot=spatialResample(r.progress,r.t,r.path_curvature,r.projection_valid,r.plot_progress,cfg);
r.alpha_star_plot=spatialResample(r.progress,r.t,r.alpha_star,r.projection_valid,r.plot_progress,cfg);
r.u1_des_plot=spatialResample(r.progress,r.t,r.u1_des,r.projection_valid,r.plot_progress,cfg);
r.v_t1_plot=spatialResample(r.progress,r.t,r.v_t1,r.projection_valid,r.plot_progress,cfg);
r.force_desired_plot=spatialResample(r.progress,r.t,r.force_desired,r.projection_valid,r.plot_progress,cfg);
r.fn_hat_plot=spatialResample(r.progress,r.t,r.fn_hat,r.projection_valid,r.plot_progress,cfg);
r.normal_error_deg_plot=spatialResample(r.progress,r.t,r.normal_error_deg,r.projection_valid,r.plot_progress,cfg);
end

function G=fitTrueNormalReference(record,cfg)
% Same calibration rule as the paper analysis: fit only the two center
% coordinates from the designated low-command traversal while keeping the
% two design radii fixed at 0.280 m and 0.420 m.
t=record.t; u=record.u1_des; p=record.ee_pos;
first=find(u>0.03&u<0.09&isfinite(t),1);
fast=find(u>0.09&isfinite(t),1);
if isempty(first)||isempty(fast)||fast<=first
    error('Calibration CSV is missing the low-command to high-command sequence.');
end
window=[t(first),t(fast-1)];
use=t>=window(1)&t<=window(2)&all(isfinite(p),2)&u>0.03&u<0.09;
points=p(use,1:2); points=points(1:5:end,:);
if size(points,1)<100
    error('Calibration interval contains too few finite EE samples.');
end
rs=cfg.small_radius_m; rl=cfg.large_radius_m;
middleX=median(points(:,1)); lowY=min(points(:,2)); highY=max(points(:,2));
guesses={[middleX lowY+rs middleX highY-rl], ...
    [middleX highY-rs middleX lowY+rl]};
best=inf; centers=nan(1,4);
options=optimset('Display','off','MaxIter',1500,'MaxFunEvals',5000, ...
    'TolX',1e-10,'TolFun',1e-13);
for guessIndex=1:numel(guesses)
    candidate=fminsearch(@(q)surfaceFitCost(q,points,rs,rl), ...
        guesses{guessIndex},options);
    value=surfaceFitCost(candidate,points,rs,rl);
    if value<best, best=value; centers=candidate; end
end
G=surfaceGeometry([centers rs rl]);
G.calibration_rmse_m=sqrt(best);
G.calibration_window_s=window;
G.calibration_file=record.path;
anchor=find(record.force_desired>0.005&isfinite(u)&u==0,1);
if isempty(anchor), error('Calibration CSV is missing the force-command anchor.'); end
lastAnchor=find(t<=t(anchor)+0.5,1,'last');
anchorPoint=median(p(anchor:lastAnchor,1:2),1,'omitnan');
G.path_s0_m=projectToSurface(anchorPoint,G);
end

function value=surfaceFitCost(centers,points,smallRadius,largeRadius)
if any(~isfinite(centers))|| ...
        norm(centers(1:2)-centers(3:4))<=abs(largeRadius-smallRadius)
    value=1e3+sum(centers.^2); return;
end
[~,gap]=projectToSurface(points,surfaceGeometry( ...
    [centers smallRadius largeRadius]));
value=mean(gap.^2);
end

function [translation,rmse,status]=fitReferenceTranslation(record,G)
% Match each selected run to the fixed calibration boundary using only EE
% positions in the low-command interval; estimated normals never enter the fit.
t=record.t; u=record.u1_des; fd=record.force_desired; p=record.ee_pos;
low=abs(u-0.06)<0.001&fd>0.005&isfinite(t)&all(isfinite(p),2);
first=find(low,1); fast=find(u>0.09&isfinite(t),1);
translation=[0 0]; rmse=nan; status='reference frame (registration unavailable)';
if isempty(first)||isempty(fast)||fast<=first, return; end
window=[t(first)+2,t(fast)-2];
use=low&t>=window(1)&t<=window(2);
points=p(use,1:2); points=points(1:5:end,:);
if size(points,1)<100, return; end
seeds=[0 0;0.02 0;-0.02 0;0 0.02;0 -0.02];
best=inf; bestTranslation=[0 0];
options=optimset('Display','off','MaxIter',500,'MaxFunEvals',1500, ...
    'TolX',1e-9,'TolFun',1e-13);
for seedIndex=1:size(seeds,1)
    candidate=fminsearch(@(shift)translationFitCost(shift,points,G), ...
        seeds(seedIndex,:),options);
    value=translationFitCost(candidate,points,G);
    if value<best, best=value; bestTranslation=candidate; end
end
[~,gap]=projectToSurface(points-bestTranslation,G);
candidateRmse=sqrt(mean(gap.^2));
if norm(bestTranslation)<=0.10&&all(isfinite(bestTranslation))
    translation=bestTranslation;
    rmse=candidateRmse;
    status='valid translation fit';
else
    [~,gap]=projectToSurface(points,G);
    rmse=sqrt(mean(gap.^2));
    status='translation rejected; using reference frame';
end
end

function value=translationFitCost(translation,points,G)
[~,gap]=projectToSurface(points-translation,G);
absoluteGap=abs(gap); huber=0.010;
value=mean(0.5*min(absoluteGap,huber).^2+ ...
    huber*max(absoluteGap-huber,0));
end

function G=surfaceGeometry(q)
% Exact CCW boundary of the convex hull of two circles.
q=q(:)';
smallCenter=q(1:2); largeCenter=q(3:4);
smallRadius=q(5); largeRadius=q(6);
distance=norm(largeCenter-smallCenter);
if numel(q)~=6||any(~isfinite(q))||smallRadius<=0||largeRadius<=0|| ...
        distance<=abs(largeRadius-smallRadius)
    error('Invalid two-circle surface geometry.');
end
theta=atan2(largeCenter(2)-smallCenter(2), ...
    largeCenter(1)-smallCenter(1));
angle=acos((smallRadius-largeRadius)/distance);
normalA=[cos(theta+angle),sin(theta+angle)];
normalB=[cos(theta-angle),sin(theta-angle)];
G.q=q;
G.centers=[smallCenter;largeCenter];
G.radii=[smallRadius largeRadius];
G.arc_start=[theta+angle theta-angle];
G.sweep=[2*pi-2*angle 2*angle];
G.line_start=[smallCenter+smallRadius*normalB; ...
    largeCenter+largeRadius*normalA];
G.line_end=[largeCenter+largeRadius*normalB; ...
    smallCenter+smallRadius*normalA];
G.line_normal=[normalB;normalA];
G.lengths=[smallRadius*G.sweep(1), ...
    norm(G.line_end(1,:)-G.line_start(1,:)), ...
    largeRadius*G.sweep(2), ...
    norm(G.line_end(2,:)-G.line_start(2,:))];
G.bounds=[0 cumsum(G.lengths)];
G.length_m=G.bounds(end);
end

function [s,gap,normal,curvature,closest,branch]=projectToSurface(points,G)
% Analytic nearest-point projection. Normals point outward from the hull.
points=points(:,1:2); sampleCount=size(points,1);
distance=inf(sampleCount,4); pathCoordinate=nan(sampleCount,4);
candidatePoint=nan(sampleCount,2,4); candidateNormal=candidatePoint;
for arcIndex=1:2
    arcSegment=2*arcIndex-1;
    center=G.centers(arcIndex,:); radius=G.radii(arcIndex);
    relative=points-center;
    angle=mod(atan2(relative(:,2),relative(:,1))-G.arc_start(arcIndex),2*pi);
    local=min(angle,G.sweep(arcIndex));
    outside=angle>G.sweep(arcIndex);
    startPoint=center+radius*[cos(G.arc_start(arcIndex)),sin(G.arc_start(arcIndex))];
    endPoint=center+radius*[cos(G.arc_start(arcIndex)+G.sweep(arcIndex)), ...
        sin(G.arc_start(arcIndex)+G.sweep(arcIndex))];
    useStart=outside&vecnorm(points-startPoint,2,2)<vecnorm(points-endPoint,2,2);
    local(useStart)=0;
    theta=G.arc_start(arcIndex)+local;
    normalVector=[cos(theta),sin(theta)];
    point=center+radius*normalVector;
    candidatePoint(:,:,arcSegment)=point;
    candidateNormal(:,:,arcSegment)=normalVector;
    pathCoordinate(:,arcSegment)=G.bounds(arcSegment)+radius*local;
    distance(:,arcSegment)=vecnorm(points-point,2,2);

    lineSegment=2*arcIndex;
    lineStart=G.line_start(arcIndex,:);
    lineVector=G.line_end(arcIndex,:)-lineStart;
    local=max(0,min(1,(points-lineStart)*lineVector'/dot(lineVector,lineVector)));
    point=lineStart+local.*lineVector;
    candidatePoint(:,:,lineSegment)=point;
    candidateNormal(:,:,lineSegment)=repmat(G.line_normal(arcIndex,:),sampleCount,1);
    pathCoordinate(:,lineSegment)=G.bounds(lineSegment)+local*norm(lineVector);
    distance(:,lineSegment)=vecnorm(points-point,2,2);
end
[nearestDistance,branch]=min(distance,[],2);
s=nan(sampleCount,1); normal=nan(sampleCount,3); closest=nan(sampleCount,2);
for segment=1:4
    use=branch==segment;
    s(use)=pathCoordinate(use,segment);
    normal(use,1:2)=candidateNormal(use,:,segment);
    closest(use,:)=candidatePoint(use,:,segment);
end
normal(:,3)=0;
gap=nearestDistance.*sign(sum((points-closest).*normal(:,1:2),2));
levels=[1/G.radii(1),0,1/G.radii(2),0];
curvature=levels(branch)';
invalid=~all(isfinite(points),2);
s(invalid)=nan; gap(invalid)=nan; normal(invalid,:)=nan;
curvature(invalid)=nan; closest(invalid,:)=nan; branch(invalid)=nan;
end

function boundary=sampleSurfaceBoundary(G,totalCount)
counts=max(2,round(totalCount*G.lengths/G.length_m));
parts=cell(4,1);
for arcIndex=1:2
    arcSegment=2*arcIndex-1;
    theta=G.arc_start(arcIndex)+ ...
        linspace(0,G.sweep(arcIndex),counts(arcSegment))';
    parts{arcSegment}=G.centers(arcIndex,:)+ ...
        G.radii(arcIndex)*[cos(theta),sin(theta)];
    lineSegment=2*arcIndex;
    fraction=linspace(0,1,counts(lineSegment))';
    parts{lineSegment}=G.line_start(arcIndex,:)+ ...
        fraction.*(G.line_end(arcIndex,:)-G.line_start(arcIndex,:));
end
boundary=vertcat(parts{:},parts{1}(1,:));
end

function addCurvatureLevelShading(ax,progress,curvature)
positive=unique(curvature(isfinite(curvature)&curvature>0));
if isempty(positive), return; end
low=min(positive); high=max(positive); tolerance=max(1e-9,1e-6*high);
masks={abs(curvature-low)<=tolerance,abs(curvature-high)<=tolerance};
shadeColors={[0.93 0.93 0.93],[0.87 0.87 0.87]};
if abs(high-low)<=tolerance, masks=masks(1); shadeColors=shadeColors(1); end
for row=1:numel(ax)
    yLimits=ylim(ax(row));
    for level=1:numel(masks)
        valid=masks{level}(:)&isfinite(progress(:));
        edges=diff([false;valid;false]);
        starts=find(edges==1); stops=find(edges==-1)-1;
        for interval=1:numel(starts)
            x=[progress(starts(interval)),progress(stops(interval))];
            shade=patch(ax(row),[x fliplr(x)],yLimits([1 1 2 2]), ...
                shadeColors{level},'EdgeColor','none','HandleVisibility','off');
            uistack(shade,'bottom');
        end
    end
end
end

function [progress,unwrappedDistance,valid,jump]=geometricProgress( ...
        time,surfaceCoordinate,G,s0,direction,cfg)
sampleCount=numel(time);
unwrappedDistance=nan(sampleCount,1);
valid=isfinite(surfaceCoordinate)&isfinite(time);
jump=false(sampleCount,1);
last=0; continuityKnown=true;
for sample=1:sampleCount
    if ~valid(sample), continue; end
    phase=direction*(surfaceCoordinate(sample)-s0);
    if last==0
        unwrappedDistance(sample)=mod(phase+G.length_m/2,G.length_m)-G.length_m/2;
    else
        delta=mod(direction*(surfaceCoordinate(sample)-surfaceCoordinate(last))+ ...
            G.length_m/2,G.length_m)-G.length_m/2;
        unwrappedDistance(sample)=unwrappedDistance(last)+delta;
        if time(sample)<=time(last)||time(sample)-time(last)>cfg.timestamp_gap_s|| ...
                abs(delta)>cfg.max_projection_step_m
            jump(sample)=true;
            continuityKnown=false;
        end
    end
    valid(sample)=valid(sample)&&continuityKnown;
    last=sample;
end
progress=100*unwrappedDistance/(2*G.length_m);
end

function output=spatialResample(progress,time,data,valid,grid,cfg)
data=double(data);
if isvector(data), data=data(:); end
output=nan(numel(grid),size(data,2));
covered=false(numel(grid),1);
for sample=2:numel(progress)
    if ~valid(sample-1)||~valid(sample)|| ...
            ~all(isfinite(data(sample-1:sample,:)),'all')|| ...
            time(sample)<=time(sample-1)|| ...
            time(sample)-time(sample-1)>cfg.timestamp_gap_s|| ...
            progress(sample)<=progress(sample-1)
        continue;
    end
    rows=grid>=progress(sample-1)&grid<=progress(sample);
    repeated=rows&covered&grid>progress(sample-1)+1e-10;
    weight=(grid(rows)-progress(sample-1))/(progress(sample)-progress(sample-1));
    output(rows,:)=data(sample-1,:)+weight.*(data(sample,:)-data(sample-1,:));
    covered(rows)=true;
    output(repeated,:)=nan;
end
end

function indices=progressSpacedIndices(progress,valid,spacing,offset)
indices=zeros(0,1);
if spacing<=0, return; end
targets=(offset:spacing:100).';
candidates=find(valid&isfinite(progress));
if isempty(candidates), return; end
for k=1:numel(targets)
    [distance,nearest]=min(abs(progress(candidates)-targets(k)));
    if distance<=max(0.75,0.6*spacing)
        indices(end+1,1)=candidates(nearest); %#ok<AGROW>
    end
end
indices=unique(indices,'stable');
end

function angleDeg=angleBetweenRowsDeg(a,b)
na=vecnorm(a,2,2); nb=vecnorm(b,2,2);
cosine=sum(a.*b,2)./(na.*nb);
valid=all(isfinite(a),2)&all(isfinite(b),2)&na>1e-9&nb>1e-9;
angleDeg=nan(size(cosine));
angleDeg(valid)=acosd(max(-1,min(1,cosine(valid))));
end

function y=zeroPhaseSmooth(x,t,cutoffHz)
x=double(x); y=nan(size(x));
if isempty(x), return; end
dt=median(diff(t(isfinite(t))),'omitnan');
if ~isfinite(dt)||dt<=0, dt=0.02; end
window=max(1,round(1/(max(cutoffHz,0.05)*dt)));
window=min(window,max(1,numel(x)));
for column=1:size(x,2)
    values=x(:,column); valid=isfinite(values);
    if ~any(valid), continue; end
    if nnz(valid)==1
        filled=repmat(values(valid),numel(values),1);
    else
        filled=interp1(find(valid),values(valid),(1:numel(values))','linear','extrap');
    end
    forward=movmean(filled,window,'Endpoints','shrink');
    backward=flipud(movmean(flipud(forward),window,'Endpoints','shrink'));
    backward(~valid)=nan; y(:,column)=backward;
end
end

function xyz=columnsXYZ(T,prefix)
xyz=[safeColumn(T,[prefix 'X']),safeColumn(T,[prefix 'Y']),safeColumn(T,[prefix 'Z'])];
end

function value=safeColumn(T,name)
variables=string(T.Properties.VariableNames);
index=find(strcmpi(variables,string(name)),1);
if isempty(index), value=nan(height(T),1); else, value=double(T{:,index}); end
value=value(:);
end

function unit=normalizeRows(values)
magnitude=vecnorm(values,2,2);
unit=values./max(magnitude,1e-12);
unit(~isfinite(magnitude)|magnitude<1e-12,:)=nan;
end

function folder=activeScriptDirectory()
scriptPath=mfilename('fullpath');
if ~isempty(scriptPath), folder=fileparts(scriptPath); else, folder=pwd; end
try
    activePath=matlab.desktop.editor.getActiveFilename;
    if isfile(activePath), folder=fileparts(activePath); end
catch
    % MATLAB Desktop is unavailable in batch mode.
end
end
