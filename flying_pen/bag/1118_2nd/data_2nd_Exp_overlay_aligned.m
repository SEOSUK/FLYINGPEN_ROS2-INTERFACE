%% 1. Setup — raw logs, plotting options and output folders
% Raw columns and full history are preserved. The curated active cohort is
% the complete contents of alphaON and alphaOFF; rejected trials live only
% under legacy and never appear in a desktop selection dialog.
% Contact threshold / physical geometry / tip semantics default to unset.
clear; close all; clc;
scriptPath=mfilename('fullpath');
% Shared functions also live under modifying/. Works with saved files and
% temporary Editor copies; FLYINGPEN_REPO_ROOT is an optional explicit root.
analysisCandidates={};
repoOverride=getenv('FLYINGPEN_REPO_ROOT');
if ~isempty(repoOverride)
    analysisCandidates{end+1}=fullfile(repoOverride,'experiments_datas','modifying','analysis');
end
searchRoots={fileparts(scriptPath),pwd};
try
    activePath=matlab.desktop.editor.getActiveFilename;
    if isfile(activePath), searchRoots{end+1}=fileparts(activePath); end
catch
    % Desktop API is unavailable in batch MATLAB.
end
userHome=char(java.lang.System.getProperty('user.home'));
searchRoots=[searchRoots,{fullfile(userHome,'Flying_Pen_overleaf'), ...
    fullfile(userHome,'Documents','Flying_Pen_overleaf'), ...
    fullfile(userHome,'Desktop','Flying_Pen_overleaf')}];
for searchRoot=searchRoots
    searchFolder=searchRoot{1};
    for depth=1:8
        analysisCandidates{end+1}=fullfile(searchFolder,'modifying','analysis'); %#ok<SAGROW>
        analysisCandidates{end+1}=fullfile(searchFolder,'experiments_datas','modifying','analysis'); %#ok<SAGROW>
        parentFolder=fileparts(searchFolder);
        if strcmp(parentFolder,searchFolder), break; end
        searchFolder=parentFolder;
    end
end
analysisRoot='';
for candidate=analysisCandidates
    if isfile(fullfile(candidate{1},'+fp','resolve.m'))
        analysisRoot=candidate{1}; break;
    end
end
assert(~isempty(analysisRoot),'FlyingPen:AnalysisNotFound', ...
    'Cannot find modifying/analysis/+fp. Set FLYINGPEN_REPO_ROOT to the repository root.');
addpath(analysisRoot);
[sourceRoot,outputRoot]=fp.resolve('2ND',scriptPath);
cfg=fp.config('2ND',outputRoot); cfg.source_root=sourceRoot;
cfg.allow_derived_source=true;
% Desktop MATLAB opens and retains figures. Batch MATLAB exports silently.
% Optional overrides: cfg.show_plots=true; cfg.no_plots=false;
paperRoot=fullfile(outputRoot,'paper');

%% 1a. Use every curated CSV in alphaON / alphaOFF
% The complete 27-file collection, including rejected trials, is retained
% under legacy/.  The active folders contain exactly the reviewed 10+10
% paper cohort, so an interactive selection dialog is neither needed nor
% allowed to silently change the analysis cohort.
availableIds=strings(0,1); availableLabels=cell(0,1);
for condition={'ON','OFF'}
    files=dir(fullfile(fp.conditionFolder(sourceRoot,condition{1}),'*.csv'));
    [~,order]=sort({files.name}); files=files(order);
    for k=1:numel(files)
        stamp=regexp(files(k).name,'\d{8}_\d{6}','match','once');
        assert(~isempty(stamp),'Missing acquisition timestamp: %s',files(k).name);
        trialId=string(condition{1})+"_"+string(stamp);
        availableIds(end+1,1)=trialId; %#ok<SAGROW>
        availableLabels{end+1,1}=sprintf('[%s] %s',condition{1},files(k).name); %#ok<SAGROW>
    end
end
selected=1:numel(availableLabels);
selectedConditions=extractBefore(availableIds(selected),"_");
assert(nnz(selectedConditions=="ON")==10&&nnz(selectedConditions=="OFF")==10, ...
    'Active alphaON/alphaOFF folders must contain exactly 10 CSVs each.');
cfg.selected_trial_ids=cellstr(availableIds(selected));

%% 2. Compute all trials — run this once before the plot/table sections
cfg.representative_ON='ON_20261106_042455';
cfg.representative_OFF='OFF_20261106_070608';
results=fp.runSecond(cfg,'prepare');
cfg=results.config; % Includes calibrated geometry and fixed cohort IDs.

%% 2a. Fixed ON / OFF representative pair for both paper figures
representativeOptions=table(string({results.records.condition})', ...
    string({results.records.id})','VariableNames',{'condition','trial_id'});
disp('Available representative trials:');
disp(representativeOptions);
representativeCfg=cfg;
representativeCfg.representative_ON='ON_20261106_042455';
representativeCfg.representative_OFF='OFF_20261106_070608';
[representativeTrials,representativeIndices]=fp.representatives( ...
    results.records,results.trial_metrics,representativeCfg);
disp('Selected representative trials:');
disp(representativeTrials);
writetable(fp.tag(representativeTrials,cfg), ...
    fullfile(outputRoot,'audit','representative_trials.csv'));

%% PAPER — Plot 1: XY trajectory and estimated normals, Lap 2
% Re-running this section regenerates only this plot and its PDF / 600 dpi PNG.
plot1WindowSizeIn = [3.3 4.1]; % [width height], inches
plot1ShowYTitles = false;        % false: hide the y-axis title
plot1ShowLegend = false;         % false: hide the geometry-plot legend
plot1ArrowSpacingPct = 5/3;      % path-progress spacing; 3x denser than 5%%
plot1HorizontalPaddingM = 0.04;  % left/right margin beyond paths and arrow tips
cfg.e2_plot1_size_in = plot1WindowSizeIn;
cfg.e2_plot1_show_y_titles = plot1ShowYTitles;
cfg.e2_plot1_show_legend = plot1ShowLegend;
cfg.e2_plot1_arrow_spacing_pct = plot1ArrowSpacingPct;
cfg.e2_plot1_horizontal_padding_m = plot1HorizontalPaddingM;
if ~cfg.no_plots
    geometryFigure=fp.secondFigures(results.records,results.events,results.ensemble, ...
        representativeIndices,results.evaluation_geometry,results.path_geometry,cfg,'geometry');
end

% List the selected CSVs by the furthest valid progress reached on the same
% 0--100%% two-lap path coordinate used by this figure.
recordCount=numel(results.records);
condition=strings(recordCount,1);
csvFile=strings(recordCount,1);
pathProgressPct=nan(recordCount,1);
for k=1:recordCount
    record=fp.contactView(results.records(k),cfg);
    condition(k)=string(record.condition);
    validProgress=record.projectionValid&isfinite(record.P);
    if any(validProgress)
        pathProgressPct(k)=min(100,max(0,max(record.P(validProgress))));
    end
    cohortRow=find(results.cohort.trial_id==string(record.id),1);
    assert(~isempty(cohortRow),'Missing cohort row for trial %s.',record.id);
    [~,name,extension]=fileparts(results.cohort.source_path(cohortRow));
    csvFile(k)=string(name)+string(extension);
end
progressRanking=table(condition,pathProgressPct,csvFile, ...
    'VariableNames',{'Condition','Path_progress_pct','CSV_file'});
progressRanking=sortrows(progressRanking, ...
    {'Path_progress_pct','Condition','CSV_file'},{'descend','ascend','ascend'});
progressRanking=addvars(progressRanking,(1:recordCount)', ...
    'Before',1,'NewVariableNames','Rank');
fprintf('\nSelected CSV path-progress ranking (Plot 1 coordinate):\n');
disp(progressRanking);

%% PAPER — Plot 2: curvature, modulation factor, speed, force and angular error
% Five rows share the 0–100% two-lap progress axis.
plot2WindowSizeIn = [5.7 3.5]; % [width height], inches
plot2ShowYTitles = false;        % false: hide all five y-axis titles
plot2ShowLegend = false;         % false: hide the response-plot legend
plot2RowWeights = [1 0.75 1.35 1.15 1.0];  % relative heights of rows 1--5
plot2RowGapsIn = [0.216 0.216 0.216 0.216]; % absolute gaps [inch] after rows 1--4
plot2ResponseLineWidth = 1.2;   % ON/OFF response lines [pt]
plot2CommandLineWidth = 1.0;   % ON modulated-command dashed line [pt]
plot2ReferenceLineWidth = 1.2;  % reference/nominal dotted lines [pt]

% [ymin ymax] for rows 1--5. Use [NaN NaN] for automatic limits.
plot2YLimits = [0 6; 0 1.1; 0 0.25; 0 35; 0 35];
cfg.e2_plot2_size_in = plot2WindowSizeIn;
cfg.e2_plot2_show_y_titles = plot2ShowYTitles;
cfg.e2_plot2_show_legend = plot2ShowLegend;
cfg.e2_plot2_row_weights = plot2RowWeights;
cfg.e2_plot2_row_gaps_in = plot2RowGapsIn;
cfg.e2_plot2_response_line_width = plot2ResponseLineWidth;
cfg.e2_plot2_command_line_width = plot2CommandLineWidth;
cfg.e2_plot2_reference_line_width = plot2ReferenceLineWidth;
cfg.e2_plot2_y_limits = plot2YLimits;
if ~cfg.no_plots
    responseFigure=fp.secondFigures(results.records,results.events,results.ensemble, ...
        representativeIndices,results.evaluation_geometry,results.path_geometry,cfg,'response');
end

%% PAPER — Table: paper summary, ON/OFF x low/high lap
paperTable=results.paper_table(:,1:4);
disp(paperTable);
paperTableFigure=fp.showPaperTable(paperTable,'E2 — Paper summary', ...
    {'Configuration','Completion (k/N)','Path Progress (%)','Lap Time (s)'},cfg.show_plots);
writetable(results.paper_table,fullfile(paperRoot,'E2_table.csv'));

%% Internal — 실행 기록 저장 및 원자료 무결성 검증
fp.finalTaskAudit(results);
save(fullfile(outputRoot,'audit','results.mat'),'results','-v7.3');
fp.finish(cfg,results.cohort,results.report);
fprintf('Figures: %s (vector PDF + 600 dpi PNG)\n',paperRoot);

%% Temp (논문에 넣지 않음) — 시행별·주회별 지표 및 평가 구간 table
trialMetrics=results.trial_metrics;
commonWindows=results.common_windows;
disp(trialMetrics);
disp(commonWindows);
% Complete CSVs: modifying/audit/exp2_trial_lap_metrics.csv and exp2_common_windows.csv.

%% Temp (논문에 넣지 않음) — 접촉 이탈 및 실제 속도 명령 전환 이벤트 table
contactEvents=results.events;
commandEvents=results.command_events;
disp(contactEvents);
disp(commandEvents);
% Unconfigured physical contact criteria remain explicitly not_configured.
