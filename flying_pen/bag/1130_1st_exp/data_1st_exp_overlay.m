%% CSV overlay normal/force analysis (1023 first experiment)
% Put this script beside the cropped CSV files and run it. Every CSV in the 
% script directory is loaded; each recording keeps its own time origin.
clear; close all; clc;

%% Configuration and CSV loading
% Values copied from su_params.yaml on 2026-10-10. This script deliberately
% does not read the YAML file at run time.
% Prefer the file currently open/running in MATLAB Editor. Fall back cleanly
% for command-line execution and copied folders.
data_dir = activeScriptDirectory();
fprintf('CSV selection folder: %s\n',data_dir);
global_xlim = [0 inf];                 % contact onset through the final downward pass
cfg.beta = 3.5;                    % su_position.normBeta [1/s]
cfg.gamma = 3.0;                   % su_position.normGamma [1/s]
cfg.eps_v = 0.0004;                % su_position.normEpsV [m^2/s^2]
cfg.eps_f = 0.005;                 % su_position.normEpsF [N]
cfg.final_contact_hold_sec = 10.0; % command.yaml auto_final_wait_sec [s]
cfg.fit_post_motion_sec = 10.0;    % include fixed contact after final u2_des [s]
cfg.true_normal_max_distance = 0.05; % [m], tolerate rOff/fitting variation
cfg.wall_yaw_fit_max_deg = 10.0;  % [deg], safety bound for small wall mounting error
% Five-section surface with the measured plane inclinations fixed below.
% Translation is fitted independently for each selected recording.
cfg.origin = [1.313408 -0.000529 0.869405]; % refitted [x,y,z] origin [m]
% Plane inclinations are measured from horizontal in the X-Z view.  The
% geometry is parameterized from bottom to top with a 90-deg offset, hence
% tangent = 90 deg - inclination.
cfg.plane_inclinations_deg = [-23 0 21]; % lower/middle/upper [deg]
cfg.initial_tangent_deg = 90-cfg.plane_inclinations_deg(1); % 113 deg
cfg.plane_lengths = [0.052901 0.232250 0.195486]; % refitted lower/middle/upper [m]
cfg.curve_radius = 0.810816;        % refitted common arc radius [m]
cfg.turn_angles_deg = diff(cfg.plane_inclinations_deg); % [23 21] deg
cfg.true_normal_hold_time = 54.0;   % [s], hold endpoint normal after this time

% Select one CSV for a single plot, or Ctrl/Shift-select multiple CSV files
% to overlay them on the same axes.
[selected_files,selected_path] = uigetfile( ...
    {'*.csv','Normal-estimator CSV files (*.csv)'}, ...
    'Select one or more CSV files',data_dir,'MultiSelect','on');
if isequal(selected_files,0), return; end
if ischar(selected_files) || isstring(selected_files)
    selected_files = cellstr(selected_files);
end
selected_files = sort(selected_files);
records = struct([]);
for file_index = 1:numel(selected_files)
    csv_path = fullfile(selected_path,selected_files{file_index});
    fprintf('Loading %s\n',csv_path);
    table_data = readtable(csv_path,detectImportOptions(csv_path,'Delimiter',','));
    record = prepareRecord(table_data,selected_files{file_index},cfg);
    if file_index == 1, records = record; else, records(file_index) = record; end
end
contact_times=arrayfun(@contactStartTime,records);
contact_times=contact_times(isfinite(contact_times));
motion_end_times=arrayfun(@(record) motionEndTime(record,cfg.final_contact_hold_sec),records);
motion_end_times=motion_end_times(isfinite(motion_end_times));
if ~isempty(contact_times)
    global_xlim(1)=min(contact_times);
    fprintf('Overview x-limit starts at detected contact onset: %.3f s\n',global_xlim(1));
else
    warning('Contact onset was not detected; overview x-limit keeps %.3f s.',global_xlim(1));
end
if ~isempty(motion_end_times)
    global_xlim(2)=max(motion_end_times);
    fprintf('Overview x-limit includes the final %.1f s contact hold: %.3f s\n', ...
        cfg.final_contact_hold_sec,global_xlim(2));
else
    finite_times=vertcat(records.t); finite_times=finite_times(isfinite(finite_times));
    global_xlim(2)=max(finite_times);
    warning('Final downward pass was not detected; using the recording end %.3f s.',global_xlim(2));
end
% Display one common surface at the mean fitted pose; true normals remain
% based on each recording's own fitted pose.
fittedOrigins=vertcat(records.geometry_cfg);
fittedOrigins=vertcat(fittedOrigins.origin);
cfg.origin=mean(fittedOrigins,1);
fprintf(['Loaded %d CSV files | beta=%.4g, gamma=%.4g, ' ...
    'eps_v=%.4g, eps_f=%.4g\n'],numel(records),cfg.beta,cfg.gamma,cfg.eps_v,cfg.eps_f);

dataset_labels = repmat({''},numel(records),1);
if numel(records) > 1
    for file_index = 1:numel(records)
        dataset_labels{file_index} = extractWindLabel(records(file_index).label);
    end
end

axis_names = {'x','y','z'};
record_colors = lines(numel(records));
method_names = {'$m_1$: $\hat{f}_{\ell}$ + velocity correction', ...
    '$m_2$: $\bar{f}_{\ell}$ + velocity correction', ...
    '$m_3$: $\hat{f}_{c}$, no velocity correction', ...
    '$m_4$: $\hat{f}_{c}$ + velocity correction'};
method_styles = {':','--','-.','-'};
method_widths = [1.8 1.8 2.0 2.4];

%% Paper-style single-trial outputs (before the Overview panel)
five_row_xlim = global_xlim; % [s], set [start stop]; use [] for automatic limits
% With one CSV, report the directly measured RMSE values.  There is no
% between-trial standard deviation, so no SD band or error bar is drawn.
single_trial_table = printOfflineMetricTable(records,global_xlim, ...
    'nominal X-Z true normal (wall yaw = 0)');

% This section intentionally creates only one figure: the five-row view.
plotSingleTrialFiveRow(records,dataset_labels,method_names, ...
    five_row_xlim,[0.5 0.5], ...
    'Single-trial 5-row: nominal true normal');
drawnow;

%% Wall-yaw-fitted true normal
wall_fitted_five_row_xlim = five_row_xlim; % [s], set [start stop]; use [] for automatic limits
% Additional version: infer the wall's small yaw mounting error from the
% contact trajectory and rotate the X-Z true normal into the fitted wall frame.
wall_fitted_records = records;
for file_index = 1:numel(wall_fitted_records)
    wall_fitted_records(file_index).true_normal = ...
        records(file_index).true_normal_wall_yaw_fitted;
end
wall_yaw_fit_summary = table(string({records.label}).', ...
    [records.wall_yaw_fit_deg].',[records.wall_yaw_fit_rms].'*1e3, ...
    [records.wall_yaw_fit_points].', ...
    'VariableNames',{'Dataset','WallYaw_deg','FitRMS_mm','SpatialBins'});
disp(wall_yaw_fit_summary);
wall_fit_description=sprintf('wall-yaw-fitted true normal (yaw=%+.3f deg)', ...
    records(1).wall_yaw_fit_deg);
wall_fitted_single_trial_table = printOfflineMetricTable( ...
    wall_fitted_records,global_xlim,wall_fit_description);
plotSingleTrialFiveRow(wall_fitted_records,dataset_labels,method_names, ...
    wall_fitted_five_row_xlim,[4.25 0.5], ...
    sprintf('Single-trial 5-row: wall yaw %+.3f deg', ...
    records(1).wall_yaw_fit_deg));
drawnow;

%% End-effector position x/y/z
ee_position_xlim = global_xlim; % [s], set [start stop]; use [] for automatic limits
plotEndEffectorPositionXYZ(records,dataset_labels,record_colors, ...
    ee_position_xlim,[800 90 740 720]);
drawnow;

%% 0. Overview panel
plotOverviewPanel(records,dataset_labels,record_colors,method_names, ...
    method_styles,method_widths,axis_names,global_xlim, ...
    [80 60 1350 800]); % figure [left bottom width height] [px]

%% 0-1. Repeated-experiment normal-error statistics
ensemble_error_xlim = [0 36]; % [s]; use [] for the full available time range
comparison_method_indices = [3 4 2 1];
all_comparison_method_labels = {'$\hat{f}_{\ell}$','$\bar{f}_{\ell}$', ...
    '$\hat{f}_c$','$\hat{f}_c$ without $\epsilon_v$'};
comparison_method_labels = all_comparison_method_labels(comparison_method_indices);
if numel(records) > 1
    plotEnsembleErrorStatistics(records,method_names,ensemble_error_xlim, ...
        comparison_method_indices,comparison_method_labels);
else
    fprintf(['Repeated-experiment spread panel skipped: one CSV has no ' ...
        'between-trial standard deviation.\n']);
end

%% 1. Tangential velocity t1/t2 and normal force Fn
tracking_ylim = {[-0.2 0.2],[-0.2 0.2],[0 0.04]}; % {t1,t2,Fn}; use [] for auto
figure('Name','Tangential velocity and normal force','Color','w','Position',[80 90 1350 850]);
tracking_axes = gobjects(3,1);
tracking_names = {'t1 velocity','t2 velocity','normal force Fn'};
tracking_units = {'v_{t1} [m/s]','v_{t2} [m/s]','F_n [N]'};
for component = 1:3
    tracking_axes(component) = subplot(3,1,component); hold on;
    for file_index = 1:numel(records)
        if component == 1
            desired = records(file_index).u1_des;
            measured = records(file_index).v_t1;
        elseif component == 2
            desired = records(file_index).u2_des;
            measured = records(file_index).v_t2;
        else
            desired = records(file_index).force_desired;
            measured = records(file_index).fn_hat;
        end
        plot(records(file_index).t,desired,'--','Color', ...
            curveColor(record_colors(file_index,:),1,numel(records)), ...
            'LineWidth',1.6,'DisplayName',legendLabel(dataset_labels{file_index},'desired'));
        plot(records(file_index).t,measured,'-','Color', ...
            curveColor(record_colors(file_index,:),2,numel(records)), ...
            'LineWidth',2.0,'DisplayName',legendLabel(dataset_labels{file_index},'measured'));
    end
    grid on; box on; ylabel(tracking_units{component});
    applyConfiguredYLim(tracking_axes(component),tracking_ylim{component});
    title(tracking_names{component});
    if component == 1, legend('Location','eastoutside','Interpreter','none'); end
end
xlabel(tracking_axes(end),'Time [s]');
set(tracking_axes(1:end-1),'XTickLabel',[]);
linkaxes(tracking_axes,'x');
applyGlobalXLim(tracking_axes,global_xlim);

%% 2. Normal estimation x/y/z: firmware and offline validation variants
normal_ylim = {[-1.1 1.1],[-1.1 1.1],[-1.1 1.1],[0 90]}; % {x,y,z,error angle deg}; [] for auto
figure('Name','Normal estimation overlay','Color','w','Position',[100 80 1350 850]);
normal_axes = gobjects(4,1);
for component = 1:3
    normal_axes(component) = subplot(4,1,component); hold on;
    % Draw every true-normal curve before any estimate so all stay behind.
    for file_index = 1:numel(records)
        plot(records(file_index).t,records(file_index).true_normal(:,component), ...
            'Color',[0.76 0.76 0.76],'LineStyle','-','LineWidth',3.0, ...
            'DisplayName',legendLabel(dataset_labels{file_index},'true normal'));
    end
    for file_index = 1:numel(records)
        normal_set = cat(3,records(file_index).n_velocity_on_fraw, ...
            records(file_index).n_velocity_on_fbar, ...
            records(file_index).n_velocity_off_fc,records(file_index).n_velocity_on_fc);
        for method = 1:numel(method_names)
            label = legendLabel(dataset_labels{file_index},method_names{method});
            plot(records(file_index).t,normal_set(:,component,method), ...
                'Color',curveColor(record_colors(file_index,:),method,numel(records)), ...
                'LineStyle',method_styles{method},'LineWidth',method_widths(method), ...
                'DisplayName',label);
        end
    end
    grid on; box on;
    applyConfiguredYLim(normal_axes(component),normal_ylim{component});
    ylabel(sprintf('n_%s [-]',axis_names{component}));
    if component == 1
        title('Normal Estimation');
        legend('Location','eastoutside','Interpreter','latex');
    end
end
normal_axes(4) = subplot(4,1,4); hold on;
for file_index = 1:numel(records)
    normal_set = cat(3,records(file_index).n_velocity_on_fraw, ...
        records(file_index).n_velocity_on_fbar, ...
        records(file_index).n_velocity_off_fc,records(file_index).n_velocity_on_fc);
    for method = 1:numel(method_names)
        angle_error = angleBetweenRowsDeg(normal_set(:,:,method), ...
            records(file_index).true_normal);
        plot(records(file_index).t,angle_error, ...
            'Color',curveColor(record_colors(file_index,:),method,numel(records)), ...
            'LineStyle',method_styles{method},'LineWidth',method_widths(method), ...
            'DisplayName',legendLabel(dataset_labels{file_index},method_names{method}));
    end
end
grid on; box on; ylabel('angle [deg]'); title('Angle between estimated and true normal');
applyConfiguredYLim(normal_axes(4),normal_ylim{4});
legend('Location','eastoutside','Interpreter','latex');
xlabel(normal_axes(end),'Time [s]');
set(normal_axes(1:end-1),'XTickLabel',[]);
linkaxes(normal_axes,'x');
applyGlobalXLim(normal_axes,global_xlim);

%% 3. Force estimation x/y/z: raw, bar, and contact-consistent force
force_ylim = {[-60 60],[-60 60],[-60 60]}; % [mN], {x,y,z}; use [] for auto
figure('Name','Force estimation overlay','Color','w','Position',[120 70 1350 850]);
force_axes = gobjects(3,1);
force_names = {'$\hat{f}_{\ell}$','$\bar{f}_{\ell}$','$\hat{f}_{c}$'};
force_styles = {':','--','-'};
for component = 1:3
    force_axes(component) = subplot(3,1,component); hold on;
    for file_index = 1:numel(records)
        force_set = cat(3,records(file_index).f_raw,records(file_index).f_bar,records(file_index).f_c);
        for method = 1:3
            plot(records(file_index).t,1e3*force_set(:,component,method), ...
                'Color',curveColor(record_colors(file_index,:),method,numel(records)), ...
                'LineStyle',force_styles{method},'LineWidth',1.7, ...
                'DisplayName',legendLabel(dataset_labels{file_index},force_names{method}));
        end
    end
    grid on; box on; ylabel(sprintf('f_%s [mN]',axis_names{component}));
    applyConfiguredYLim(force_axes(component),force_ylim{component});
    if component == 1
        title('Force Estimation');
        legend('Location','eastoutside','Interpreter','latex');
    end
end
xlabel(force_axes(end),'Time [s]');
set(force_axes(1:end-1),'XTickLabel',[]);
linkaxes(force_axes,'x');
applyGlobalXLim(force_axes,global_xlim);

%% 4. Normalized force estimation x/y/z versus true surface normal
unit_force_ylim = {[-1.1 1.1],[-1.1 1.1],[-1.1 1.1],[0 90]}; % {x,y,z,error angle deg}; [] for auto
figure('Name','Normalized force vs true normal','Color','w','Position',[140 60 1350 850]);
unit_axes = gobjects(4,1);
for component = 1:3
    unit_axes(component) = subplot(4,1,component); hold on;
    % Draw every true-normal curve before any force direction.
    for file_index = 1:numel(records)
        plot(records(file_index).t,records(file_index).true_normal(:,component), ...
            'Color',[0.76 0.76 0.76],'LineStyle','-','LineWidth',3.0, ...
            'DisplayName',legendLabel(dataset_labels{file_index},'true normal'));
    end
    for file_index = 1:numel(records)
        force_set = cat(3,records(file_index).f_raw_unit, ...
            records(file_index).f_bar_unit,records(file_index).f_c_unit);
        for method = 1:3
            plot(records(file_index).t,force_set(:,component,method), ...
                'Color',curveColor(record_colors(file_index,:),method,numel(records)), ...
                'LineStyle',force_styles{method},'LineWidth',1.6, ...
                'DisplayName',legendLabel(dataset_labels{file_index},force_names{method}));
        end
    end
    grid on; box on;
    applyConfiguredYLim(unit_axes(component),unit_force_ylim{component});
    ylabel(sprintf('%s component [-]',axis_names{component}));
    if component == 1
        title('Normalized force directions');
        legend('Location','eastoutside','Interpreter','latex');
    end
end
unit_axes(4) = subplot(4,1,4); hold on;
for file_index = 1:numel(records)
    unit_set = cat(3,records(file_index).f_raw_unit, ...
        records(file_index).f_bar_unit,records(file_index).f_c_unit);
    for method = 1:3
        direction_error = angleBetweenRowsDeg(unit_set(:,:,method), ...
            records(file_index).true_normal);
        plot(records(file_index).t,direction_error, ...
            'Color',curveColor(record_colors(file_index,:),method,numel(records)), ...
            'LineStyle',force_styles{method},'LineWidth',1.7, ...
            'DisplayName',legendLabel(dataset_labels{file_index},force_names{method}));
    end
end
grid on; box on; ylabel('angle [deg]');
title('Angle between normalized force direction and true normal');
applyConfiguredYLim(unit_axes(4),unit_force_ylim{4});
legend('Location','eastoutside','Interpreter','latex');
xlabel(unit_axes(end),'Time [s]');
set(unit_axes(1:end-1),'XTickLabel',[]);
linkaxes(unit_axes,'x');
applyGlobalXLim(unit_axes,global_xlim);

%% 5. End-effector trajectory and estimated-normal arrows
trajectory_iso_time = [0 60];       % [s], left: isometric view
trajectory_xz_time_1 = [0 30];      % [s], middle: X-Z view
trajectory_xz_time_2 = [30 60];     % [s], right: X-Z view
trajectory_iso_arrow_period = 6.0;  % [s], isometric normal-arrow interval
trajectory_xz_arrow_period = 3.0;   % [s], X-Z normal-arrow interval
trajectory_arrow_length = 0.08;     % [m], displayed arrow length
surface_y_half_width = 0.20;        % [m], surface width = origin_y +/- 20 cm

figure('Name','End-effector trajectory and normal arrows','Color','w', ...
    'Position',[60 180 1700 560]);
trajectory_axes = gobjects(3,1);

% Left: 3-D isometric view and known surface.
trajectory_axes(1) = subplot(1,3,1); hold on;
surface_u = linspace(0,1,501).';
[surface_xz,~] = fiveSectionGeometry(surface_u,cfg);
surface_y = cfg.origin(2)+linspace(-surface_y_half_width,surface_y_half_width,31);
surface_x = repmat(surface_xz(:,1),1,numel(surface_y));
surface_z = repmat(surface_xz(:,2),1,numel(surface_y));
surface_y_mesh = repmat(surface_y,size(surface_xz,1),1);
surf(trajectory_axes(1),surface_x,surface_y_mesh,surface_z, ...
    'FaceColor',[0.45 0.86 0.82],'FaceAlpha',0.34, ...
    'EdgeColor',[0.60 0.82 0.86],'EdgeAlpha',0.10, ...
    'FaceLighting','gouraud','AmbientStrength',0.55, ...
    'DiffuseStrength',0.75,'SpecularStrength',0.22,'SpecularExponent',18, ...
    'DisplayName','reference surface');
for file_index = 1:numel(records)
    selected = timeMask(records(file_index).t,trajectory_iso_time);
    plot3(records(file_index).ee_pos(selected,1),records(file_index).ee_pos(selected,2), ...
        records(file_index).ee_pos(selected,3),'LineWidth',3.2, ...
        'Color',[0.42 0.42 0.42],'DisplayName', ...
        legendLabel(dataset_labels{file_index},'end-effector trajectory'));
    trajectory_normals = cat(3,records(file_index).n_velocity_on_fraw, ...
        records(file_index).n_velocity_on_fbar,records(file_index).n_velocity_off_fc, ...
        records(file_index).n_velocity_on_fc);
    for method = 1:numel(method_names)
        normal_data = trajectory_normals(:,:,method);
        arrows = timeSpacedIndices(records(file_index).t,selected& ...
            all(isfinite(records(file_index).ee_pos),2)& ...
            all(isfinite(normal_data),2),trajectory_iso_arrow_period);
        quiver3(records(file_index).ee_pos(arrows,1),records(file_index).ee_pos(arrows,2), ...
            records(file_index).ee_pos(arrows,3), ...
            trajectory_arrow_length*normal_data(arrows,1), ...
            trajectory_arrow_length*normal_data(arrows,2), ...
            trajectory_arrow_length*normal_data(arrows,3),0, ...
            'Color',curveColor(record_colors(file_index,:),method,numel(records)), ...
            'LineStyle',method_styles{method},'LineWidth',2.2,'MaxHeadSize',0.9, ...
            'DisplayName',legendLabel(dataset_labels{file_index},method_names{method}));
    end
end
grid on; box on; axis equal; view(-42,24);
camlight(trajectory_axes(1),'headlight'); material(trajectory_axes(1),'dull');
xlabel('x [m]'); ylabel('y [m]'); zlabel('z [m]');
title('Isometric view: 0-60 s'); legend('Location','best','Interpreter','latex');

% Middle/right: X-Z projections for the requested time intervals.
xz_windows = {trajectory_xz_time_1,trajectory_xz_time_2};
for panel = 1:2
    trajectory_axes(panel+1) = subplot(1,3,panel+1); hold on;
    plot(surface_xz(:,1),surface_xz(:,2),'Color',[0.45 0.82 0.84], ...
        'LineWidth',6.0,'DisplayName','reference surface');
    for file_index = 1:numel(records)
        selected = timeMask(records(file_index).t,xz_windows{panel});
        plot(records(file_index).ee_pos(selected,1),records(file_index).ee_pos(selected,3), ...
            'LineWidth',3.2,'Color',[0.58 0.58 0.58], ...
            'DisplayName',legendLabel(dataset_labels{file_index},'end-effector trajectory'));
        trajectory_normals = cat(3,records(file_index).n_velocity_on_fraw, ...
            records(file_index).n_velocity_on_fbar,records(file_index).n_velocity_off_fc, ...
            records(file_index).n_velocity_on_fc);
        for method = 1:numel(method_names)
            normal_data = trajectory_normals(:,:,method);
            arrows = timeSpacedIndices(records(file_index).t,selected& ...
                all(isfinite(records(file_index).ee_pos),2)& ...
                all(isfinite(normal_data),2),trajectory_xz_arrow_period);
            quiver(records(file_index).ee_pos(arrows,1),records(file_index).ee_pos(arrows,3), ...
                trajectory_arrow_length*normal_data(arrows,1), ...
                trajectory_arrow_length*normal_data(arrows,3),0, ...
                'Color',curveColor(record_colors(file_index,:),method,numel(records)), ...
                'LineStyle',method_styles{method},'LineWidth',2.2,'MaxHeadSize',0.9, ...
                'DisplayName',legendLabel(dataset_labels{file_index},method_names{method}));
        end
    end
    grid on; box on; axis equal;
    xlabel('x [m]'); ylabel('z [m]');
    title(sprintf('X-Z view: %.0f-%.0f s',xz_windows{panel}));
    legend('Location','best','Interpreter','latex');
end

%% Local functions
function record = prepareRecord(T,file_name,cfg)
t = safeColumn(T,'t_sec');
if all(~isfinite(t)), t = (0:height(T)-1).'; end
first_finite = find(isfinite(t),1);
if ~isempty(first_finite), t = t-t(first_finite); end
vc = columnsXYZ(T,'fp_normal_vc');
t1 = columnsXYZ(T,'fp_normal_t1');
t2 = columnsXYZ(T,'fp_normal_t2');
f_c = columnsXYZ(T,'fp_normal_fcHat');
f_bar = columnsXYZ(T,'fp_normal_fBar');
f_raw = columnsXYZ(T,'fp_normal_fRaw');
ee_pos = columnsXYZ(T,'fp_normal_eePos');
ee_cmd = columnsXYZ(T,'fp_normal_eeCmd');

record.label = erase(file_name,'.csv');
record.t = t;
record.f_c = f_c;
record.f_bar = f_bar;
record.f_raw = f_raw;
record.ee_pos = ee_pos;
record.ee_cmd = ee_cmd;
record.u1_des = safeColumn(T,'u1_des');
record.u2_des = safeColumn(T,'u2_des');
record.v_t1 = sum(vc.*t1,2);
record.v_t2 = sum(vc.*t2,2);
record.velocity = vc;
record.speed_filtered = zeroPhaseLowPass(vecnorm(vc,2,2),t,1.0);
record.battery_voltage = safeColumn(T,'fp_normal_batteryVoltage');
record.thrust_effectiveness = safeColumn(T,'fp_normal_etaHat');
record.attitude_rpy_deg = [safeColumn(T,'attitudeRoll'), ...
    safeColumn(T,'attitudePitch'),safeColumn(T,'attitudeYaw')];
record.mob_torque_world = columnsXYZ(T,'fp_normal_mobTorque');
record.mob_input_torque_body = columnsXYZ(T,'fp_normal_mobInputTorqueBody');
record.force_desired = safeColumn(T,'forceDesired');
record.fn_hat = safeColumn(T,'fp_normal_fnHat');
record.n_firmware = columnsXYZ(T,'fp_normal_nHat');
record.n_velocity_on_fbar = offlineNormalEstimator(t,vc,f_bar,cfg,true);
record.n_velocity_on_fraw = offlineNormalEstimator(t,vc,f_raw,cfg,true);
record.n_velocity_on_fc = offlineNormalEstimator(t,vc,f_c,cfg,true);
record.n_velocity_off_fc = offlineNormalEstimator(t,vc,f_c,cfg,false);
record.f_c_unit = normalizeRows(f_c,1e-12);
record.f_bar_unit = normalizeRows(f_bar,1e-12);
record.f_raw_unit = normalizeRows(f_raw,1e-12);
[record.geometry_cfg,record.geometry_rms,record.surface_loop_time] = ...
    fitFiveSectionPose(t,ee_pos,record.force_desired,record.u2_des, ...
        cfg.fit_post_motion_sec,cfg);
[record.true_normal,record.surface_section,record.surface_arc,record.surface_distance, ...
    record.surface_bounds] = trueNormalFromKnownGeometry( ...
    ee_pos,record.geometry_cfg,cfg.true_normal_max_distance);
record.true_normal=holdEndpointNormalThroughFinalDwell( ...
    record.true_normal,t,record.u2_des,cfg.final_contact_hold_sec);
[record.wall_yaw_fit_deg,record.wall_yaw_fit_rms,record.wall_yaw_fit_points] = ...
    fitWallYawFromContactTrajectory(t,ee_pos,record.u2_des,record.surface_arc, ...
    record.surface_distance,record.surface_loop_time,cfg.true_normal_max_distance, ...
    cfg.wall_yaw_fit_max_deg);
record.true_normal_wall_yaw_fitted = rotateNormalsByYaw( ...
    record.true_normal,deg2rad(record.wall_yaw_fit_deg));
middlePlaneMid=0.5*(record.surface_bounds(3)+record.surface_bounds(4));
upperCurveMid=0.5*(record.surface_bounds(4)+record.surface_bounds(5));
record.friction_plane_mask=record.surface_distance<=cfg.true_normal_max_distance & ...
    record.surface_arc>=middlePlaneMid-0.10&record.surface_arc<=middlePlaneMid;
record.friction_curve_mask=record.surface_distance<=cfg.true_normal_max_distance & ...
    record.surface_arc>=upperCurveMid&record.surface_arc<=record.surface_bounds(5);
record.friction_mask=record.friction_plane_mask|record.friction_curve_mask;
fprintf('  %s | surface RMS=%.2f mm, closed sweep=%.2f-%.2f s\n', ...
    record.label,1e3*record.geometry_rms,record.surface_loop_time);
fprintf('       wall yaw fit=%+.3f deg, XY-line RMS=%.2f mm (%d spatial bins)\n', ...
    record.wall_yaw_fit_deg,1e3*record.wall_yaw_fit_rms,record.wall_yaw_fit_points);
end

function n_history = offlineNormalEstimator(t,velocity,force,cfg,use_qg)
% Offline directional-memory normal estimator. The normal-rate update is
% intentionally not velocity-gated; velocity is used only for optional q_g.
n_samples = numel(t); n_history = nan(n_samples,3);
L = zeros(3); n = nan(3,1); initialized = false;
for sample = 1:n_samples
    if ~all(isfinite([velocity(sample,:) force(sample,:)])), continue; end
    force_norm = norm(force(sample,:));
    if force_norm <= cfg.eps_f, continue; end
    qf = force(sample,:).'/force_norm;
    v = velocity(sample,:).'; v2 = dot(v,v);
    if use_qg && cfg.eps_v > 0
        q = qf-v*(dot(v,qf)/(v2+cfg.eps_v));
    else
        q = qf;
    end
    q_norm = norm(q);
    if ~isfinite(q_norm) || q_norm <= 1e-6, continue; end
    q = q/q_norm;
    if sample == 1, dt = 0.01; else, dt = t(sample)-t(sample-1); end
    if ~isfinite(dt) || dt <= 0, dt = 0.01; end
    % Firmware task runs at 100 Hz; split larger logger intervals accordingly.
    steps = max(1,ceil(dt/0.01)); sub_dt = dt/steps;
    for substep = 1:steps
        L = L+sub_dt*(-cfg.beta*L+cfg.beta*(q*q.'));
        if ~initialized
            n = q; initialized = true;
        else
            Ln = L*n;
            n_dot = cfg.gamma*(Ln-n*dot(n,Ln));
            n_next = n+sub_dt*n_dot;
            if norm(n_next) > 1e-6, n = n_next/norm(n_next); else, n = q; end
        end
    end
    if dot(n,force(sample,:).') < 0, n = -n; end
    n_history(sample,:) = n.';
end
end

function filtered=zeroPhaseLowPass(data,t,cutoffHz)
% Forward/backward first-order RC low-pass for display without phase delay.
filtered=nan(size(data)); rc=1/(2*pi*cutoffHz);
for column=1:size(data,2)
    valid=isfinite(t)&isfinite(data(:,column));
    if sum(valid)<2, continue; end
    x=interp1(t(valid),data(valid,column),t,'linear','extrap');
    forward=x;
    for sample=2:numel(t)
        dt=t(sample)-t(sample-1);
        if ~isfinite(dt)||dt<=0, dt=0.01; end
        alpha=dt/(rc+dt);
        forward(sample)=forward(sample-1)+alpha*(x(sample)-forward(sample-1));
    end
    backward=forward;
    for sample=numel(t)-1:-1:1
        dt=t(sample+1)-t(sample);
        if ~isfinite(dt)||dt<=0, dt=0.01; end
        alpha=dt/(rc+dt);
        backward(sample)=backward(sample+1)+alpha*(forward(sample)-backward(sample+1));
    end
    backward(~valid)=nan; filtered(:,column)=backward;
end
end

function [fittedCfg,rmsError,loopTime] = ...
    fitFiveSectionPose(t,eePos,forceDesired,u2Desired,postMotionSec,cfg)
% Fit only the X-Z translation of the calibrated five-section shape. Use
% the commanded contact/motion interval so approach and return tails cannot
% pull the fitted surface away from the actual traversal.
valid=isfinite(t)&all(isfinite(eePos(:,[1 3])),2);
forceFinite=forceDesired(isfinite(forceDesired));
u2Finite=abs(u2Desired(isfinite(u2Desired)));
if ~isempty(forceFinite)&&~isempty(u2Finite)
    forceThreshold=max(1e-6,0.1*max(forceFinite));
    motionThreshold=max(1e-6,0.1*max(u2Finite));
    contactStart=find(isfinite(forceDesired)&forceDesired>forceThreshold,1,'first');
    motionEnd=find(isfinite(u2Desired)&abs(u2Desired)>motionThreshold,1,'last');
else
    contactStart=[]; motionEnd=[];
end
if ~isempty(contactStart)&&~isempty(motionEnd)&&motionEnd>contactStart
    fitEndTime=t(motionEnd)+postMotionSec;
    % Some logs stop publishing u2_des immediately after motion, while EE
    % position continues through takeoff/fall-away. Do not let that tail
    % shift the fitted wall pose. Logs that publish a finite zero command
    % during the final contact hold still retain that useful dwell data.
    commandValid=isfinite(u2Desired);
    loopIdx=find(valid&commandValid& ...
        (1:numel(t)).'>=contactStart&t<=fitEndTime);
else
    warning('Contact/motion commands unavailable; falling back to closed-loop detection.');
    validIdx=find(valid); pointsAll=eePos(validIdx,[1 3]);
    [loopStart,loopEnd]=longestClosedLoop(pointsAll,0.035,1.0);
    loopIdx=validIdx(loopStart:loopEnd);
end
loopPoints=eePos(loopIdx,[1 3]);

% Spatial binning prevents slow sections and dwell time from dominating.
zEdges=linspace(min(loopPoints(:,2)),max(loopPoints(:,2)),101);
fitPoints=zeros(0,2);
for bin=1:numel(zEdges)-1
    selected=loopPoints(:,2)>=zEdges(bin)&loopPoints(:,2)<zEdges(bin+1);
    if bin==numel(zEdges)-1, selected=selected|loopPoints(:,2)==zEdges(end); end
    if any(selected), fitPoints(end+1,:)=median(loopPoints(selected,:),1); end %#ok<AGROW>
end
localCfg=cfg; localCfg.origin([1 3])=[0 0];
[localCenterline,~]=fiveSectionGeometry(linspace(0,1,2001).',localCfg);
originGuess=median(fitPoints-localCenterline( ...
    round(linspace(1,size(localCenterline,1),size(fitPoints,1))),:),1);
cost=@(origin)mean(min(pairwiseDistance2D(fitPoints,localCenterline+origin),[],2).^2);
originXZ=fminsearch(cost,originGuess,optimset('Display','off','TolX',1e-10,'TolFun',1e-12));
fittedCfg=cfg; fittedCfg.origin=[originXZ(1),median(eePos(loopIdx,2)),originXZ(2)];
distances=min(pairwiseDistance2D(fitPoints,localCenterline+originXZ),[],2);
rmsError=sqrt(mean(distances.^2)); loopTime=[t(loopIdx(1)) t(loopIdx(end))];
end

function [bestStart,bestEnd] = longestClosedLoop(points,closureTolerance,minLoopLength)
s=[0;cumsum(vecnorm(diff(points,1,1),2,2))];
bestStart=1; bestEnd=size(points,1); bestLength=-inf;
stride=max(1,floor(size(points,1)/1200));
for startIndex=1:stride:size(points,1)
    eligible=find(s-s(startIndex)>=minLoopLength & ...
        vecnorm(points-points(startIndex,:),2,2)<=closureTolerance);
    if isempty(eligible), continue; end
    [candidateLength,which]=max(s(eligible)-s(startIndex));
    if candidateLength>bestLength
        bestLength=candidateLength; bestStart=startIndex; bestEnd=eligible(which);
    end
end
if bestLength<minLoopLength
    warning('No closed surface sweep detected; using all finite EE samples.');
    bestStart=1; bestEnd=size(points,1);
end
end

function distance=pairwiseDistance2D(a,b)
delta=reshape(a,[],1,2)-reshape(b,1,[],2);
distance=sqrt(sum(delta.^2,3));
end

function [yawDeg,fitRms,pointCount]=fitWallYawFromContactTrajectory( ...
    t,eePos,u2Desired,surfaceArc,surfaceDistance,loopTime,maxDistance,maxYawDeg)
% The nominal surface is extruded along local Y. A small mounting yaw makes
% a constant-local-Y traversal follow y = y0 + tan(yaw)*(x-x0). Fit that
% relation on the first upward calibration pass. Later passes can contain
% wind/contact-control lateral drift that is not a rigid wall-yaw error.
% Spatial-bin medians prevent sample density from biasing the fit.
baseValid=isfinite(t)&all(isfinite(eePos(:,1:2)),2)&isfinite(surfaceArc)& ...
    isfinite(surfaceDistance)&surfaceDistance<=maxDistance& ...
    t>=loopTime(1)&t<=loopTime(2);
finiteCommand=abs(u2Desired(isfinite(u2Desired)));
if isempty(finiteCommand)
    warning('Wall yaw fit skipped: u2_des is unavailable.');
    yawDeg=0.0; fitRms=nan; pointCount=0; return;
end
threshold=max(1e-6,0.1*max(finiteCommand));
upward=isfinite(u2Desired)&u2Desired>threshold&baseValid;
edgesPass=diff([false;upward;false]);
passStarts=find(edgesPass==1); passStops=find(edgesPass==-1)-1;
if isempty(passStarts)
    warning('Wall yaw fit skipped: no valid upward calibration pass.');
    yawDeg=0.0; fitRms=nan; pointCount=0; return;
end
valid=false(size(t));
valid(passStarts(1):passStops(1))=baseValid(passStarts(1):passStops(1));
arc=surfaceArc(valid); xy=eePos(valid,1:2);
yawDeg=0.0; fitRms=nan; pointCount=0;
if numel(arc)<10
    warning('Wall yaw fit skipped: fewer than 10 valid contact samples.');
    return;
end
arcMin=min(arc); arcMax=max(arc);
if ~isfinite(arcMin)||~isfinite(arcMax)||arcMax<=arcMin
    warning('Wall yaw fit skipped: contact arc has no usable span.');
    return;
end
edges=linspace(arcMin,arcMax,81);
binned=zeros(0,2);
for bin=1:numel(edges)-1
    selected=arc>=edges(bin)&arc<edges(bin+1);
    if bin==numel(edges)-1, selected=selected|arc==edges(end); end
    if any(selected), binned(end+1,:)=median(xy(selected,:),1); end %#ok<AGROW>
end
pointCount=size(binned,1);
if pointCount<5
    warning('Wall yaw fit skipped: fewer than 5 occupied spatial bins.');
    return;
end
x=binned(:,1)-median(binned(:,1));
y=binned(:,2)-median(binned(:,2));
denominator=sum(x.^2);
if denominator<=1e-10
    warning('Wall yaw fit skipped: insufficient X excursion.');
    return;
end
slope=sum(x.*y)/denominator;
rawYawDeg=rad2deg(atan(slope));
if abs(rawYawDeg)>maxYawDeg
    warning('Wall yaw fit %.3f deg exceeds bound %.3f deg; clamping.', ...
        rawYawDeg,maxYawDeg);
    yawDeg=sign(rawYawDeg)*maxYawDeg;
else
    yawDeg=rawYawDeg;
end
fittedY=median(binned(:,2))+tand(yawDeg)*x;
fitRms=sqrt(mean((binned(:,2)-fittedY).^2));
end

function rotated=rotateNormalsByYaw(normals,yawRad)
rotated=normals;
valid=all(isfinite(normals),2);
c=cos(yawRad); s=sin(yawRad);
rotated(valid,1)=c*normals(valid,1)-s*normals(valid,2);
rotated(valid,2)=s*normals(valid,1)+c*normals(valid,2);
end

function [true_normal,section_id,arc_position,surface_distance,bounds] = ...
    trueNormalFromKnownGeometry(ee_pos,cfg,max_distance)
u = linspace(0,1,2001).';
[centerline,theta] = fiveSectionGeometry(u,cfg);
normal_dense = [-sin(theta),zeros(size(theta)),cos(theta)];
true_normal = nan(size(ee_pos));
section_id=nan(size(ee_pos,1),1); arc_position=nan(size(ee_pos,1),1);
surface_distance=nan(size(ee_pos,1),1);
turns=abs(deg2rad(cfg.turn_angles_deg));
lengths=[cfg.plane_lengths(1),cfg.curve_radius*turns(1),cfg.plane_lengths(2), ...
    cfg.curve_radius*turns(2),cfg.plane_lengths(3)];
bounds=[0 cumsum(lengths)]; denseArc=u*bounds(end);
for sample = 1:size(ee_pos,1)
    if ~all(isfinite(ee_pos(sample,[1 3]))), continue; end
    [distance_squared,nearest] = min(sum((centerline-ee_pos(sample,[1 3])).^2,2));
    surface_distance(sample)=sqrt(distance_squared); arc_position(sample)=denseArc(nearest);
    section_id(sample)=find(arc_position(sample)<=bounds(2:end)+eps,1,'first');
    if sqrt(distance_squared)<=max_distance
        true_normal(sample,:) = normal_dense(nearest,:);
    end
end
end

function [points,theta_out] = fiveSectionGeometry(u,cfg)
theta = deg2rad(cfg.initial_tangent_deg);
turns = -abs(deg2rad(cfg.turn_angles_deg)); radius = cfg.curve_radius;
plane_lengths = cfg.plane_lengths;
lengths = [plane_lengths(1) radius*abs(turns(1)) plane_lengths(2) ...
    radius*abs(turns(2)) plane_lengths(3)];
bounds = [0 cumsum(lengths)]; s = u*bounds(end);
points = nan(numel(u),2); theta_out = nan(numel(u),1);
position = cfg.origin([1 3]);
for segment = 1:5
    if segment < 5, selected = s>=bounds(segment)&s<bounds(segment+1); ...
    else, selected = s>=bounds(segment)&s<=bounds(segment+1)+eps; end
    local_s = s(selected)-bounds(segment);
    if mod(segment,2)==1
        points(selected,:) = position+local_s.*[cos(theta) sin(theta)];
        theta_out(selected) = theta;
        position = position+plane_lengths((segment+1)/2)*[cos(theta) sin(theta)];
    else
        turn = turns(segment/2);
        curvature = sign(turn)/radius; local_turn = curvature*local_s;
        points(selected,1) = position(1)+(sin(theta+local_turn)-sin(theta))/curvature;
        points(selected,2) = position(2)+(-cos(theta+local_turn)+cos(theta))/curvature;
        theta_out(selected) = theta+local_turn;
        position = position+[(sin(theta+turn)-sin(theta))/curvature, ...
            (-cos(theta+turn)+cos(theta))/curvature];
        theta = theta+turn;
    end
end
end

function contactTime=contactStartTime(record)
% The automatic sequence raises forceDesired when surface contact begins.
% Fall back to a sustained measured-normal-force threshold for older CSVs.
contactTime=nan;
desired=record.force_desired;
finiteDesired=desired(isfinite(desired));
if ~isempty(finiteDesired)
    threshold=max(1e-6,0.1*max(finiteDesired));
    first=find(isfinite(desired)&desired>threshold,1,'first');
    if ~isempty(first), contactTime=record.t(first); return; end
end
measured=record.fn_hat;
finiteTime=record.t(isfinite(record.t));
if numel(finiteTime)<2, return; end
sampleDt=median(diff(finiteTime));
if ~isfinite(sampleDt)||sampleDt<=0, return; end
candidate=isfinite(measured)&measured>0.005;
runLength=max(1,round(0.2/sampleDt));
sustained=movsum(candidate,[0 runLength-1])>=runLength;
first=find(sustained,1,'first');
if ~isempty(first), contactTime=record.t(first); end
end

function trueNormal=holdEndpointNormalThroughFinalDwell(trueNormal,t,u2Desired,holdSec)
% An extended final descent can pass beyond the fitted surface endpoint.
% Preserve its last valid normal through the descent tail and final dwell.
finiteCommand=abs(u2Desired(isfinite(u2Desired)));
if isempty(finiteCommand), return; end
threshold=max(1e-6,0.1*max(finiteCommand));
motionEnd=find(isfinite(u2Desired)&abs(u2Desired)>threshold,1,'last');
if isempty(motionEnd), return; end
lastValid=find((1:numel(t)).'<=motionEnd&all(isfinite(trueNormal),2),1,'last');
if isempty(lastValid), return; end
holdEnd=find(isfinite(t)&t<=t(motionEnd)+holdSec,1,'last');
if isempty(holdEnd), holdEnd=motionEnd; end
fillRange=lastValid:holdEnd;
trueNormal(fillRange,:)=repmat(trueNormal(lastValid,:),numel(fillRange),1);
end

function endTime=motionEndTime(record,finalContactHoldSec)
% u2_des is nonzero during each upward/downward automatic surface pass.
% Include the following fixed-contact hold, but exclude return/disarm.
endTime=nan;
command=record.u2_des;
finiteCommand=abs(command(isfinite(command)));
if isempty(finiteCommand), return; end
threshold=max(1e-6,0.1*max(finiteCommand));
last=find(isfinite(command)&abs(command)>threshold,1,'last');
if ~isempty(last)
    requestedEnd=record.t(last)+finalContactHoldSec;
    finiteTimes=record.t(isfinite(record.t));
    endTime=min(requestedEnd,max(finiteTimes));
end
end

function x = safeColumn(T,name)
variables = string(T.Properties.VariableNames);
index = find(strcmpi(variables,string(name)),1);
if isempty(index), x = nan(height(T),1); else, x = double(T{:,index}); end
x = x(:);
end

function xyz = columnsXYZ(T,prefix)
xyz = [safeColumn(T,string(prefix)+'X'),safeColumn(T,string(prefix)+'Y'), ...
    safeColumn(T,string(prefix)+'Z')];
end

function unit = normalizeRows(x,threshold)
magnitude = vecnorm(x,2,2); unit = nan(size(x));
valid = all(isfinite(x),2)&isfinite(magnitude)&magnitude>threshold;
unit(valid,:) = x(valid,:)./magnitude(valid);
end

function color = curveColor(base,method,record_count)
if method == 4
    % Velocity correction OFF + f_c: fixed light purple for easy comparison.
    color = [0.72 0.52 0.82];
    return;
end
if record_count == 1
    % With one CSV, distinguish curve meanings using clearly different hues.
    palette = lines(7);
    color = palette(method,:);
else
    % With overlays, preserve each CSV's identity and vary its shade by method.
    mix = [0.00 0.18 0.35 0.52 0.68];
    color = (1-mix(method))*base+mix(method)*[0.15 0.15 0.15];
end
end

function resultTable=printOfflineMetricTable(records,metricXLim,referenceName)
if nargin<3, referenceName='true normal'; end
methodLabels={ ...
    'M1: Raw Force + Velocity Projection', ...
    'M2: Thrust-Corrected Force + Velocity Projection', ...
    'M3: Reconstructed Force', ...
    'M4: Proposed (Full Method)'};
forceEvidence={'Raw force f_l_hat','Thrust-corrected force f_l_bar', ...
    'Reconstructed force f_c_hat','Reconstructed force f_c_hat'};
velocityCorrection={'ON','ON','OFF','ON'};
overallSquared=zeros(1,4); overallCount=zeros(1,4);
windSquared=zeros(1,4); windCount=zeros(1,4);
staticSquared=zeros(1,4); staticCount=zeros(1,4);
for fileIndex=1:numel(records)
    r=records(fileIndex);
    normalSet=cat(3,r.n_velocity_on_fraw,r.n_velocity_on_fbar, ...
        r.n_velocity_off_fc,r.n_velocity_on_fc);
    overallMask=isfinite(r.t);
    if ~isempty(metricXLim)
        overallMask=overallMask&r.t>=metricXLim(1)&r.t<=metricXLim(2);
    end
    intervals=planeSequenceIntervals(r);
    planeTwo=find([intervals.plane]==2);
    windMask=false(size(r.t));
    if numel(planeTwo)>=2
        windInterval=intervals(planeTwo(2));
        windMask=r.t>=windInterval.start&r.t<=windInterval.stop;
    end
    for method=1:4
        errorDeg=angleBetweenRowsDeg(normalSet(:,:,method),r.true_normal);
        overallValid=overallMask&isfinite(errorDeg);
        windValid=overallMask&windMask&isfinite(errorDeg);
        staticValid=overallMask&~windMask&isfinite(errorDeg);
        overallSquared(method)=overallSquared(method)+sum(errorDeg(overallValid).^2);
        overallCount(method)=overallCount(method)+sum(overallValid);
        windSquared(method)=windSquared(method)+sum(errorDeg(windValid).^2);
        windCount(method)=windCount(method)+sum(windValid);
        staticSquared(method)=staticSquared(method)+sum(errorDeg(staticValid).^2);
        staticCount(method)=staticCount(method)+sum(staticValid);
    end
end
overallRmse=sqrt(overallSquared./max(overallCount,1));
windRmse=sqrt(windSquared./max(windCount,1));
staticRmse=sqrt(staticSquared./max(staticCount,1));
fprintf('\nOffline normal-estimator definitions | reference: %s\n',referenceName);
fprintf('%-6s %-34s %-20s\n','Mode','Force Evidence','Velocity Correction');
fprintf('%s\n',repmat('-',1,66));
for method=1:4
    fprintf('%-6s %-34s %-20s\n',sprintf('M%d',method), ...
        forceEvidence{method},velocityCorrection{method});
end
fprintf('\n%-52s %18s %18s %20s\n','Method','Overall RMSE [deg]', ...
    'Wind RMSE [deg]','Static RMSE [deg]');
fprintf('%s\n',repmat('-',1,112));
for method=1:4
    fprintf('%-52s %18.3f %18.3f %20.3f\n',methodLabels{method}, ...
        overallRmse(method),windRmse(method),staticRmse(method));
end
fprintf('\n');

% Keep the numerical result available in the script workspace, matching the
% paper Table-I layout without meaningless n=1 standard-deviation columns.
Method=methodLabels(:);
ThrustComp=[false;true;true;true];
ForceRecon=[false;false;true;true];
VelocityProjection=[true;true;false;true];
OverallRMSE_deg=overallRmse(:);
WindRMSE_deg=windRmse(:);
StaticRMSE_deg=staticRmse(:);
resultTable=table(Method,ThrustComp,ForceRecon,VelocityProjection, ...
    OverallRMSE_deg,WindRMSE_deg,StaticRMSE_deg);
fprintf('Single-trial Table I (direct RMSE; no between-trial SD)\n');
disp(resultTable);
end

function plotSingleTrialFiveRow(records,datasetLabels,methodNames, ...
    globalXLim,figureOriginIn,figureName)
if nargin<6, figureName='Single-trial 5-row normal estimation'; end
% Match Fig. 7 styling in data_1st_Exp_overlay_aligned.m.
lineScale=0.85;
methodColors=[0.00 0.30 0.90; 0.90 0.10 0.10; ...
              0.00 0.58 0.24; 0.58 0.12 0.78];
methodStyles={':','--','-.','-'};
methodWidths=[1.35 1.35 1.45 1.85]*lineScale;
referenceWidth=1.35*lineScale*1.5;
speedColor=[0.20 0.32 0.42]; speedWidth=1.25*lineScale;
fig=figure('Name',figureName,'NumberTitle','off','Color','w', ...
    'Renderer','painters');
applyFiveRowPaperStyle(fig,[3.6 4.8],figureOriginIn);
left=0.19; right=0.975; bottom=0.09; top=0.915;
weights=[0.75 0.75 0.75 1.00 1.30]; weights=weights/sum(weights);
rowGaps=[0.045 0.016 0.016 0.045];
heights=(top-bottom-sum(rowGaps))*weights;
ax=gobjects(5,1); upper=top;
for row=1:5
    ax(row)=axes('Parent',fig,'Units','normalized', ...
        'Position',[left upper-heights(row) right-left heights(row)]);
    hold(ax(row),'on');
    if row<5, upper=upper-heights(row)-rowGaps(row); end
    set(ax(row),'FontName','Times New Roman','FontSize',9, ...
        'LineWidth',0.7*lineScale,'Box','on','TickDir','out', ...
        'TickLength',[0.004 0.004],'XGrid','on','YGrid','on', ...
        'GridAlpha',0.10,'GridLineStyle',':','Layer','top');
end
allSpeed=vertcat(records.speed_filtered); allSpeed=allSpeed(isfinite(allSpeed));
if isempty(allSpeed), speedTop=0.15;
else, speedTop=max(0.10,0.05*ceil(1.10*max(allSpeed)/0.05)); end
normalExtent=[]; errorExtent=[];
for fileIndex=1:numel(records)
    r=records(fileIndex);
    normalSet=cat(3,r.n_velocity_on_fraw,r.n_velocity_on_fbar, ...
        r.n_velocity_off_fc,r.n_velocity_on_fc);
    normalExtent=[normalExtent;r.true_normal(:);normalSet(:)]; %#ok<AGROW>
    for method=1:4
        errorDeg=angleBetweenRowsDeg(normalSet(:,:,method),r.true_normal);
        errorExtent=[errorExtent;errorDeg(:)]; %#ok<AGROW>
    end
end
normalExtent=normalExtent(isfinite(normalExtent));
if isempty(normalExtent), normalAmplitude=1.1;
else, normalAmplitude=max(1.1,ceil(10*max(abs(normalExtent)))/10); end
errorExtent=errorExtent(isfinite(errorExtent));
if isempty(errorExtent), errorTop=90;
else, errorTop=max(10,10*ceil(1.03*max(errorExtent)/10)); end
ylim(ax(1),[0 speedTop]); ylim(ax(2:4),[-normalAmplitude normalAmplitude]);
ylim(ax(5),[0 errorTop]);
addCurvatureShading(ax,records(1));
legendHandles=gobjects(1,5);
for fileIndex=1:numel(records)
    r=records(fileIndex);
    plot(ax(1),r.t,r.speed_filtered,'Color',speedColor,'LineWidth',speedWidth, ...
        'DisplayName',legendLabel(datasetLabels{fileIndex},'measured'));
    normalSet=cat(3,r.n_velocity_on_fraw,r.n_velocity_on_fbar, ...
        r.n_velocity_off_fc,r.n_velocity_on_fc);
    for component=1:3
        for method=1:4
            h=plot(ax(component+1),r.t,normalSet(:,component,method), ...
                'Color',methodColors(method,:), ...
                'LineStyle',methodStyles{method},'LineWidth',methodWidths(method), ...
                'DisplayName',legendLabel(datasetLabels{fileIndex},methodNames{method}));
            if fileIndex==1&&component==1, legendHandles(method+1)=h; end
        end
        h=plot(ax(component+1),r.t,r.true_normal(:,component),'--', ...
            'Color',[0 0 0],'LineWidth',referenceWidth, ...
            'DisplayName',legendLabel(datasetLabels{fileIndex},'Reference'));
        if fileIndex==1&&component==1, legendHandles(1)=h; end
    end
    for method=1:4
        errorDeg=angleBetweenRowsDeg(normalSet(:,:,method),r.true_normal);
        plot(ax(5),r.t,errorDeg,'Color',methodColors(method,:), ...
            'LineStyle',methodStyles{method},'LineWidth',methodWidths(method), ...
            'DisplayName',legendLabel(datasetLabels{fileIndex},methodNames{method}));
    end
end
ylabel(ax(1),{'$\|\mathbf{v}_c\|$','(m/s)'},'Interpreter','latex');
ylabel(ax(2),'$n_x$','Interpreter','latex');
ylabel(ax(3),'$n_y$','Interpreter','latex');
ylabel(ax(4),'$n_z$','Interpreter','latex');
ylabel(ax(5),'$e_n$ (deg)','Interpreter','latex');
finishOverviewAxes(ax,globalXLim);
limits=xlim(ax(1)); firstTick=ceil(limits(1)/10)*10; lastTick=floor(limits(2)/10)*10;
if lastTick>=firstTick, set(ax,'XTick',firstTick:10:lastTick); end
% The current reference Fig. 7 configuration hides all axis titles.
for row=1:5, ylabel(ax(row),''); end
xlabel(ax(5),'');
% The reference paper figure hides the legend; retain handles for easy manual use.
setappdata(fig,'LegendHandles',legendHandles);
setappdata(fig,'LegendLabels',{'Reference','M1','M2','M3','M4'});
end

function applyFiveRowPaperStyle(fig,sizeIn,originIn)
% Local equivalent of fp.paperStyle used by the reference script.
set(fig,'Units','inches','Position',[originIn sizeIn], ...
    'PaperUnits','inches','PaperPosition',[0 0 sizeIn],'PaperSize',sizeIn, ...
    'DefaultAxesFontName','Times New Roman','DefaultAxesFontSize',9, ...
    'DefaultTextFontName','Times New Roman','DefaultTextFontSize',9, ...
    'DefaultAxesLabelFontSizeMultiplier',10/9, ...
    'DefaultAxesTitleFontSizeMultiplier',10/9, ...
    'DefaultAxesTitleFontWeight','normal','DefaultAxesLineWidth',0.75, ...
    'DefaultAxesBox','on','DefaultAxesTickDir','out', ...
    'DefaultAxesGridAlpha',0.10,'DefaultAxesGridLineStyle',':', ...
    'DefaultAxesLayer','top','DefaultLineLineWidth',1.35);
setappdata(fig,'PaperSizeIn',sizeIn);
end

function addCurvatureShading(ax,record)
curveMask=isfinite(record.t)&ismember(record.surface_section,[2 4]);
edges=diff([false;curveMask;false]);
starts=find(edges==1); stops=find(edges==-1)-1;
for axisIndex=1:numel(ax)
    limits=ylim(ax(axisIndex));
    for run=1:numel(starts)
        x0=record.t(starts(run)); x1=record.t(stops(run));
        p=patch(ax(axisIndex),[x0 x1 x1 x0],limits([1 1 2 2]), ...
            [0.93 0.93 0.93],'EdgeColor','none','HandleVisibility','off');
        uistack(p,'bottom');
    end
end
end

function plotEndEffectorPositionXYZ(records,datasetLabels,recordColors, ...
    globalXLim,figurePosition)
figure('Name','End-effector position x/y/z','Color','w','Position',figurePosition);
layout=tiledlayout(3,1,'TileSpacing','compact','Padding','compact');
ax=gobjects(3,1); axisNames={'x','y','z'};
for component=1:3
    ax(component)=nexttile(layout); hold(ax(component),'on');
    for fileIndex=1:numel(records)
        plot(ax(component),records(fileIndex).t, ...
            records(fileIndex).ee_cmd(:,component),'--','LineWidth',1.7, ...
            'Color',[0.25 0.25 0.25], ...
            'DisplayName',legendLabel(datasetLabels{fileIndex},'command'));
        plot(ax(component),records(fileIndex).t, ...
            records(fileIndex).ee_pos(:,component),'LineWidth',1.9, ...
            'Color',recordColors(fileIndex,:), ...
            'DisplayName',legendLabel(datasetLabels{fileIndex},'measured'));
    end
    ylabel(ax(component),sprintf('%s_{EE} [m]',axisNames{component}));
    grid(ax(component),'on'); box(ax(component),'on');
end
title(ax(1),'End-effector Position');
legend(ax(1),'Location','eastoutside','Interpreter','none');
addPlaneSequenceShading(ax,records(1));
finishOverviewAxes(ax,globalXLim);
end

function plotFirstExperimentKeyDisplays(records,datasetLabels,recordColors,globalXLim,cfg, ...
    windowOrigin,windowWidth,subplotRowHeight)
windowGap=[20 45];
summaryHeight=5*subplotRowHeight;
visualHeight=3*subplotRowHeight;
x=windowOrigin(1); y=windowOrigin(2);
summaryFig=figure('Name','First experiment: traversal and normal estimation', ...
    'Color','w','Position',[x y windowWidth summaryHeight]);
ascendingFig=figure('Name','First experiment: ascending traversal', ...
    'Color','w','Position',[x+windowWidth+windowGap(1), ...
    y+visualHeight+windowGap(2),windowWidth,visualHeight]);
descendingFig=figure('Name','First experiment: descending traversal', ...
    'Color','w','Position',[x+2*(windowWidth+windowGap(1)), ...
    y+visualHeight+windowGap(2),windowWidth,visualHeight]);
barFig=figure('Name','First experiment: plane-2 comparison', ...
    'Color','w','Position',[x+windowWidth+windowGap(1),y,windowWidth,visualHeight]);
leftPanel=uipanel(summaryFig,'Units','normalized','Position',[0 0 1 1], ...
    'BackgroundColor','w','BorderType','none');
trajPanels=gobjects(2,1);
trajPanels(1)=uipanel(ascendingFig,'Units','normalized','Position',[0 0 1 1], ...
    'BackgroundColor','w','BorderType','none');
trajPanels(2)=uipanel(descendingFig,'Units','normalized','Position',[0 0 1 1], ...
    'BackgroundColor','w','BorderType','none');
barPanel=uipanel(barFig,'Units','normalized','Position',[0 0 1 1], ...
    'BackgroundColor','w','BorderType','none');

% Left: speed and the four offline normal-estimator metrics.
layout=tiledlayout(leftPanel,5,1,'TileSpacing','compact','Padding','compact');
ax=gobjects(5,1);
for row=1:5, ax(row)=nexttile(layout); hold(ax(row),'on'); end
metricLabels={'m1','m2','m3','m4'};
metricStyles={':','--','-','-.'};
for fileIndex=1:numel(records)
    r=records(fileIndex); c=recordColors(fileIndex,:);
    plot(ax(1),r.t,r.speed_filtered,'Color',c,'LineWidth',1.7, ...
        'DisplayName',legendLabel(datasetLabels{fileIndex},'measured'));
    normalSet=cat(3,r.n_velocity_on_fraw,r.n_velocity_on_fbar, ...
        r.n_velocity_off_fc,r.n_velocity_on_fc);
    for component=1:3
        plot(ax(component+1),r.t,r.true_normal(:,component),'--', ...
            'Color',[0.25 0.25 0.25],'LineWidth',1.6,'HandleVisibility','off');
        for method=1:4
            plot(ax(component+1),r.t,normalSet(:,component,method), ...
                'Color',curveColor(c,method,numel(records)), ...
                'LineStyle',metricStyles{method},'LineWidth',1.7, ...
                'DisplayName',legendLabel(datasetLabels{fileIndex},metricLabels{method}));
        end
    end
    for method=1:4
        errorDeg=angleBetweenRowsDeg(normalSet(:,:,method),r.true_normal);
        plot(ax(5),r.t,errorDeg,'Color',curveColor(c,method,numel(records)), ...
            'LineStyle',metricStyles{method},'LineWidth',1.7, ...
            'DisplayName',legendLabel(datasetLabels{fileIndex},metricLabels{method}));
    end
end
ylabel(ax(1),'|v| [m/s]'); title(ax(1),'Traversal Velocity Norm');
ylabel(ax(2),'n_x [-]'); ylabel(ax(3),'n_y [-]'); ylabel(ax(4),'n_z [-]');
title(ax(2),'Normal Vector Estimation');
ylabel(ax(5),'e_n [deg]'); title(ax(5),'Normal Estimation Error Angle');
ylim(ax(1),[0 0.15]);
ylim(ax(2:4),[-1.1 1.1]); ylim(ax(5),[0 60]);
for row=1:5, grid(ax(row),'on'); box(ax(row),'on'); end
legend(ax(1),'Location','best','Interpreter','none');
legend(ax(2),'Location','best','Interpreter','none');
addPlaneSequenceShading(ax,records(1));
finishOverviewAxes(ax,globalXLim);

% Right: the known surface, EE trajectory, and only f-bar/f-hat normals.
trajAx=gobjects(2,1);
surfaceU=linspace(0,1,501).';
[surfaceXZ,~]=fiveSectionGeometry(surfaceU,cfg);
surfaceY=cfg.origin(2)+linspace(-0.20,0.20,31);
surfaceX=repmat(surfaceXZ(:,1),1,numel(surfaceY));
surfaceZ=repmat(surfaceXZ(:,2),1,numel(surfaceY));
surfaceYMesh=repmat(surfaceY,size(surfaceXZ,1),1);
arrowPathPeriod=0.08; arrowLength=0.08; % [m] path spacing and arrow length
normalColors=[0.18 0.62 0.32; 0.12 0.38 0.82];
normalLabels={'$m_2$: $\bar{f}_{\ell}$ + correction', ...
    '$m_3$: $\hat{f}_{c}$, no correction'};
for direction=1:2
    trajAx(direction)=axes(trajPanels(direction)); hold(trajAx(direction),'on');
    surf(trajAx(direction),surfaceX,surfaceYMesh,surfaceZ, ...
        'FaceColor',[0.45 0.86 0.82],'FaceAlpha',0.34, ...
        'EdgeColor',[0.60 0.82 0.86],'EdgeAlpha',0.10, ...
        'DisplayName','reference surface');
    for fileIndex=1:numel(records)
        r=records(fileIndex);
        loopMask=isfinite(r.t)&r.t>=r.surface_loop_time(1)& ...
            r.t<=r.surface_loop_time(2)&all(isfinite(r.ee_pos),2)& ...
            isfinite(r.surface_arc);
        loopIndices=find(loopMask);
        if isempty(loopIndices), continue; end
        [~,turnLocal]=max(r.surface_arc(loopIndices));
        turnIndex=loopIndices(turnLocal);
        if direction==1
            selected=loopMask&(1:numel(r.t)).'<=turnIndex;
        else
            selected=loopMask&(1:numel(r.t)).'>=turnIndex;
        end
        if ~isempty(globalXLim), selected=selected&timeMask(r.t,globalXLim); end
        plot3(trajAx(direction),r.ee_pos(selected,1),r.ee_pos(selected,2), ...
            r.ee_pos(selected,3),'Color',[0.42 0.42 0.42],'LineWidth',2.5, ...
            'DisplayName',legendLabel(datasetLabels{fileIndex},'EE trajectory'));
        normalData={r.n_velocity_on_fbar,r.n_velocity_off_fc}; % m2 and m3 only
        for method=1:2
            normalMethod=normalData{method};
            valid=selected&all(isfinite(normalMethod),2);
            arrows=distanceSpacedIndices(r.ee_pos,valid,arrowPathPeriod, ...
                (method-1)*0.5*arrowPathPeriod);
            quiver3(trajAx(direction),r.ee_pos(arrows,1),r.ee_pos(arrows,2), ...
                r.ee_pos(arrows,3),arrowLength*normalMethod(arrows,1), ...
                arrowLength*normalMethod(arrows,2),arrowLength*normalMethod(arrows,3),0, ...
                'Color',normalColors(method,:),'LineWidth',1.7,'MaxHeadSize',0.8, ...
                'DisplayName',legendLabel(datasetLabels{fileIndex},normalLabels{method}));
        end
    end
    grid(trajAx(direction),'on'); box(trajAx(direction),'on');
    axis(trajAx(direction),'equal'); axis(trajAx(direction),'vis3d');
    view(trajAx(direction),[1 -0.5 -0.5]);
    xlim(trajAx(direction),[min(surfaceXZ(:,1))-0.12 max(surfaceXZ(:,1))+0.12]);
    ylim(trajAx(direction),[min(surfaceY)-0.08 max(surfaceY)+0.08]);
    zlim(trajAx(direction),[min(surfaceXZ(:,2))-0.12 max(surfaceXZ(:,2))+0.12]);
    xlabel(trajAx(direction),'x [m]'); ylabel(trajAx(direction),'y [m]');
    zlabel(trajAx(direction),'z [m]');
end
title(trajAx(1),'Ascending Traversal'); title(trajAx(2),'Descending Traversal');
legend(trajAx(1),'Location','best','Interpreter','latex');
plotPlaneTwoErrorBars(records,barPanel);
end

function plotPlaneTwoErrorBars(records,parentPanel)
% Compare direction-error RMS on the first (no-wind) and second (wind)
% visits to plane 2.
values=nan(numel(records),2,3);
for fileIndex=1:numel(records)
    r=records(fileIndex); intervals=planeSequenceIntervals(r);
    planeTwo=find([intervals.plane]==2);
    if numel(planeTwo)<2, continue; end
    unitSet=cat(3,r.f_raw_unit,r.f_bar_unit,r.f_c_unit);
    for condition=1:2
        interval=intervals(planeTwo(condition));
        selected=r.t>=interval.start&r.t<=interval.stop;
        for method=1:3
            errorDeg=angleBetweenRowsDeg(unitSet(:,:,method),r.true_normal);
            values(fileIndex,condition,method)=sqrt(mean(errorDeg(selected).^2,'omitnan'));
        end
    end
end
summary=squeeze(mean(values,1,'omitnan'));
ax=axes(parentPanel); hold(ax,'on');
b=bar(ax,summary,'grouped');
barColors=[0.25 0.56 0.92; 0.34 0.72 0.45; 0.94 0.45 0.24];
for method=1:3, b(method).FaceColor=barColors(method,:); end
grid(ax,'on'); box(ax,'on');
xticks(ax,1:2); xticklabels(ax,{'No Wind','Wind'}); xtickangle(ax,0);
xlim(ax,[0.5 2.5]);
ylabel(ax,'Angular-error RMS [deg]'); title(ax,'Plane 2: Force-Direction Error');
legend(ax,{'Raw MOB','Thrust Corrected','Force Reconstructed'}, ...
    'Location','southoutside','Orientation','horizontal');
end

function addPlaneSequenceShading(ax,record)
intervals=planeSequenceIntervals(record);
if isempty(intervals), return; end
windPlaneTwoSeen=0;
for intervalIndex=1:numel(intervals)
    interval=intervals(intervalIndex);
    if interval.plane==2, windPlaneTwoSeen=windPlaneTwoSeen+1; end
    isWind=interval.plane==2&&windPlaneTwoSeen==2;
    if isWind, color=[0.96 0.68 0.48]; alpha=0.22;
    else, color=[0.68 0.76 0.88]; alpha=0.14; end
    for axisIndex=1:numel(ax)
        yLimits=ylim(ax(axisIndex)); holdWasOn=ishold(ax(axisIndex)); hold(ax(axisIndex),'on');
        p=patch(ax(axisIndex),[interval.start interval.stop interval.stop interval.start], ...
            [yLimits(1) yLimits(1) yLimits(2) yLimits(2)],color, ...
            'FaceAlpha',alpha,'EdgeColor','none','HandleVisibility','off');
        % MATLAB does not allow uistack to reorder children on yyaxis axes.
        % The translucent patch is still valid there; only reorder ordinary axes.
        if numel(ax(axisIndex).YAxis)==1
            uistack(p,'bottom');
        end
        if ~holdWasOn, hold(ax(axisIndex),'off'); end
    end
end
end

function intervals=planeSequenceIntervals(record)
% Extract the five planar visits 1-2-3-2-1 from the fitted closed sweep.
intervals=struct('plane',{},'start',{},'stop',{});
section=record.surface_section;
plane=nan(size(section));
plane(section==1)=1; plane(section==3)=2; plane(section==5)=3;
inside=isfinite(record.t)&record.t>=record.surface_loop_time(1)& ...
    record.t<=record.surface_loop_time(2)&isfinite(plane);
starts=find(inside&[true;~inside(1:end-1)|plane(1:end-1)~=plane(2:end)]);
stops=find(inside&[~inside(2:end)|plane(1:end-1)~=plane(2:end);true]);
for run=1:min(numel(starts),numel(stops))
    intervals(end+1)=struct('plane',plane(starts(run)), ... %#ok<AGROW>
        'start',record.t(starts(run)),'stop',record.t(stops(run)));
end
expected=[1 2 3 2 1]; selected=zeros(1,0); cursor=1;
for k=1:numel(intervals)
    if cursor<=numel(expected)&&intervals(k).plane==expected(cursor)
        selected(end+1)=k; cursor=cursor+1; %#ok<AGROW>
    end
end
if numel(selected)==numel(expected)
    intervals=intervals(selected);
    % Include the wind onset and decay around the return visit to plane 2.
    windPlaneTwo=find([intervals.plane]==2,1,'last');
    intervals(windPlaneTwo).start=max(record.surface_loop_time(1), ...
        intervals(windPlaneTwo).start-2.0);
    intervals(windPlaneTwo).stop=min(record.surface_loop_time(2), ...
        intervals(windPlaneTwo).stop+1.0);
end
end

function plotOfflineBoomOverview(records,datasetLabels,boomX,boomZ,globalXLim,cfg,figurePosition)
boomX=boomX(:); boomZ=boomZ(:);
if isempty(boomX)||isempty(boomZ)
    error('boom_offset_x and boom_offset_z must both be nonempty.');
end
% Cartesian product: evaluate every X candidate with every Z candidate.
[boomXGrid,boomZGrid]=ndgrid(boomX,boomZ);
boomX=boomXGrid(:); boomZ=boomZGrid(:);
pairCount=numel(boomX); pairColors=lines(pairCount);
axisLetters='xyz';
recordStyles={'-','--',':','-.'};
offline=cell(numel(records),pairCount);
for fileIndex=1:numel(records)
    for pairIndex=1:pairCount
        force=reconstructContactForce(records(fileIndex),boomX(pairIndex),boomZ(pairIndex));
        offline{fileIndex,pairIndex}.force=force;
        offline{fileIndex,pairIndex}.force_unit=normalizeRows(force,1e-12);
        offline{fileIndex,pairIndex}.normal=offlineNormalEstimator( ...
            records(fileIndex).t,records(fileIndex).velocity,force,cfg,true);
        offline{fileIndex,pairIndex}.normal_rmse=angularRmse( ...
            offline{fileIndex,pairIndex}.normal,records(fileIndex).true_normal, ...
            records(fileIndex).t,globalXLim);
        offline{fileIndex,pairIndex}.force_rmse=angularRmse( ...
            offline{fileIndex,pairIndex}.force_unit,records(fileIndex).true_normal, ...
            records(fileIndex).t,globalXLim);
    end
end
fprintf('\nOffline boom-offset RMSE metrics\n');
fprintf('%-20s %10s %10s %18s %18s\n','Dataset','boom X','boom Z', ...
    'Normal RMSE [deg]','Force RMSE [deg]');
for fileIndex=1:numel(records)
    for pairIndex=1:pairCount
        fprintf('%-20s %10.4f %10.4f %18.3f %18.3f\n',records(fileIndex).label, ...
            boomX(pairIndex),boomZ(pairIndex),offline{fileIndex,pairIndex}.normal_rmse, ...
            offline{fileIndex,pairIndex}.force_rmse);
    end
end
fig=figure('Name','Offline boom-offset overview','Color','w','Position',figurePosition);
panels(1)=uipanel(fig,'Units','normalized','Position',[0.015 0.015 0.477 0.970], ...
    'BackgroundColor','w','BorderType','line');
panels(2)=uipanel(fig,'Units','normalized','Position',[0.508 0.015 0.477 0.970], ...
    'BackgroundColor','w','BorderType','line');

% Left: velocity-corrected normal reconstructed for every boom pair.
layout=tiledlayout(panels(1),6,1,'TileSpacing','compact','Padding','compact');
ax=gobjects(6,1); ax(1)=nexttile(layout); hold(ax(1),'on');
for fileIndex=1:numel(records)
    plot(ax(1),records(fileIndex).t,pitchFromNormal(records(fileIndex).true_normal), ...
        'Color',[0.25 0.25 0.25],'LineWidth',3,'DisplayName', ...
        legendLabel(datasetLabels{fileIndex},'true pitch'));
    for pairIndex=1:pairCount
        plot(ax(1),records(fileIndex).t,pitchFromNormal(offline{fileIndex,pairIndex}.normal), ...
            'Color',pairColors(pairIndex,:),'LineStyle',recordStyles{1+mod(fileIndex-1,4)}, ...
            'LineWidth',1.8,'DisplayName',boomPairLabel(datasetLabels{fileIndex}, ...
            boomX(pairIndex),boomZ(pairIndex),offline{fileIndex,pairIndex}.normal_rmse));
    end
end
grid(ax(1),'on'); box(ax(1),'on'); ylabel(ax(1),'pitch [deg]'); ylim(ax(1),[-90 90]);
title(ax(1),'True pitch vs. offline estimated pitch');
legend(ax(1),'Location','eastoutside','Interpreter','none');
for component=1:3
    axisIndex=component+1; ax(axisIndex)=nexttile(layout); hold(ax(axisIndex),'on');
    for fileIndex=1:numel(records)
        plot(ax(axisIndex),records(fileIndex).t,records(fileIndex).true_normal(:,component), ...
            'Color',[0.76 0.76 0.76],'LineWidth',3,'HandleVisibility','off');
        for pairIndex=1:pairCount
            plot(ax(axisIndex),records(fileIndex).t,offline{fileIndex,pairIndex}.normal(:,component), ...
                'Color',pairColors(pairIndex,:),'LineStyle',recordStyles{1+mod(fileIndex-1,4)},'LineWidth',1.7);
        end
    end
    grid(ax(axisIndex),'on'); box(ax(axisIndex),'on'); ylim(ax(axisIndex),[-1.1 1.1]);
    ylabel(ax(axisIndex),sprintf('n_%s [-]',axisLetters(component)));
end
title(ax(2),'Offline normal (velocity correction ON)');
ax(5)=nexttile(layout); hold(ax(5),'on');
for fileIndex=1:numel(records)
    for pairIndex=1:pairCount
        errorDeg=angleBetweenRowsDeg(offline{fileIndex,pairIndex}.normal,records(fileIndex).true_normal);
        plot(ax(5),records(fileIndex).t,errorDeg,'Color',pairColors(pairIndex,:), ...
            'LineStyle',recordStyles{1+mod(fileIndex-1,4)},'LineWidth',1.7);
    end
end
grid(ax(5),'on'); box(ax(5),'on'); ylabel(ax(5),'angle [deg]'); ylim(ax(5),[0 90]); title(ax(5),'Error angle');
ax(6)=nexttile(layout); hold(ax(6),'on');
for fileIndex=1:numel(records)
    plot(ax(6),records(fileIndex).t,records(fileIndex).speed_filtered,'LineWidth',1.5);
end
grid(ax(6),'on'); box(ax(6),'on'); ylabel(ax(6),'||v_{EE}|| [m/s]'); ylim(ax(6),[-0.12 0.12]);
title(ax(6),'End-effector velocity norm'); addPlaneSequenceShading(ax,records(1));
finishOverviewAxes(ax,globalXLim);

% Right: reconstructed contact-force direction for every boom pair.
layout=tiledlayout(panels(2),6,1,'TileSpacing','compact','Padding','compact');
ax=gobjects(6,1); ax(1)=nexttile(layout); hold(ax(1),'on');
for fileIndex=1:numel(records)
    plot(ax(1),records(fileIndex).t,pitchFromNormal(records(fileIndex).true_normal), ...
        'Color',[0.25 0.25 0.25],'LineWidth',3,'DisplayName', ...
        legendLabel(datasetLabels{fileIndex},'true pitch'));
    for pairIndex=1:pairCount
        plot(ax(1),records(fileIndex).t,pitchFromNormal(offline{fileIndex,pairIndex}.force_unit), ...
            'Color',pairColors(pairIndex,:),'LineStyle',recordStyles{1+mod(fileIndex-1,4)}, ...
            'LineWidth',1.8,'DisplayName',boomPairLabel(datasetLabels{fileIndex}, ...
            boomX(pairIndex),boomZ(pairIndex),offline{fileIndex,pairIndex}.force_rmse));
    end
end
grid(ax(1),'on'); box(ax(1),'on'); ylabel(ax(1),'pitch [deg]'); ylim(ax(1),[-90 90]);
title(ax(1),'True pitch vs. reconstructed-force pitch');
legend(ax(1),'Location','eastoutside','Interpreter','none');
for component=1:3
    axisIndex=component+1; ax(axisIndex)=nexttile(layout); hold(ax(axisIndex),'on');
    for fileIndex=1:numel(records)
        plot(ax(axisIndex),records(fileIndex).t,records(fileIndex).true_normal(:,component), ...
            'Color',[0.76 0.76 0.76],'LineWidth',3,'HandleVisibility','off');
        for pairIndex=1:pairCount
            plot(ax(axisIndex),records(fileIndex).t,offline{fileIndex,pairIndex}.force_unit(:,component), ...
                'Color',pairColors(pairIndex,:),'LineStyle',recordStyles{1+mod(fileIndex-1,4)},'LineWidth',1.7);
        end
    end
    grid(ax(axisIndex),'on'); box(ax(axisIndex),'on'); ylim(ax(axisIndex),[-1.1 1.1]);
    ylabel(ax(axisIndex),sprintf('f_%s/||f||',axisLetters(component)));
end
title(ax(2),'Offline reconstructed force direction');
ax(5)=nexttile(layout); hold(ax(5),'on');
for fileIndex=1:numel(records)
    for pairIndex=1:pairCount
        errorDeg=angleBetweenRowsDeg(offline{fileIndex,pairIndex}.force_unit,records(fileIndex).true_normal);
        plot(ax(5),records(fileIndex).t,errorDeg,'Color',pairColors(pairIndex,:), ...
            'LineStyle',recordStyles{1+mod(fileIndex-1,4)},'LineWidth',1.7);
    end
end
grid(ax(5),'on'); box(ax(5),'on'); ylabel(ax(5),'angle [deg]'); ylim(ax(5),[0 90]); title(ax(5),'Error angle');
ax(6)=nexttile(layout); hold(ax(6),'on');
for fileIndex=1:numel(records)
    for pairIndex=1:pairCount
        plot(ax(6),records(fileIndex).t,vecnorm(offline{fileIndex,pairIndex}.force,2,2), ...
            'Color',pairColors(pairIndex,:),'LineStyle',recordStyles{1+mod(fileIndex-1,4)}, ...
            'LineWidth',1.5);
    end
end
grid(ax(6),'on'); box(ax(6),'on'); ylabel(ax(6),'||f_c|| [N]'); title(ax(6),'Reconstructed contact-force norm');
addPlaneSequenceShading(ax,records(1)); finishOverviewAxes(ax,globalXLim);
end

function force=reconstructContactForce(record,boomX,boomZ)
offsetBody=repmat([boomX 0 boomZ],numel(record.t),1);
offsetWorld=rotateBodyRows(offsetBody,record.attitude_rpy_deg);
inputTorqueWorld=rotateBodyRows(record.mob_input_torque_body,record.attitude_rpy_deg);
etaScale=record.thrust_effectiveness-1.0;
torqueBar=record.mob_torque_world-etaScale.*inputTorqueWorld;
r2=sum(offsetWorld.^2,2);
parallel=offsetWorld.*(sum(offsetWorld.*record.f_bar,2)./r2);
transverse=-cross(offsetWorld,torqueBar,2)./r2;
force=parallel+transverse;
invalid=~all(isfinite([offsetWorld record.f_bar torqueBar]),2)|r2<=1e-12;
force(invalid,:)=nan;
end

function world=rotateBodyRows(body,rpyDeg)
world=nan(size(body));
for sample=1:size(body,1)
    if ~all(isfinite([body(sample,:) rpyDeg(sample,:)])), continue; end
    roll=deg2rad(rpyDeg(sample,1)); pitch=deg2rad(rpyDeg(sample,2)); yaw=deg2rad(rpyDeg(sample,3));
    cr=cos(roll); sr=sin(roll); cp=cos(pitch); sp=sin(pitch); cy=cos(yaw); sy=sin(yaw);
    rotation=[cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr; ...
              sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr; ...
              -sp,cp*sr,cp*cr];
    world(sample,:)=(rotation*body(sample,:).').';
end
end

function rmseDeg=angularRmse(estimate,trueNormal,t,timeLimits)
errorDeg=angleBetweenRowsDeg(estimate,trueNormal);
selected=isfinite(errorDeg)&isfinite(t);
if ~isempty(timeLimits), selected=selected&t>=timeLimits(1)&t<=timeLimits(2); end
rmseDeg=sqrt(mean(errorDeg(selected).^2,'omitnan'));
end

function label=boomPairLabel(datasetLabel,boomX,boomZ,rmseDeg)
label=sprintf('(x,z)=(%.4g, %.4g) m | RMSE %.2f deg',boomX,boomZ,rmseDeg);
if ~isempty(datasetLabel), label=sprintf('%s | %s',datasetLabel,label); end
end

function plotOverviewPanel(records,datasetLabels,recordColors,methodNames, ...
    methodStyles,methodWidths,axisNames,globalXLim,figurePosition)
overviewFigure=figure('Name','First experiment overview','Color','w', ...
    'Position',figurePosition);
% Keep only the two analysis panels, side by side at full height.
panelPositions=[0.015 0.015 0.477 0.970; ... % normal estimation
                0.508 0.015 0.477 0.970];    % force direction
overviewPanels=gobjects(2,1);
for panelIndex=1:2
    overviewPanels(panelIndex)=uipanel(overviewFigure,'Units','normalized', ...
        'Position',panelPositions(panelIndex,:),'BackgroundColor','w', ...
        'BorderType','line','BorderWidth',1,'HighlightColor',[0.55 0.55 0.55]);
end

% Left: pitch, estimated normal, angular error, and EE velocity norm.
layout=tiledlayout(overviewPanels(1),6,1,'TileSpacing','compact','Padding','compact');
ax=gobjects(6,1);
normalYLim={[-1.1 1.1],[-1.1 1.1],[-1.1 1.1],[0 90]};
ax(1)=nexttile(layout); hold(ax(1),'on');
for fileIndex=1:numel(records)
    plot(ax(1),records(fileIndex).t,pitchFromNormal(records(fileIndex).true_normal), ...
        'Color',[0.25 0.25 0.25],'LineWidth',3.0,'DisplayName', ...
        legendLabel(datasetLabels{fileIndex},'true pitch'));
    normalSet=cat(3,records(fileIndex).n_velocity_on_fraw, ...
        records(fileIndex).n_velocity_on_fbar,records(fileIndex).n_velocity_off_fc, ...
        records(fileIndex).n_velocity_on_fc);
    for method=1:numel(methodNames)
        plot(ax(1),records(fileIndex).t,pitchFromNormal(normalSet(:,:,method)), ...
            'Color',curveColor(recordColors(fileIndex,:),method,numel(records)), ...
            'LineStyle',methodStyles{method},'LineWidth',methodWidths(method), ...
            'DisplayName',legendLabel(datasetLabels{fileIndex},methodNames{method}));
    end
end
grid(ax(1),'on'); box(ax(1),'on'); ylabel(ax(1),'pitch [deg]');
title(ax(1),'True pitch vs. estimated pitch');
ylim(ax(1),[-90 90]);
legend(ax(1),'Location','best','Interpreter','latex');
for component=1:3
    axisIndex=component+1;
    ax(axisIndex)=nexttile(layout); hold(ax(axisIndex),'on');
    for fileIndex=1:numel(records)
        plot(ax(axisIndex),records(fileIndex).t,records(fileIndex).true_normal(:,component), ...
            'Color',[0.76 0.76 0.76],'LineWidth',3.0,'DisplayName', ...
            legendLabel(datasetLabels{fileIndex},'true normal'));
        normalSet=cat(3,records(fileIndex).n_velocity_on_fraw, ...
            records(fileIndex).n_velocity_on_fbar,records(fileIndex).n_velocity_off_fc, ...
            records(fileIndex).n_velocity_on_fc);
        for method=1:numel(methodNames)
            plot(ax(axisIndex),records(fileIndex).t,normalSet(:,component,method), ...
                'Color',curveColor(recordColors(fileIndex,:),method,numel(records)), ...
                'LineStyle',methodStyles{method},'LineWidth',methodWidths(method), ...
                'DisplayName',legendLabel(datasetLabels{fileIndex},methodNames{method}));
        end
    end
    grid(ax(axisIndex),'on'); box(ax(axisIndex),'on');
    ylabel(ax(axisIndex),sprintf('n_%s [-]',axisNames{component}));
    applyConfiguredYLim(ax(axisIndex),normalYLim{component});
end
title(ax(2),'Normal estimation');
ax(5)=nexttile(layout); hold(ax(5),'on');
for fileIndex=1:numel(records)
    normalSet=cat(3,records(fileIndex).n_velocity_on_fraw, ...
        records(fileIndex).n_velocity_on_fbar,records(fileIndex).n_velocity_off_fc, ...
        records(fileIndex).n_velocity_on_fc);
    for method=1:numel(methodNames)
        errorDeg=angleBetweenRowsDeg(normalSet(:,:,method),records(fileIndex).true_normal);
        plot(ax(5),records(fileIndex).t,errorDeg,'Color', ...
            curveColor(recordColors(fileIndex,:),method,numel(records)), ...
            'LineStyle',methodStyles{method},'LineWidth',methodWidths(method));
    end
end
grid(ax(5),'on'); box(ax(5),'on'); ylabel(ax(5),'angle [deg]');
title(ax(5),'Error angle');
applyConfiguredYLim(ax(5),normalYLim{4});
ax(6)=nexttile(layout); hold(ax(6),'on');
for fileIndex=1:numel(records)
    plot(ax(6),records(fileIndex).t,records(fileIndex).speed_filtered, ...
        'Color',recordColors(fileIndex,:),'LineWidth',1.7,'DisplayName', ...
        legendLabel(datasetLabels{fileIndex},'EE velocity norm'));
end
grid(ax(6),'on'); box(ax(6),'on'); ylabel(ax(6),'||v_{EE}|| [m/s]');
title(ax(6),'End-effector velocity norm');
ylim(ax(6),[-0.12 0.12]);
addPlaneSequenceShading(ax,records(1)); finishOverviewAxes(ax,globalXLim);

forceNames={'$\hat{f}_{\ell}$','$\bar{f}_{\ell}$','$\hat{f}_{c}$'};
forceStyles={':','--','-'};
% Right: force-direction pitch, components, angular error, and battery voltage.
layout=tiledlayout(overviewPanels(2),6,1,'TileSpacing','compact','Padding','compact');
ax=gobjects(6,1);
ax(1)=nexttile(layout); hold(ax(1),'on');
for fileIndex=1:numel(records)
    plot(ax(1),records(fileIndex).t,pitchFromNormal(records(fileIndex).true_normal), ...
        'Color',[0.25 0.25 0.25],'LineWidth',3.0,'DisplayName', ...
        legendLabel(datasetLabels{fileIndex},'true pitch'));
    forceSet=cat(3,records(fileIndex).f_raw_unit,records(fileIndex).f_bar_unit, ...
        records(fileIndex).f_c_unit);
    for method=1:3
        plot(ax(1),records(fileIndex).t,pitchFromNormal(forceSet(:,:,method)), ...
            'Color',curveColor(recordColors(fileIndex,:),method,numel(records)), ...
            'LineStyle',forceStyles{method},'LineWidth',1.5,'DisplayName', ...
            legendLabel(datasetLabels{fileIndex},forceNames{method}));
    end
end
grid(ax(1),'on'); box(ax(1),'on'); ylabel(ax(1),'pitch [deg]');
title(ax(1),'True pitch vs. force-direction pitch');
ylim(ax(1),[-90 90]);
legend(ax(1),'Location','best','Interpreter','latex');
for component=1:3
    axisIndex=component+1;
    ax(axisIndex)=nexttile(layout); hold(ax(axisIndex),'on');
    for fileIndex=1:numel(records)
        plot(ax(axisIndex),records(fileIndex).t,records(fileIndex).true_normal(:,component), ...
            'Color',[0.76 0.76 0.76],'LineWidth',3.0,'DisplayName', ...
            legendLabel(datasetLabels{fileIndex},'true normal'));
        forceSet=cat(3,records(fileIndex).f_raw_unit,records(fileIndex).f_bar_unit, ...
            records(fileIndex).f_c_unit);
        for method=1:3
            plot(ax(axisIndex),records(fileIndex).t,forceSet(:,component,method), ...
                'Color',curveColor(recordColors(fileIndex,:),method,numel(records)), ...
                'LineStyle',forceStyles{method},'LineWidth',1.5,'DisplayName', ...
                legendLabel(datasetLabels{fileIndex},forceNames{method}));
        end
    end
    grid(ax(axisIndex),'on'); box(ax(axisIndex),'on');
    ylabel(ax(axisIndex),sprintf('%s [-]',axisNames{component})); ylim(ax(axisIndex),[-1.1 1.1]);
end
title(ax(2),'Force direction vs. true normal');
ax(5)=nexttile(layout); hold(ax(5),'on');
for fileIndex=1:numel(records)
    forceSet=cat(3,records(fileIndex).f_raw_unit,records(fileIndex).f_bar_unit, ...
        records(fileIndex).f_c_unit);
    for method=1:3
        errorDeg=angleBetweenRowsDeg(forceSet(:,:,method),records(fileIndex).true_normal);
        plot(ax(5),records(fileIndex).t,errorDeg,'Color', ...
            curveColor(recordColors(fileIndex,:),method,numel(records)), ...
            'LineStyle',forceStyles{method},'LineWidth',1.5);
    end
end
grid(ax(5),'on'); box(ax(5),'on'); ylabel(ax(5),'angle [deg]');
title(ax(5),'Error angle'); ylim(ax(5),[0 90]);
ax(6)=nexttile(layout); hold(ax(6),'on');
yyaxis(ax(6),'left');
for fileIndex=1:numel(records)
    plot(ax(6),records(fileIndex).t,records(fileIndex).battery_voltage, ...
        'Color',recordColors(fileIndex,:),'LineWidth',1.7,'DisplayName', ...
        legendLabel(datasetLabels{fileIndex},'battery voltage'));
end
ylabel(ax(6),'V_{bat} [V]');
yyaxis(ax(6),'right'); hold(ax(6),'on');
for fileIndex=1:numel(records)
    plot(ax(6),records(fileIndex).t,records(fileIndex).thrust_effectiveness, ...
        '--','Color',recordColors(fileIndex,:),'LineWidth',1.7,'DisplayName', ...
        legendLabel(datasetLabels{fileIndex},'thrust effectiveness'));
end
ylabel(ax(6),'$\hat{\eta}_T$ [-]','Interpreter','latex');
ylim(ax(6),[0.7 1.1]);
grid(ax(6),'on'); box(ax(6),'on');
title(ax(6),'Battery voltage and thrust effectiveness estimation');
legend(ax(6),'Location','best','Interpreter','latex');
addPlaneSequenceShading(ax,records(1));
finishOverviewAxes(ax,globalXLim);
end

function plotTimeColoredXZ(ax,x,z,t,timeWindow,colorMap)
% Draw a continuous trajectory whose edge color is interpolated from time.
if numel(t)<2, return; end
surface(ax,[x(:) x(:)],[z(:) z(:)],zeros(numel(t),2),[t(:) t(:)], ...
    'FaceColor','none','EdgeColor','interp','LineWidth',3.6, ...
    'HandleVisibility','off');
colormap(ax,colorMap); caxis(ax,timeWindow);
end

function plotEnsembleErrorStatistics(records,normalMethodNames,timeLimits, ...
    methodIndices,comparisonLabels)
% Time-resolved mean +/- SD and per-run RMSE comparison.
if isempty(timeLimits)
    allTimes=vertcat(records.t); allTimes=allTimes(isfinite(allTimes));
    timeLimits=[min(allTimes) max(allTimes)];
end
validateattributes(timeLimits,{'numeric'},{'vector','numel',2,'finite','increasing'}, ...
    mfilename,'ensemble_error_xlim');

samplePeriods=[];
for fileIndex=1:numel(records)
    dt=diff(records(fileIndex).t);
    samplePeriods=[samplePeriods; dt(isfinite(dt)&dt>0)]; %#ok<AGROW>
end
gridStep=median(samplePeriods);
if isempty(gridStep)||~isfinite(gridStep), gridStep=0.01; end
gridStep=max(gridStep,0.01);
timeGrid=(timeLimits(1):gridStep:timeLimits(2)).';
if timeGrid(end)<timeLimits(2), timeGrid(end+1,1)=timeLimits(2); end

normalErrors=nan(numel(timeGrid),numel(records),numel(normalMethodNames));
forceErrors=nan(numel(timeGrid),numel(records),4);
for fileIndex=1:numel(records)
    normalSet=cat(3,records(fileIndex).n_velocity_on_fraw, ...
        records(fileIndex).n_velocity_on_fbar,records(fileIndex).n_velocity_off_fc, ...
        records(fileIndex).n_velocity_on_fc);
    for method=1:size(normalSet,3)
        errorDeg=angleBetweenRowsDeg(normalSet(:,:,method),records(fileIndex).true_normal);
        normalErrors(:,fileIndex,method)=interpolateFiniteSeries( ...
            records(fileIndex).t,errorDeg,timeGrid);
    end
    % Velocity correction changes the normal estimator, not the force vector;
    % therefore the first two force-direction series intentionally coincide.
    forceSet=cat(3,records(fileIndex).f_raw_unit,records(fileIndex).f_bar_unit, ...
        records(fileIndex).f_c_unit,records(fileIndex).f_c_unit);
    for method=1:size(forceSet,3)
        errorDeg=angleBetweenRowsDeg(forceSet(:,:,method),records(fileIndex).true_normal);
        forceErrors(:,fileIndex,method)=interpolateFiniteSeries( ...
            records(fileIndex).t,errorDeg,timeGrid);
    end
end

validateattributes(methodIndices,{'numeric'}, ...
    {'vector','integer','positive','<=',size(normalErrors,3)});
if numel(methodIndices)~=numel(comparisonLabels)
    error('comparison_method_indices and comparison_method_labels must have equal lengths.');
end
normalErrors=normalErrors(:,:,methodIndices);
forceErrors=forceErrors(:,:,methodIndices);
allMethodColors=[0.47 0.67 0.19; 0.85 0.33 0.10; ...
    0.00 0.45 0.74; 0.72 0.52 0.82];
methodColors=allMethodColors(methodIndices,:);

normalRmseByRun=nan(numel(records),numel(methodIndices));
forceRmseByRun=nan(numel(records),numel(methodIndices));
for method=1:numel(methodIndices)
    for fileIndex=1:numel(records)
        values=normalErrors(:,fileIndex,method);
        normalRmseByRun(fileIndex,method)=sqrt(mean(values.^2,'omitnan'));
        values=forceErrors(:,fileIndex,method);
        forceRmseByRun(fileIndex,method)=sqrt(mean(values.^2,'omitnan'));
    end
end

figure('Name','Repeated-experiment estimation performance','Color','w', ...
    'Position',[110 80 1480 900]);
layout=tiledlayout(2,2,'TileSpacing','compact','Padding','compact');
ax=nexttile(layout,1);
forceDisplayMask=methodIndices~=4; % omit duplicate f_c without epsilon_v
plotErrorMeanAndSpread(ax,timeGrid,forceErrors(:,:,forceDisplayMask), ...
    comparisonLabels(forceDisplayMask),methodColors(forceDisplayMask,:));
title(ax,sprintf('Force-direction Error Time Series (n = %d)',numel(records)));
ylabel(ax,'Force-direction Error [deg]'); ylim(ax,[0 90]);
ax=nexttile(layout,2);
plotErrorMeanAndSpread(ax,timeGrid,normalErrors,comparisonLabels,methodColors);
title(ax,sprintf('Normal Estimation Error Time Series (n = %d)',numel(records)));
ylabel(ax,'Normal Estimation Error [deg]'); ylim(ax,[0 90]);
ax=nexttile(layout,3);
plotRmseComparison(ax,forceRmseByRun(:,forceDisplayMask), ...
    comparisonLabels(forceDisplayMask));
title(ax,'Quantitative Force-direction Performance'); ylim(ax,[0 55]);
ax=nexttile(layout,4);
plotRmseComparison(ax,normalRmseByRun,comparisonLabels);
title(ax,'Quantitative Normal-estimation Performance'); ylim(ax,[0 55]);
end

function valuesOnGrid=interpolateFiniteSeries(t,values,timeGrid)
valid=isfinite(t)&isfinite(values);
tValid=t(valid); valuesValid=values(valid);
[tValid,uniqueIndex]=unique(tValid,'stable'); valuesValid=valuesValid(uniqueIndex);
if numel(tValid)<2
    valuesOnGrid=nan(size(timeGrid));
else
    valuesOnGrid=interp1(tValid,valuesValid,timeGrid,'linear',nan);
end
end

function plotErrorMeanAndSpread(ax,timeGrid,errorCube,methodNames,methodColors)
hold(ax,'on');
for method=1:size(errorCube,3)
    acrossLogs=errorCube(:,:,method);
    meanError=mean(acrossLogs,2,'omitnan');
    varianceError=var(acrossLogs,0,2,'omitnan');
    sigma=sqrt(varianceError);
    valid=isfinite(meanError)&isfinite(sigma);
    lightColor=0.72*[1 1 1]+0.28*methodColors(method,:);
    fill(ax,[timeGrid(valid);flipud(timeGrid(valid))], ...
        [meanError(valid)-sigma(valid);flipud(meanError(valid)+sigma(valid))], ...
        lightColor,'EdgeColor','none','FaceAlpha',0.42,'HandleVisibility','off');
    plot(ax,timeGrid,meanError,'Color',methodColors(method,:), ...
        'LineWidth',2.2,'DisplayName',methodNames{method});
end
grid(ax,'on'); box(ax,'on'); xlim(ax,[timeGrid(1) timeGrid(end)]);
xlabel(ax,'Time [s]'); legend(ax,'Location','best','Interpreter','latex');
end

function plotRmseComparison(ax,rmseByRun,methodLabels)
methodCount=size(rmseByRun,2);
meanRmse=mean(rmseByRun,1,'omitnan');
sdRmse=std(rmseByRun,0,1,'omitnan');
hold(ax,'on');
errorbar(ax,1:methodCount,meanRmse,sdRmse,'ko','LineStyle','none', ...
    'MarkerFaceColor','k','MarkerSize',7,'LineWidth',1.8,'CapSize',14);
xticks(ax,1:methodCount); xticklabels(ax,methodLabels);
set(ax,'TickLabelInterpreter','latex');
xlabel(ax,'Method'); ylabel(ax,'RMSE [deg]');
grid(ax,'on'); box(ax,'on'); xlim(ax,[0.5 methodCount+0.5]);
end

function finishOverviewAxes(ax,globalXLim)
xlabel(ax(end),'Time [s]');
set(ax(1:end-1),'XTickLabel',[]);
linkaxes(ax,'x');
applyGlobalXLim(ax,globalXLim);
end

function applyGlobalXLim(axes_handles,limits)
if isempty(limits), return; end
validateattributes(limits,{'numeric'},{'vector','numel',2,'finite','increasing'}, ...
    mfilename,'global_xlim');
set(axes_handles,'XLim',limits);
end

function applyConfiguredYLim(axis_handle,limits)
if isempty(limits), return; end
validateattributes(limits,{'numeric'},{'vector','numel',2,'finite','increasing'}, ...
    mfilename,'section_ylim');
ylim(axis_handle,limits);
end

function pitchDeg=pitchFromNormal(normal)
% Ignore world yaw and recover the wall inclination from its X-Z normal.
% With this script's inward normal convention, [-cos(pitch),0,sin(pitch)],
% atan2(n_z,-n_x) returns the configured -23/0/21 deg plane pitch.
pitchDeg=atan2d(normal(:,3),-normal(:,1));
pitchDeg(~all(isfinite(normal(:,[1 3])),2))=nan;
end

function angle_deg = angleBetweenRowsDeg(a,b)
% Included angle acos((a dot b)/(|a||b|)), reported in degrees.
a_norm = vecnorm(a,2,2);
b_norm = vecnorm(b,2,2);
cosine = sum(a.*b,2)./(a_norm.*b_norm);
valid = all(isfinite(a),2)&all(isfinite(b),2)&a_norm>1e-12&b_norm>1e-12;
cosine = min(1,max(-1,cosine));
angle_deg = nan(size(cosine));
angle_deg(valid) = acosd(cosine(valid));
end

function label = extractWindLabel(file_label)
token = regexp(file_label,'(?i)wind(?:X|90|45|0)','match','once');
if isempty(token)
    label = file_label;
else
    suffix = extractAfter(string(token),4);
    label = char("wind"+suffix);
end
end

function label = legendLabel(dataset_label,curve_label)
if isempty(dataset_label)
    label = curve_label;
else
    label = sprintf('%s | %s',dataset_label,curve_label);
end
end

function selected = timeMask(t,time_window)
selected = isfinite(t)&t>=time_window(1)&t<=time_window(2);
end

function indices=distanceSpacedIndices(position,valid,period,offset)
% Select samples on an absolute, evenly spaced cumulative-path grid.
candidates=find(valid(:)&all(isfinite(position),2));
indices=zeros(0,1);
if numel(candidates)<2||~isfinite(period)||period<=0, return; end
path=[0;cumsum(vecnorm(diff(position(candidates,:),1,1),2,2))];
firstTarget=ceil((path(1)-offset)/period)*period+offset;
lastTarget=floor((path(end)-offset)/period)*period+offset;
targets=(firstTarget:period:lastTarget).';
for targetIndex=1:numel(targets)
    [~,nearest]=min(abs(path-targets(targetIndex)));
    indices(end+1,1)=candidates(nearest); %#ok<AGROW>
end
indices=unique(indices,'stable');
end

function indices = timeSpacedIndices(t,valid,period)
candidates = find(valid(:)&isfinite(t(:)));
indices = zeros(0,1);
next_time = -inf;
for candidate_number = 1:numel(candidates)
    candidate = candidates(candidate_number);
    if t(candidate) >= next_time
        indices(end+1,1) = candidate; %#ok<AGROW>
        next_time = t(candidate)+period;
    end
end
end

function folder=activeScriptDirectory()
folder='';
stack=dbstack('-completenames');
for k=1:numel(stack)
    if endsWith(string(stack(k).file),'data_1st_exp_overlay.m')
        folder=fileparts(stack(k).file); break;
    end
end
try
    activeFile=matlab.desktop.editor.getActiveFilename;
    if isempty(folder)&&~isempty(activeFile)&&endsWith(string(activeFile),'.m','IgnoreCase',true)
        folder=fileparts(activeFile);
    end
catch
end
if isempty(folder), folder=fileparts(mfilename('fullpath')); end
if isempty(folder), folder=pwd; end
end
