% OSRR headless Octave driver reproducing dslam/matlab/decentr_sim.m
% (minus the NetVLAD feature extraction, whose output netvlad_feats.bin is
% provided by the authors' intermediate files).
%
% (No exit() at the end: it aborts Octave 4.2 when called from a script.)
% Configuration through environment variables (set by docker/run_demo.sh):
%   DSLAM_DATASET_PATH  e.g. /data/kitti     (contains <seq>/dslam/, <seq>/times.txt, poses/<seq>.txt)
%   DSLAM_SEQUENCE_ID   e.g. 00
%   DSLAM_DATA_TYPE     kitti | stata
%   DSLAM_NUM_ROBOTS    e.g. 10
%   DSLAM_DVPR_TRAIN    folder with robotcar NetVLAD .bin features (DVPR clustering)
%   DM_BIN              runDistributedMapper executable
%   DSLAM_MATLAB        upstream dslam/matlab folder
%   DSLAM_OUT           output folder (plots, summary)
%   DSLAM_MAX_STEPS     optional, truncate the frame stream (0 = all)
%   DSLAM_MIN_DIST_GV   optional, tau_mdg in m (default 10 as in decentr_sim.m)

1;
pkg load statistics
pkg load optim
warning('off', 'all');
graphics_toolkit('gnuplot');
set(0, 'defaultfigurevisible', 'off');
more off;

here = fileparts(mfilename('fullpath'));
% Path order: compat shims and ported files shadow the upstream files.
addpath(getenv('DSLAM_MATLAB'));
addpath(fullfile(here, 'overrides'));
addpath(fullfile(here, 'compat'));

dataset_path = getenv('DSLAM_DATASET_PATH');
sequence_id = getenv('DSLAM_SEQUENCE_ID');
data_type = getenv('DSLAM_DATA_TYPE');
num_robots = str2double(getenv('DSLAM_NUM_ROBOTS'));
dvpr_train_path = getenv('DSLAM_DVPR_TRAIN');
distributed_mapper_location = getenv('DM_BIN');
out_dir = getenv('DSLAM_OUT');
global OSRR_MAX_STEPS
OSRR_MAX_STEPS = str2double(getenv('DSLAM_MAX_STEPS'));
if isnan(OSRR_MAX_STEPS), OSRR_MAX_STEPS = 0; end

printf('[dslam] Octave %s, dataset %s/%s (%s), %d robots\n', OCTAVE_VERSION, ...
    dataset_path, sequence_id, data_type, num_robots);
t_all = tic;

%% Preparation (cached in files), as in decentr_sim.m
parseAllData(dataset_path, sequence_id, data_type);
overlap = 3;
if (strcmp(data_type, 'stata'))
    overlap = 10;
end
root = [dataset_path '/' sequence_id '/'];
dpath = [root 'dslam/'];
if ~exist([dpath 'full_data_' num2str(num_robots) '_robots.mat'], 'file')
    splitAndSave(dataset_path, sequence_id, num_robots, overlap);
end
if ~exist([dpath 'decentr_stream_' num2str(num_robots) '_robots.mat'], 'file')
    generateDecentrFrameStream(dataset_path, sequence_id, num_robots);
end
printf('[dslam] preprocessing done after %.0f s\n', toc(t_all));

%% Parameters (verbatim from decentr_sim.m)
params.num_robots = num_robots;
params.netvlad_dim = 128;
params.clusters_per_robot = 1;
params.use_dvpr = 1;
params.min_dist_geover = 10;
% OSRR: optional override (paper Table I uses 0 m, decentr_sim.m 10 m, Fig. 1 60 m)
if ~isempty(getenv('DSLAM_MIN_DIST_GV'))
    params.min_dist_geover = str2double(getenv('DSLAM_MIN_DIST_GV'));
end
params.robust_relpose_min_group_size = 2;
if (strcmp(data_type, 'kitti'))
    params.robust_relpose_consistency_range = 20;
    params.robust_relpose_position_tolerance = 4;
else
    assert(strcmp(data_type, 'stata'));
    params.robust_relpose_consistency_range = 10;
    params.robust_relpose_position_tolerance = 2;
end
params.opt_max_iters = 20;
params.use_tardioli = 1;
params.run_i = 1;

%% Load stream and run (verification_request_server runs in out_dir)
load([dpath 'decentr_stream_' num2str(num_robots) '_robots.mat']);
load([dpath 'full_data_' num2str(num_robots) '_robots.mat']);
cd(out_dir);
if ~exist('dgs_data', 'dir'), mkdir('dgs_data'); end
t_sim = tic;
runSimulationAndSave(robot_vo_data, decentr_stream, ...
    dvpr_train_path, distributed_mapper_location, dpath, params, data_type);
sim_wall = toc(t_sim);
printf('[dslam] simulation wall time %.0f s\n', sim_wall);

%% Load results (same file name logic as decentr_sim.m)
run_file = [dpath 'run_data_' num2str(cell2mat(struct2cell(params))') '.mat'];
if (strcmp(data_type, 'stata'))
    run_file = regexprep(run_file, '\s+', ' ');
end
load(run_file);
if OSRR_MAX_STEPS > 0
    decentr_stream = decentr_stream(1:min(OSRR_MAX_STEPS, numel(decentr_stream)));
end
vo_end_time = decentr_stream{end}.time;

%% Plots (paper Fig. data-time, data-robots, accuracy, map)
mkdir('plots');
figure(1, 'visible', 'off'); plotDecentrState(decentr_state);
title([upper(data_type) ' ' sequence_id]); xlabel('x [m]'); ylabel('z [m]'); grid on;
print('-dpng', '-r120', 'plots/map.png');
figure(2, 'visible', 'off'); plotDataOverTime(data_increments, data_increment_times, vo_end_time);
print('-dpng', '-r120', 'plots/data-time.png');
figure(3, 'visible', 'off'); plotDataPerRobotPair(data_increments);
print('-dpng', '-r120', 'plots/data-robots.png');
figure(4, 'visible', 'off'); plotAccuracy(accuracy_measurements, num_robots, vo_end_time, 0);
print('-dpng', '-r120', 'plots/accuracy.png');

%% Numeric summary
layer = @(k) sum(cellfun(@(x) sum(sum(x(:, :, k))), data_increments));
bytes_opt = layer(1); bytes_dvpr = layer(2); bytes_gv = layer(3);
n_matches = 0;
for i = 1:num_robots
    n_matches = n_matches + nnz(cellfun(@(x) ~isempty(x), decentr_state{i}.place_matches));
end
final = accuracy_measurements{end};
fid = fopen('summary.txt', 'w');
for f = [1 fid]
    fprintf(f, '[dslam] frames in stream: %d, VO end time %.1f s\n', numel(decentr_stream), vo_end_time);
    fprintf(f, '[dslam] data transmitted: DOpt %.3f MB, DVPR %.3f MB, RelPose %.3f MB, total %.3f MB\n', ...
        bytes_opt / 1e6, bytes_dvpr / 1e6, bytes_gv / 1e6, (bytes_opt + bytes_dvpr + bytes_gv) / 1e6);
    fprintf(f, '[dslam] accepted place matches (both directions): %d, DGS runs: %d\n', n_matches, numel(dgs_stats));
    fprintf(f, '[dslam] matched groups at end: %d\n', numel(final.matched_groups));
    for g = 1:numel(final.optimized_groups)
        og = final.optimized_groups(g);
        fprintf(f, '[dslam] optimized group %d: robots [%s], %d frames, ATE %.2f m\n', g, ...
            num2str(og.members), og.num_frames, og.ATE);
    end
    fprintf(f, '[dslam] total wall time %.0f s (simulation %.0f s)\n', toc(t_all), sim_wall);
end
fclose(fid);
save('-binary', 'results.mat', 'data_increments', 'data_increment_times', ...
    'accuracy_measurements', 'dgs_stats', 'vo_end_time', 'bytes_opt', 'bytes_dvpr', 'bytes_gv');
biggest = max(arrayfun(@(g) numel(g.members), final.optimized_groups));
ok = (bytes_dvpr > 0) && (bytes_gv > 0) && (bytes_opt > 0) && n_matches > 0 && biggest > 1;
if ok
    printf('[dslam] OK\n');
else
    printf('[dslam] incomplete: no inter-robot optimisation happened\n');
end
