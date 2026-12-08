%% Save report figures (PNG) and error tables (CSV) from saved runs
clc, clear all, close all;
setup_project2();
data_dir = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
fig_root = fullfile(data_dir, 'figures');

%% Runs: {robot log, label, simulation file}
runs = {
    'problem_1_robot_20261206_211024.mat', 'Task 1 computed torque',       'problem_1_sim.mat'
    'problem_2_robot_20261206_211419.mat', 'Task 2 robust rho 5 eps 0.05',  'problem_2_sim.mat'
    'problem_2_robot_20261206_211654.mat', 'Task 2 robust rho 5 eps 0.001', 'problem_2_sim.mat'
};

%% Simulation figures
sims = {'problem_1_sim.mat', 'Task 1 simulation'; 'problem_2_sim.mat', 'Task 2 simulation'};
for i = 1:size(sims, 1)
    S = load(fullfile(data_dir, sims{i, 1}));
    plot_results(S.t, S.q, S.q_dot, S.q_des, S.tau_k, sims{i, 2});
    save_open_figures(fullfile(fig_root, erase(sims{i, 1}, '.mat')));
end

%% Robot figures and error table
rows = {};
for i = 1:size(runs, 1)
    log_file = fullfile(data_dir, runs{i, 1});
    plot_robot_run(log_file, fullfile(data_dir, runs{i, 3}));
    save_open_figures(fullfile(fig_root, erase(runs{i, 1}, '.mat')));

    L = load(log_file);
    e = L.q_des - L.q_real;
    rows(end+1, :) = {runs{i, 2}, runs{i, 1}, L.q_real(:, 1)', e(:, end)', ...
                      sqrt(mean(e.^2, 2))', mean(L.dt(L.dt > 0))}; %#ok<SAGROW>
end

%% Table
T = table();
T.label = rows(:, 1);
T.file  = rows(:, 2);
for j = 1:4
    T.(sprintf('q0_%d', j))      = cellfun(@(v) v(j), rows(:, 3));
    T.(sprintf('final_e_%d', j)) = cellfun(@(v) v(j), rows(:, 4));
    T.(sprintf('rmse_%d', j))    = cellfun(@(v) v(j), rows(:, 5));
end
T.mean_dt = cell2mat(rows(:, 6));
writetable(T, fullfile(data_dir, 'results_table.csv'));
disp(T(:, [{'label'}, compose('final_e_%d', 1:4), compose('rmse_%d', 1:4), {'mean_dt'}]));
fprintf('Saved figures in %s\nSaved table in %s\n', fig_root, fullfile(data_dir, 'results_table.csv'));

%% Bonus 1: simulation, robot runs and table
bonus_runs = {
    'bonus_1_robot_20261207_160711.mat', 'Bonus 1 Kp [45 25 50 100] (16:07)'
    'bonus_1_robot_20261207_162352.mat', 'Bonus 1 Kp [45 25 50 100] (16:23)'
};
bonus_sim = fullfile(data_dir, 'bonus_1_sim.mat');
plot_bonus1_sim(bonus_sim);
save_open_figures(fullfile(fig_root, 'bonus_1_sim'));

Sb = load(bonus_sim);
pe = vecnorm(Sb.e(1:3, :));
brows = {'Bonus 1 simulation', 'bonus_1_sim.mat', 1000*sqrt(mean(pe(Sb.t >= 5).^2)), Sb.e(:, end)', max(abs(Sb.e(4, :)))};
for i = 1:size(bonus_runs, 1)
    log_file = fullfile(data_dir, bonus_runs{i, 1});
    plot_bonus1_run(log_file, bonus_sim);
    save_open_figures(fullfile(fig_root, erase(bonus_runs{i, 1}, '.mat')));

    L = load(log_file);
    tb = L.time - L.time(1);
    e = L.xd - L.x;
    pe = vecnorm(e(1:3, :));
    brows(end+1, :) = {bonus_runs{i, 2}, bonus_runs{i, 1}, 1000*sqrt(mean(pe(tb >= 5).^2)), ...
                       e(:, end)', max(abs(e(4, :)))}; %#ok<SAGROW>
end
B = table();
B.label = brows(:, 1);
B.file  = brows(:, 2);
B.pos_rmse_rev2_mm = cell2mat(brows(:, 3));
names = {'px', 'py', 'pz', 'phi'};
for j = 1:4
    B.(['final_e_' names{j}]) = cellfun(@(v) v(j), brows(:, 4));
end
B.max_abs_e_phi = cell2mat(brows(:, 5));
writetable(B, fullfile(data_dir, 'bonus_1_results_table.csv'));
disp(B(:, {'label', 'pos_rmse_rev2_mm', 'max_abs_e_phi'}));
fprintf('Saved Bonus 1 table in %s\n', fullfile(data_dir, 'bonus_1_results_table.csv'));

%% Save open figures as PNG, then close them
function save_open_figures(folder)
if ~isfolder(folder), mkdir(folder); end
figs = findall(0, 'Type', 'figure');
for f = figs'
    name = get(f, 'Name');
    name = regexprep(name, '^.* - ', '');
    name = regexprep(lower(name), '[^a-z0-9]+', '_');
    exportgraphics(f, fullfile(folder, [name '.png']), 'Resolution', 200);
end
close all;
end
