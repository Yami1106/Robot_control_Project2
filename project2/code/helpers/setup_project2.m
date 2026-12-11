function [p, pf] = setup_project2()
% Add repo folders to the path and load the identified model (p, pf).

root = fullfile(fileparts(mfilename('fullpath')), '..', '..', '..');
addpath(fullfile(root, 'generated_dynamics'));
addpath(root);

R = load(fullfile(root, 'Identification', 'identification_result.mat'));
p = [R.p(1:6); R.x_opt_vec(1:16); R.id_info.g];
pf = R.x_opt_vec(17:20);
end
