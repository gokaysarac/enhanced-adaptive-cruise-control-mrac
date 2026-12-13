%% Run the ACC models
% Usage: open MATLAB in the repository root or in scripts/ and run  run_acc
% Change the list below to run only some of the models.

here = fileparts(mfilename('fullpath'));
addpath(here);
addpath(fullfile(here, '..', 'models'));

vehicle_parameters;

models = {'pid_baseline', 'mrac_output_feedback', 'mrac_projection_operator'};
for k = 1:numel(models)
    fprintf('\n=== %s ===\n', models{k});
    open_system(models{k});
    sim(models{k});
end
