function runRobotStudy()
%RUNROBOTSTUDY Study the detailed robot with the default parameters and save the result to
%results/robot.mat.
root = fileparts(fileparts(mfilename('fullpath')));
addpath(root);
parameters = fleet.defaultParameters();
fleet.validateParameters(parameters);
result = fleet.analysis.robotStudy(parameters);
results = fullfile(root, 'results');
if ~exist(results, 'dir')
    mkdir(results);
end
saved = struct('result', {result}, 'p', parameters);
save('-v7', fullfile(results, 'robot.mat'), '-struct', 'saved');
end
