function runRobotStudy()
%RUNROBOTSTUDY Study the detailed robot with the default parameters and save the result to results/robot.mat.
root = fileparts(fileparts(mfilename('fullpath')));
addpath(root);
p = fleet.defaultParameters();
fleet.validateParameters(p);
result = fleet.analysis.robotStudy(p);
results = fullfile(root, 'results');
if ~exist(results, 'dir')
    mkdir(results);
end
save('-v7', fullfile(results, 'robot.mat'), 'result', 'p');
end
