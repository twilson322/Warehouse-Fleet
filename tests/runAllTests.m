function results = runAllTests()
%RUNALLTESTS Runs every tests/test*.m function, prints a summary and saves it
%   to results/tests_robot.txt, where tools/export_web_data.py reads the test count and run time.
testFolder = fileparts(mfilename('fullpath'));
repositoryRoot = fileparts(testFolder);
addpath(repositoryRoot);
addpath(testFolder);
files = dir(fullfile(testFolder, 'test*.m'));
results = struct('name', {}, 'passed', {}, 'seconds', {}, 'message', {});
lines = {};
for fileIndex = 1:numel(files)
    [~, name] = fileparts(files(fileIndex).name);
    started = tic;
    try
        feval(name);
        passed = true;
        message = '';
    catch caught
        passed = false;
        message = caught.message;
    end
    results(end + 1) = struct('name', name, 'passed', passed, 'seconds', toc(started), ... %#ok<AGROW>
        'message', message);
    lines{end + 1} = sprintf('%-48s %s  (%.1f s) %s', name, ternary(passed, 'PASS', 'FAIL'), ... %#ok<AGROW>
        results(end).seconds, message);
    fprintf('%s\n', lines{end});
end
lines{end + 1} = sprintf('%d of %d tests passed', sum([results.passed]), numel(results));
fprintf('%s\n', lines{end});

summary = fopen(fullfile(repositoryRoot, 'results', 'tests_robot.txt'), 'w');
fprintf(summary, '%s\n', lines{:});
fclose(summary);
end

function value = ternary(condition, whenTrue, whenFalse)
if condition
    value = whenTrue;
else
    value = whenFalse;
end
end
