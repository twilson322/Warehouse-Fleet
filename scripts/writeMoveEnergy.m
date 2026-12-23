function writeMoveEnergy()
%WRITEMOVEENERGY Duration and battery energy of straight moves from the detailed robot model,
%   written as a C++ header for the fleet engine. The durations are there for the engine's tests.
%   Standby power is taken out, because the fleet engine counts it for every second.
root = fileparts(fileparts(mfilename('fullpath')));
addpath(root);
parameters = fleet.defaultParameters();
cells = [1:12, 14:3:38, 42, 48, 54, 59];
charge = 0.6;
energy = zeros(numel(cells), 2);
for cellIndex = 1:numel(cells)
    distance = cells(cellIndex) * parameters.grid.pitch_m;
    for loaded = 0:1
        move = fleet.robot.driveMove(distance, loaded * parameters.robot.binMass_kg, charge, ...
            parameters.drive.acceleration_mps2, parameters);
        energy(cellIndex, loaded + 1) = move.energy_J - ...
            parameters.battery.standby_W * move.duration_s;
    end
end
all = 1:59;
file = fopen(fullfile(root, 'engine', 'data', 'move_energy.hpp'), 'w');
fprintf(file, ...
    ['#pragma once\n// Written by scripts/writeMoveEnergy.m from the detailed robot model. ' ...
    ['For straight moves\n// of 1, 2, 3, ... cells: joules drawn from the battery, first ' ...
    ['without a bin and then with one, and the duration\n// of the reduced model in seconds ' ...
    ['for the tests.\nnamespace fleet {\nconstexpr int kLongestTabulatedMove = ' ...
    '%d;\nconstexpr double kMoveEnergy[2][%d] = {\n']]]], numel(all), numel(all));
for loaded = 1:2
    values = interp1(cells, energy(:, loaded), all);
    fprintf(file, '    {%s},\n', ...
        strjoin(arrayfun(@(value) sprintf('%.1f', value), values, 'UniformOutput', false), ', '));
end
durations = arrayfun(@(cells) getfield(fleet.robot.moveProfile(cells, parameters), 'duration'), ... %#ok<GFLD>
    all);
fprintf(file, '};\nconstexpr double kMoveSeconds[%d] = {%s};\n}  // namespace fleet\n', ...
    numel(all), strjoin(arrayfun(@(value) sprintf('%.9f', value), durations, 'UniformOutput', ...
    false), ', '));
fclose(file);
end
