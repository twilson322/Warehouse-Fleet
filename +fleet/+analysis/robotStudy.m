function result = robotStudy(parameters)
%ROBOTSTUDY Move times and energy of the detailed robot against the reduced model the fleet uses,
%   and what happens to a ten-cell move as the commanded acceleration passes the wheels' limit.
cells = [1, 2, 3, 5, 8, 12, 19];
result.cells = cells;
result.reduced_s = zeros(size(cells));
result.detailed_s = zeros(numel(cells), numel(parameters.study.payloads_kg), ...
    numel(parameters.study.charges));
result.energy_J = zeros(size(result.detailed_s));
for cellIndex = 1:numel(cells)
    move = fleet.robot.moveProfile(cells(cellIndex), parameters);
    result.reduced_s(cellIndex) = move.duration;
    for payloadIndex = 1:numel(parameters.study.payloads_kg)
        for moveIndex = 1:numel(parameters.study.charges)
            out = fleet.robot.driveMove(move.distance, ...
                parameters.study.payloads_kg(payloadIndex), parameters.study.charges(moveIndex), ...
                parameters.drive.acceleration_mps2, parameters);
            result.detailed_s(cellIndex, payloadIndex, moveIndex) = out.duration_s;
            result.energy_J(cellIndex, payloadIndex, moveIndex) = out.energy_J;
        end
    end
end
result.largestError = ...
    max(abs(result.detailed_s(:) ./ ...
    reshape(repmat(result.reduced_s(:), 1, numel(result.detailed_s) / numel(cells)), [], 1) - 1));
result.slowestLate = max(result.detailed_s(:) - ...
    reshape(repmat(result.reduced_s(:), 1, numel(result.detailed_s) / numel(cells)), [], 1));

result.accelerations = parameters.study.accelerations_mps2;
count = numel(result.accelerations);
result.moveTime_s = zeros(1, count);
result.plannedTime_s = zeros(1, count);
result.peakSlip = zeros(1, count);
result.overshoot_m = zeros(1, count);
for moveIndex = 1:count
    out = fleet.robot.driveMove(10 * parameters.grid.pitch_m, 0, 0.9, ...
        result.accelerations(moveIndex), parameters);
    result.moveTime_s(moveIndex) = out.duration_s;
    result.plannedTime_s(moveIndex) = out.plannedDuration_s;
    result.peakSlip(moveIndex) = out.peakSlip;
end
result.gripped = result.peakSlip < 2 * parameters.robot.peakSlip;
result.fastestGripped = max(result.accelerations(result.gripped));
result.slipLimit = fleet.robot.slipLimit(parameters);
result.noTransferLimit = 9.81 * parameters.robot.peakFriction;
end
