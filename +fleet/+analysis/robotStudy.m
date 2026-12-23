function r = robotStudy(p)
%ROBOTSTUDY Move times and energy of the detailed robot against the reduced model the fleet uses, and what
%   happens to a ten-cell move as the commanded acceleration passes the wheels' limit.
cells = [1, 2, 3, 5, 8, 12, 19];
r.cells = cells;
r.reduced_s = zeros(size(cells));
r.detailed_s = zeros(numel(cells), numel(p.study.payloads_kg), numel(p.study.charges));
r.energy_J = zeros(size(r.detailed_s));
for i = 1:numel(cells)
    move = fleet.robot.moveProfile(cells(i), p);
    r.reduced_s(i) = move.duration;
    for j = 1:numel(p.study.payloads_kg)
        for k = 1:numel(p.study.charges)
            out = fleet.robot.driveMove(move.distance, p.study.payloads_kg(j), p.study.charges(k), p.drive.acceleration_mps2, p);
            r.detailed_s(i, j, k) = out.duration_s;
            r.energy_J(i, j, k) = out.energy_J;
        end
    end
end
r.largestError = max(abs(r.detailed_s(:) ./ reshape(repmat(r.reduced_s(:), 1, numel(r.detailed_s) / numel(cells)), [], 1) - 1));
r.slowestLate = max(r.detailed_s(:) - reshape(repmat(r.reduced_s(:), 1, numel(r.detailed_s) / numel(cells)), [], 1));

r.accelerations = p.study.accelerations_mps2;
count = numel(r.accelerations);
r.moveTime_s = zeros(1, count);
r.plannedTime_s = zeros(1, count);
r.peakSlip = zeros(1, count);
r.overshoot_m = zeros(1, count);
for k = 1:count
    out = fleet.robot.driveMove(10 * p.grid.pitch_m, 0, 0.9, r.accelerations(k), p);
    r.moveTime_s(k) = out.duration_s;
    r.plannedTime_s(k) = out.plannedDuration_s;
    r.peakSlip(k) = out.peakSlip;
end
r.gripped = r.peakSlip < 2 * p.robot.peakSlip;
r.fastestGripped = max(r.accelerations(r.gripped));
r.slipLimit = fleet.robot.slipLimit(p);
r.noTransferLimit = 9.81 * p.robot.peakFriction;
end
