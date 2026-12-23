function testCellTiming()
% The times at which a robot starts and stops covering each cell match its position from integrating
% its own acceleration.
parameters = fleet.defaultParameters();
cells = 14;
profile = fleet.robot.moveProfile(cells, parameters);
time = (0:1e-4:profile.duration).';
acceleration = parameters.drive.acceleration_mps2 * ...
    ((time < profile.ramp) - (time > profile.duration - profile.ramp));
distance = cumtrapz(time, cumtrapz(time, acceleration)) / parameters.grid.pitch_m;
for cell = 1:cells - 1
    enter = time(find(distance > cell - 1, 1));
    leave = time(find(distance >= cell + 1, 1));
    if isempty(leave)
        leave = profile.duration;
    end
    assert(abs(enter - profile.enter(cell + 1)) < 0.01 && ...
        abs(leave - profile.leave(cell + 1)) < 0.01, 'cell %d timing differs', cell);
end
assert(abs(distance(end) - cells) < 1e-3, 'the move ends after %.4f cells', distance(end));
end
