function testCellTiming()
% The times at which a robot starts and stops covering each cell match its position from integrating its own
% acceleration.
p = fleet.defaultParameters();
cells = 14;
m = fleet.robot.moveProfile(cells, p);
t = (0:1e-4:m.duration).';
a = p.drive.acceleration_mps2 * ((t < m.ramp) - (t > m.duration - m.ramp));
s = cumtrapz(t, cumtrapz(t, a)) / p.grid.pitch_m;
for k = 1:cells - 1
    enter = t(find(s > k - 1, 1));
    leave = t(find(s >= k + 1, 1));
    if isempty(leave)
        leave = m.duration;
    end
    assert(abs(enter - m.enter(k + 1)) < 0.01 && abs(leave - m.leave(k + 1)) < 0.01, 'cell %d timing differs', k);
end
assert(abs(s(end) - cells) < 1e-3, 'the move ends after %.4f cells', s(end));
end
