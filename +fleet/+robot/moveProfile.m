function m = moveProfile(cells, p)
%MOVEPROFILE The reduced robot model: a straight move of the given number of cells at constant acceleration,
%   constant speed and constant braking. m.enter and m.leave say when the robot starts and stops covering each
%   cell from the first to the last, in seconds after it sets off.
a = p.drive.acceleration_mps2;
v = p.drive.speed_mps;
distance = cells * p.grid.pitch_m;
ramp = min(v / a, sqrt(distance / a));
cruise = max(0, (distance - a * ramp^2) / v);
m.duration = 2 * ramp + cruise;
m.ramp = ramp;
m.distance = distance;
m.enter = zeros(1, cells + 1);
m.leave = m.duration * ones(1, cells + 1);
for k = 0:cells
    if k > 0
        m.enter(k + 1) = timeAt((k - 1) * p.grid.pitch_m, m, a, v);
    end
    if k < cells
        m.leave(k + 1) = timeAt((k + 1) * p.grid.pitch_m, m, a, v);
    end
end
end

function t = timeAt(s, m, a, v)
rampDistance = a * m.ramp^2 / 2;
if s <= rampDistance
    t = sqrt(2 * s / a);
elseif s <= m.distance - rampDistance
    t = m.ramp + (s - rampDistance) / v;
else
    t = m.duration - sqrt(max(0, 2 * (m.distance - s) / a));
end
end
