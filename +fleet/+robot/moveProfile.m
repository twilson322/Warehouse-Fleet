function profile = moveProfile(cells, parameters)
%MOVEPROFILE The reduced robot model: a straight move of the given number of cells at constant
%   acceleration, constant speed and constant braking. profile.enter and profile.leave say when the
%   robot starts and stops covering each cell from the first to the last, in seconds after it sets
%   off.
acceleration = parameters.drive.acceleration_mps2;
speed = parameters.drive.speed_mps;
distance = cells * parameters.grid.pitch_m;
ramp = min(speed / acceleration, sqrt(distance / acceleration));
cruise = max(0, (distance - acceleration * ramp^2) / speed);
profile.duration = 2 * ramp + cruise;
profile.ramp = ramp;
profile.distance = distance;
profile.enter = zeros(1, cells + 1);
profile.leave = profile.duration * ones(1, cells + 1);
for cell = 0:cells
    if cell > 0
        profile.enter(cell + 1) = timeAt((cell - 1) * parameters.grid.pitch_m, profile, ...
            acceleration, speed);
    end
    if cell < cells
        profile.leave(cell + 1) = timeAt((cell + 1) * parameters.grid.pitch_m, profile, ...
            acceleration, speed);
    end
end
end

function elapsed = timeAt(distance, profile, acceleration, cruiseSpeed)
rampDistance = acceleration * profile.ramp^2 / 2;
if distance <= rampDistance
    elapsed = sqrt(2 * distance / acceleration);
elseif distance <= profile.distance - rampDistance
    elapsed = profile.ramp + (distance - rampDistance) / cruiseSpeed;
else
    elapsed = profile.duration - sqrt(max(0, 2 * (profile.distance - distance) / acceleration));
end
end
