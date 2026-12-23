function limit = slipLimit(parameters)
%SLIPLIMIT Acceleration (m/s^2) at which the front axle starts to slide. Accelerating shifts weight
%   to the rear axle, but both axles push equally hard, so the lightened front one lets go first.
gravity = 9.81;
peakFriction = parameters.robot.peakFriction;
limit = peakFriction * gravity / ...
    (1 + 2 * peakFriction * parameters.robot.centerHeight_m / parameters.robot.wheelbase_m);
end
