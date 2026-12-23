function limit = slipLimit(p)
%SLIPLIMIT Acceleration (m/s^2) at which the front axle starts to slide. Accelerating shifts weight to the rear
%   axle, but both axles push equally hard, so the lightened front one lets go first.
g = 9.81;
mu = p.robot.peakFriction;
limit = mu * g / (1 + 2 * mu * p.robot.centerHeight_m / p.robot.wheelbase_m);
end
