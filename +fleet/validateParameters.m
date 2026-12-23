function validateParameters(p)
%VALIDATEPARAMETERS Rejects values that would make the model meaningless, naming the parameter.
check(p.robot.mass_kg > 0 && p.robot.wheelbase_m > 0 && p.robot.centerHeight_m > 0, 'robot.mass_kg, robot.wheelbase_m and robot.centerHeight_m must be positive');
check(p.drive.acceleration_mps2 < fleet.robot.slipLimit(p), 'drive.acceleration_mps2 is above the acceleration at which the lighter axle slips');
end

function check(condition, message)
if ~condition
    error('fleet:invalidParameter', '%s', message);
end
end
