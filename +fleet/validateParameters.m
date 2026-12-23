function validateParameters(parameters)
%VALIDATEPARAMETERS Rejects values that would make the model meaningless, naming the parameter.
check(parameters.robot.mass_kg > 0 && parameters.robot.wheelbase_m > 0 && ...
    parameters.robot.centerHeight_m > 0, ...
    'robot.mass_kg, robot.wheelbase_m and robot.centerHeight_m must be positive');
check(parameters.drive.acceleration_mps2 < fleet.robot.slipLimit(parameters), ...
    'drive.acceleration_mps2 is above the acceleration at which the lighter axle slips');
end

function check(condition, message)
if ~condition
    error('fleet:invalidParameter', '%s', message);
end
end
