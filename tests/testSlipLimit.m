function testSlipLimit()
% The detailed robot keeps its grip 8% below the calculated slip acceleration, less rolling
% resistance, and loses it 6% above. The margin below is the controller's overshoot as the motors
% take up the load.
parameters = fleet.defaultParameters();
limit = fleet.robot.slipLimit(parameters) - 9.81 * parameters.robot.rollingResistance;
below = fleet.robot.driveMove(5, 0, 0.9, 0.92 * limit, parameters);
above = fleet.robot.driveMove(5, 0, 0.9, 1.06 * limit, parameters);
assert(below.peakSlip < parameters.robot.peakSlip, 'slip reached %.3f below the limit', ...
    below.peakSlip);
assert(above.peakSlip > 5 * parameters.robot.peakSlip, 'slip only reached %.3f above the limit', ...
    above.peakSlip);
end
