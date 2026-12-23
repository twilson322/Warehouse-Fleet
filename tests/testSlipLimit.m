function testSlipLimit()
% The detailed robot keeps its grip 8% below the calculated slip acceleration, less rolling resistance, and
% loses it 6% above. The margin below is the controller's overshoot as the motors take up the load.
p = fleet.defaultParameters();
limit = fleet.robot.slipLimit(p) - 9.81 * p.robot.rollingResistance;
below = fleet.robot.driveMove(5, 0, 0.9, 0.92 * limit, p);
above = fleet.robot.driveMove(5, 0, 0.9, 1.06 * limit, p);
assert(below.peakSlip < p.robot.peakSlip, 'slip reached %.3f below the limit', below.peakSlip);
assert(above.peakSlip > 5 * p.robot.peakSlip, 'slip only reached %.3f above the limit', above.peakSlip);
end
