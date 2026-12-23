function out = driveMove(distance_m, payload_kg, charge, acceleration_mps2, parameters, record)
%DRIVEMOVE Detailed simulation of one straight move: battery sag, motor current and voltage limits,
%   wheel slip and weight transfer, under a controller that tracks the planned motion. Traction
%   follows a curve that peaks at peakSlip and falls beyond it. Ends when the robot stays inside
%   settleBand_m of its target.
if nargin < 6
    record = false;
end
robot = parameters.robot;
gravity = 9.81;
mass = robot.mass_kg + payload_kg;
step = parameters.sim.step_s;
speedParameters = parameters.drive.speed_mps;
acceleration = acceleration_mps2;
ramp = min(speedParameters / acceleration, sqrt(distance_m / acceleration));
cruise = max(0, (distance_m - acceleration * ramp^2) / speedParameters);
plannedTime = 2 * ramp + cruise;
steps = ceil((plannedTime + 2) / step);
source = parameters.battery.emptyVoltage_V + charge * ...
    (parameters.battery.fullVoltage_V - parameters.battery.emptyVoltage_V);
position = 0;
speed = 0;
wheel = [0, 0];
current = [0, 0];
force = 0;
energy = 0;
out.peakSlip = 0;
out.voltageLimited = false;
out.energy_J = nan;
arrived = nan;
if record
    out.time_s = zeros(steps, 1);
    out.speed_mps = zeros(steps, 1);
    out.wheelSpeed_mps = zeros(steps, 2);
end
for k = 1:steps
    time = (k - 1) * step;
    if time < ramp
        want = [acceleration * time^2 / 2, acceleration * time, acceleration];
    elseif time < ramp + cruise
        want = [acceleration * ramp^2 / 2 + speedParameters * (time - ramp), ...
            acceleration * ramp, 0];
    elseif time < plannedTime
        left = plannedTime - time;
        want = [distance_m - acceleration * left^2 / 2, acceleration * left, -acceleration];
    else
        want = [distance_m, 0, 0];
    end
    demand = want(3) + parameters.drive.speedGain_1ps * ...
        (want(2) + parameters.drive.positionGain_1ps * (want(1) - position) - speed);
    torque = (mass * demand + robot.rollingResistance * mass * gravity * tanh(speed / 0.02)) * ...
        robot.wheelRadius_m / 2 / parameters.motor.gearRatio;
    wanted = min(max(torque / parameters.motor.torquePerAmp_Nm, ...
        -parameters.motor.currentLimit_A), parameters.motor.currentLimit_A);
    supply = source - parameters.battery.resistance_ohm * sum(abs(current));
    motorSpeed = wheel / robot.wheelRadius_m * parameters.motor.gearRatio;
    high = (supply - parameters.motor.torquePerAmp_Nm * motorSpeed) / ...
        parameters.motor.resistance_ohm;
    low = (-supply - parameters.motor.torquePerAmp_Nm * motorSpeed) / ...
        parameters.motor.resistance_ohm;
    allowed = min(max(wanted, low), high);
    out.voltageLimited = out.voltageLimited || any(allowed ~= wanted);
    current = current + step / parameters.motor.currentLag_s * (allowed - current);
    shift = force * robot.centerHeight_m / robot.wheelbase_m;
    normal = max(0, mass * gravity / 2 + [-shift, shift]);
    slip = (wheel - speed) ./ max(max(abs(wheel), abs(speed)), robot.slipReferenceSpeed_mps);
    relativeSlip = slip / robot.peakSlip;
    traction = robot.peakFriction * normal .* (2 * relativeSlip ./ (1 + relativeSlip.^2));
    axleTorque = current * parameters.motor.torquePerAmp_Nm * parameters.motor.gearRatio;
    wheel = wheel + step * (axleTorque - traction * robot.wheelRadius_m) / ...
        robot.wheelInertia_kgm2 * robot.wheelRadius_m;
    resistance = robot.rollingResistance * mass * gravity * tanh(speed / 0.02);
    force = sum(traction);
    speed = speed + step * (force - resistance) / mass;
    position = position + step * speed;
    energy = energy + ...
        step * (source * sum(max(0, current .* sign(motorSpeed + eps))) + ...
        parameters.battery.standby_W);
    out.peakSlip = max(out.peakSlip, max(abs(slip)));
    if abs(position - distance_m) > parameters.drive.settleBand_m
        arrived = nan;
    elseif isnan(arrived)
        arrived = time + step;
        out.energy_J = energy;
    end
    if record
        out.time_s(k) = time;
        out.speed_mps(k) = speed;
        out.wheelSpeed_mps(k, :) = wheel;
    end
end
out.duration_s = arrived;
out.plannedDuration_s = plannedTime;
out.overshoot_m = max(0, position - distance_m);
end
