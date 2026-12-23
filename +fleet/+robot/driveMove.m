function out = driveMove(distance_m, payload_kg, charge, acceleration_mps2, p, record)
%DRIVEMOVE Detailed simulation of one straight move: battery sag, motor current and voltage limits, wheel slip
%   and weight transfer, under a controller that tracks the planned motion. Traction follows a curve that
%   peaks at peakSlip and falls beyond it. Ends when the robot stays inside settleBand_m of its target.
if nargin < 6
    record = false;
end
r = p.robot;
g = 9.81;
mass = r.mass_kg + payload_kg;
h = p.sim.step_s;
v = p.drive.speed_mps;
a = acceleration_mps2;
ramp = min(v / a, sqrt(distance_m / a));
cruise = max(0, (distance_m - a * ramp^2) / v);
plannedTime = 2 * ramp + cruise;
steps = ceil((plannedTime + 2) / h);
source = p.battery.emptyVoltage_V + charge * (p.battery.fullVoltage_V - p.battery.emptyVoltage_V);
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
    t = (k - 1) * h;
    if t < ramp
        want = [a * t^2 / 2, a * t, a];
    elseif t < ramp + cruise
        want = [a * ramp^2 / 2 + v * (t - ramp), a * ramp, 0];
    elseif t < plannedTime
        left = plannedTime - t;
        want = [distance_m - a * left^2 / 2, a * left, -a];
    else
        want = [distance_m, 0, 0];
    end
    demand = want(3) + p.drive.speedGain_1ps * (want(2) + p.drive.positionGain_1ps * (want(1) - position) - speed);
    torque = (mass * demand + r.rollingResistance * mass * g * tanh(speed / 0.02)) * r.wheelRadius_m / 2 / p.motor.gearRatio;
    wanted = min(max(torque / p.motor.torquePerAmp_Nm, -p.motor.currentLimit_A), p.motor.currentLimit_A);
    supply = source - p.battery.resistance_ohm * sum(abs(current));
    motorSpeed = wheel / r.wheelRadius_m * p.motor.gearRatio;
    high = (supply - p.motor.torquePerAmp_Nm * motorSpeed) / p.motor.resistance_ohm;
    low = (-supply - p.motor.torquePerAmp_Nm * motorSpeed) / p.motor.resistance_ohm;
    allowed = min(max(wanted, low), high);
    out.voltageLimited = out.voltageLimited || any(allowed ~= wanted);
    current = current + h / p.motor.currentLag_s * (allowed - current);
    shift = force * r.centerHeight_m / r.wheelbase_m;
    normal = max(0, mass * g / 2 + [-shift, shift]);
    slip = (wheel - speed) ./ max(max(abs(wheel), abs(speed)), r.slipReferenceSpeed_mps);
    x = slip / r.peakSlip;
    traction = r.peakFriction * normal .* (2 * x ./ (1 + x.^2));
    axleTorque = current * p.motor.torquePerAmp_Nm * p.motor.gearRatio;
    wheel = wheel + h * (axleTorque - traction * r.wheelRadius_m) / r.wheelInertia_kgm2 * r.wheelRadius_m;
    resistance = r.rollingResistance * mass * g * tanh(speed / 0.02);
    force = sum(traction);
    speed = speed + h * (force - resistance) / mass;
    position = position + h * speed;
    energy = energy + h * (source * sum(max(0, current .* sign(motorSpeed + eps))) + p.battery.standby_W);
    out.peakSlip = max(out.peakSlip, max(abs(slip)));
    if abs(position - distance_m) > p.drive.settleBand_m
        arrived = nan;
    elseif isnan(arrived)
        arrived = t + h;
        out.energy_J = energy;
    end
    if record
        out.time_s(k) = t;
        out.speed_mps(k) = speed;
        out.wheelSpeed_mps(k, :) = wheel;
    end
end
out.duration_s = arrived;
out.plannedDuration_s = plannedTime;
out.overshoot_m = max(0, position - distance_m);
end
