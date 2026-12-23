function p = defaultParameters()
%DEFAULTPARAMETERS Every tunable value of the single robot, in SI units unless the name says otherwise. The fleet's
%   are in engine/include/fleet/parameters.hpp.
p.robot.mass_kg = 150;
p.robot.binMass_kg = 30;
p.robot.centerHeight_m = 0.6;
p.robot.wheelbase_m = 0.35;
p.robot.wheelRadius_m = 0.05;
p.robot.wheelInertia_kgm2 = 0.02;
p.robot.rollingResistance = 0.01;
p.robot.peakFriction = 0.4;
p.robot.peakSlip = 0.05;
% Slip is taken relative to at least this speed, so that it stays defined at rest.
p.robot.slipReferenceSpeed_mps = 0.5;

% Two motors, one per axle, share the drive torque equally.
p.motor.torquePerAmp_Nm = 0.12;
p.motor.resistance_ohm = 0.15;
p.motor.gearRatio = 5;
p.motor.currentLimit_A = 40;
p.motor.currentLag_s = 0.004;
p.battery.fullVoltage_V = 52;
p.battery.emptyVoltage_V = 42;
p.battery.resistance_ohm = 0.05;
p.battery.standby_W = 60;

p.drive.speed_mps = 3.0;
p.drive.acceleration_mps2 = 1.4;
p.drive.positionGain_1ps = 12;
p.drive.speedGain_1ps = 40;
p.drive.settleBand_m = 0.0005;

p.grid.pitch_m = 0.5;

p.sim.step_s = 2e-4;
p.study.payloads_kg = [0, 15, 30];
p.study.charges = [0.3, 0.9];
p.study.accelerations_mps2 = 0.8:0.2:3.6;
end
