function parameters = defaultParameters()
%DEFAULTPARAMETERS Every tunable value of the single robot, in SI units unless the name says
%   otherwise. The fleet's are in engine/include/fleet/parameters.hpp.
parameters.robot.mass_kg = 150;
parameters.robot.binMass_kg = 30;
parameters.robot.centerHeight_m = 0.6;
parameters.robot.wheelbase_m = 0.35;
parameters.robot.wheelRadius_m = 0.05;
parameters.robot.wheelInertia_kgm2 = 0.02;
parameters.robot.rollingResistance = 0.01;
parameters.robot.peakFriction = 0.4;
parameters.robot.peakSlip = 0.05;
% Slip is taken relative to at least this speed, so that it stays defined at rest.
parameters.robot.slipReferenceSpeed_mps = 0.5;

% Two motors, one per axle, share the drive torque equally.
parameters.motor.torquePerAmp_Nm = 0.12;
parameters.motor.resistance_ohm = 0.15;
parameters.motor.gearRatio = 5;
parameters.motor.currentLimit_A = 40;
parameters.motor.currentLag_s = 0.004;
parameters.battery.fullVoltage_V = 52;
parameters.battery.emptyVoltage_V = 42;
parameters.battery.resistance_ohm = 0.05;
parameters.battery.standby_W = 60;

parameters.drive.speed_mps = 3.0;
parameters.drive.acceleration_mps2 = 1.4;
parameters.drive.positionGain_1ps = 12;
parameters.drive.speedGain_1ps = 40;
parameters.drive.settleBand_m = 0.0005;

parameters.grid.pitch_m = 0.5;

parameters.sim.step_s = 2e-4;
parameters.study.payloads_kg = [0, 15, 30];
parameters.study.charges = [0.3, 0.9];
parameters.study.accelerations_mps2 = 0.8:0.2:3.6;
end
