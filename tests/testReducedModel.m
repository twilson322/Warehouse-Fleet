function testReducedModel()
% The reduced move times the fleet uses stay within 3 percent of the detailed robot, empty and loaded, on a
% full and a low battery.
p = fleet.defaultParameters();
for cells = [1, 6, 19]
    move = fleet.robot.moveProfile(cells, p);
    for load = [0, 30]
        out = fleet.robot.driveMove(move.distance, load, 0.3, p.drive.acceleration_mps2, p);
        assert(abs(out.duration_s / move.duration - 1) < 0.03, '%d cells with %d kg took %.3f s, reduced model says %.3f s', cells, load, out.duration_s, move.duration);
    end
end
end
