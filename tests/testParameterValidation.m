function testParameterValidation()
% An acceleration the wheels cannot hold is rejected with a message that names the parameter.
parameters = fleet.defaultParameters();
parameters.drive.acceleration_mps2 = 2;
try
    fleet.validateParameters(parameters);
    error('test:noError', 'validation accepted an acceleration above the slip limit');
catch caught
    assert(strcmp(caught.identifier, 'fleet:invalidParameter'), 'wrong error: %s', caught.message);
    assert(~isempty(strfind(caught.message, 'drive.acceleration_mps2')), ... %#ok<STREMP>
        'message does not name the parameter');
end
end
