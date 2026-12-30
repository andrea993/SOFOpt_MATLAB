function transformed_system = SOFOpt_ss2ss(system_model, transformation)
%SOFOPT_SS2SS State-coordinate transformation for MATLAB and GNU Octave.
%
%   transformed_system = SOFOpt_ss2ss(sys,T) uses MATLAB's ss2ss when it is
%   available. Otherwise it applies x_new = T*x directly to the state-space
%   matrices, which provides the same operation in GNU Octave.

SOFOpt_require_control();

if exist('ss2ss', 'file') ~= 0 || exist('ss2ss', 'builtin') ~= 0
    transformed_system = ss2ss(system_model, transformation);
    return;
end

[A, B, C, D, sample_time] = ssdata(system_model);
if size(transformation, 1) ~= size(A, 1) || size(transformation, 2) ~= size(A, 1)
    error('SOFOpt:InvalidStateTransformation', ...
        'The state transformation must be square and match the number of states.');
end
if rcond(transformation) <= eps(class(transformation))
    error('SOFOpt:SingularStateTransformation', ...
        'The state transformation must be nonsingular.');
end

transformed_A = transformation * A / transformation;
transformed_B = transformation * B;
transformed_C = C / transformation;

if isempty(sample_time) || sample_time == 0
    transformed_system = ss(transformed_A, transformed_B, transformed_C, D);
else
    transformed_system = ss(transformed_A, transformed_B, transformed_C, D, sample_time);
end
end
