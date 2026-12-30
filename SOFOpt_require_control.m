function is_octave = SOFOpt_require_control()
%SOFOPT_REQUIRE_CONTROL Load/check the control package used by the examples.
%
%   is_octave = SOFOpt_require_control() loads the GNU Octave control package
%   when needed. In MATLAB it verifies that the Control System Toolbox
%   functions required by the examples are available.

is_octave = exist('OCTAVE_VERSION', 'builtin') ~= 0;

if is_octave && exist('ss', 'file') == 0
    try
        pkg('load', 'control');
    catch package_error
        error('SOFOpt:MissingControlPackage', ...
            ['GNU Octave requires the control package. Install it with ' ...
             '"pkg install -forge control" and retry. Original error: %s'], ...
            package_error.message);
    end
end

required_functions = {'ss', 'lqr', 'lsim', 'ctrb', 'obsv'};
for function_index = 1:numel(required_functions)
    function_name = required_functions{function_index};
    if exist(function_name, 'file') == 0 && exist(function_name, 'builtin') == 0
        if is_octave
            error('SOFOpt:MissingControlPackage', ...
                'Function %s is unavailable. Install and load the GNU Octave control package.', ...
                function_name);
        else
            error('SOFOpt:MissingControlToolbox', ...
                'Function %s is unavailable. The MATLAB Control System Toolbox is required.', ...
                function_name);
        end
    end
end
end
