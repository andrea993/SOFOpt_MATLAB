function SOFOpt_Build()
%SOFOPT_BUILD Build the MATLAB/Octave MEX gateways for SOFOpt.

this_dir = fileparts(mfilename('fullpath'));
source_dir = fullfile(this_dir, 'SOFOpt', 'src');
is_octave = exist('OCTAVE_VERSION', 'builtin') ~= 0;

if ispc
    build_dir = fullfile(this_dir, 'SOFOpt', 'out', 'build', 'SOFOpt-MSVC');
    exec_path = fullfile(build_dir, 'bin', 'solver_exec.exe');
else
    build_dir = fullfile(this_dir, 'SOFOpt', 'out', 'build', 'SOFOpt-Linux');
    exec_path = fullfile(build_dir, 'bin', 'solver_exec');
end

lib_dir = fullfile(build_dir, 'lib');
bin_dir = fullfile(build_dir, 'bin');
lib_source = fullfile(this_dir, 'SOFOpt_Lib.c');
exec_source = fullfile(this_dir, 'SOFOpt_exec.c');
lib_output = fullfile(this_dir, 'SOFOpt_mex');
exec_output = fullfile(this_dir, 'SOFOpt_exec');

if exist(exec_path, 'file') == 0
    error('SOFOpt:MissingCoreBuild', ...
        'The SOFOpt core is not built. Expected solver executable: %s', exec_path);
end

setenv('OUTPUTFEEDBACK_SOLVER_EXEC', exec_path);

if is_octave
    if ispc
        current_path = getenv('PATH');
        if isempty(strfind([pathsep current_path pathsep], [pathsep bin_dir pathsep]))
            setenv('PATH', [bin_dir pathsep current_path]);
        end
        link_options = {};
    else
        link_options = {['-Wl,-rpath,' lib_dir]};
    end

    mkoctfile('--mex', ['-I' source_dir], ['-L' lib_dir], ...
        '-lSOFOpt_Lib', link_options{:}, '-o', lib_output, lib_source);
    mkoctfile('--mex', '-o', exec_output, exec_source);
else
    mex('-setup', 'c');

    if ispc
        sofopt_lib = fullfile(lib_dir, 'SOFOpt_Lib.lib');
        mex(['-I' source_dir], sofopt_lib, '-output', lib_output, lib_source);
    else
        mex(['-I' source_dir], ['-L' lib_dir], '-lSOFOpt_Lib', ...
            ['LDFLAGS=$LDFLAGS -Wl,-rpath,' lib_dir], ...
            '-output', lib_output, lib_source);
    end

    mex('-output', exec_output, exec_source);
end

rehash;
fprintf('Built SOFOpt gateways for %s.\n', runtimeName(is_octave));
fprintf('Solver executable: %s\n', exec_path);
end

function name = runtimeName(is_octave)
if is_octave
    name = 'GNU Octave';
else
    name = 'MATLAB';
end
end
