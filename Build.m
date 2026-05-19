mex -setup c

this_dir = fileparts(mfilename('fullpath'));

if isunix
    build_dir = fullfile(this_dir, "SOFOpt", "out", "build", "SOFOpt-Linux");
    lib_dir = fullfile(build_dir, "lib");
    exec_path = fullfile(build_dir, "bin", "solver_exec");
    setenv("OUTPUTFEEDBACK_SOLVER_EXEC", exec_path);
    mex("-I" + fullfile(this_dir, "SOFOpt", "src"), ...
        "-L" + lib_dir, ...
        "-lSOFOpt_Lib", ...
        "LDFLAGS=$LDFLAGS -Wl,-rpath," + lib_dir, ...
        fullfile(this_dir, "SOFOpt_Lib.c"))
    mex(fullfile(this_dir, "SOFOpt_exec.c"))
elseif ispc
    build_dir = fullfile(this_dir, "SOFOpt", "out", "build", "SOFOpt-MSVC");
    lib_dir = fullfile(build_dir, "lib");
    exec_path = fullfile(build_dir, "bin", "solver_exec.exe");
    setenv("OUTPUTFEEDBACK_SOLVER_EXEC", exec_path)
    mex("-I" + fullfile(this_dir, "SOFOpt", "src"), ...
        "-L" + lib_dir, ...
        "-lSOFOpt_Lib", ...
        fullfile(this_dir, "SOFOpt_Lib.c"))
    mex(fullfile(this_dir, "SOFOpt_exec.c"))
else
    disp("OS not supported")
    return
end

fprintf("Exec dir: %s\n", exec_path);
