mex -setup c

this_dir = fileparts(mfilename('fullpath'));

fprintf("Repo dir: %s\n", repo_dir);

if isunix
    exec_path = fullfile(this_dir, "SOFOpt", "out", "build", "SOFOpt-Linux", "bin", "solver_exec");
    setenv("OUTPUTFEEDBACK_SOLVER_EXEC", exec_path);
    mex("-ISOFOpt/src", "-LSOFOpt/out/build/SOFOpt-Linux/lib", "-lOutputFeedbackLib", fullfile(this_dir, "SOFOpt_Lib.c"))
    mex(fullfile(this_dir, "SOFOpt_exec.c"))
elseif ispc
    exec_path = fullfile(this_dir, "SOFOpt", "out", "build", "SOFOpt-MSVC", "bin", "solver_exec.exe");
    setenv("OUTPUTFEEDBACK_SOLVER_EXEC", exec_path)
    mex("-ISOFOpt/src", "-LSOFOpt/out/build/SOFOpt-MSVC/lib", "-lOutputFeedbackLib", fullfile(this_dir, "SOFOpt_Lib.c"))
    mex(fullfile(this_dir, "SOFOpt_exec.c"))
else
    disp("OS not supported")
    return
end

fprintf("Exec dir: %s\n", exec_path);