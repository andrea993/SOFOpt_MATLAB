function setup_OutputFeedback()
%SETUP_OUTPUTFEEDBACK Configure the portable OutputFeedback package.

this_dir = fileparts(mfilename('fullpath'));
package_dir = fileparts(this_dir);
bin_dir = fullfile(package_dir, "bin");
solver_exec = fullfile(bin_dir, "solver_exec.exe");

if ~isfolder(bin_dir)
    error("OutputFeedback:setup", "OutputFeedback bin directory not found: %s", bin_dir);
end
if ~isfile(solver_exec)
    error("OutputFeedback:setup", "OutputFeedback solver executable not found: %s", solver_exec);
end

addpath(this_dir);
setenv("OUTPUTFEEDBACK_SOLVER_EXEC", solver_exec);

current_path = getenv("PATH");
if isempty(current_path)
    setenv("PATH", bin_dir);
elseif ~contains(string(current_path), string(bin_dir))
    setenv("PATH", bin_dir + pathsep + string(current_path));
end

fprintf("OutputFeedback MATLAB path: %s\n", this_dir);
fprintf("OutputFeedback solver: %s\n", solver_exec);
end
