function optim_out = SOFOpt(A, B, C, Q, R, X0, structure_or_opt, opt)
%SOF optim performs static output feedback optimization for continuous time
%systems.
%

if nargin < 6
    error("SOFOptim(): At least six arguments are required");
end

if nargin == 6
    structure = ones(size(B, 2), size(C, 1), 'logical');
    opt = SOFOptimoptions;
elseif nargin == 7
    if isstruct(structure_or_opt)
        opt = structure_or_opt;
        structure = ones(size(B, 2), size(C, 1), 'logical');
    else
        structure = structure_or_opt;
        opt = SOFOptimoptions;
    end
else
    structure = structure_or_opt;
end

this_dir = fileparts(mfilename('fullpath'));

if ispc
    exec_path = fullfile(this_dir, "SOFOpt", "out", "build", "SOFOpt-MSVC", "bin", "solver_exec.exe");
elseif isunix
    exec_path = fullfile(this_dir, "SOFOpt", "out", "build", "SOFOpt-Linux", "bin", "solver_exec");
else
    error("Unsupported platform");
end

setenv("OUTPUTFEEDBACK_SOLVER_EXEC", exec_path);

[Kx, Ky, init_cost, optim_cost, result] = SOFOpt_exec(A, B, C, Q, R, X0, ...
    structure, opt.use_P_precond, opt.rho_alpha, opt.beta, opt.r, opt.c);

if ~strcmp(result, 'XTOL_REACHED')
    warning("SOFOptim(): Failed to converge to a feasible solution. Try adjusting the problem formulation or solver parameters. " + ...
        "The returned controller may be unstable or may violate the specified stability margins.");
end

optim_out.Ky = Ky;
optim_out.Kx = Kx;
optim_out.LQR_cost = init_cost;
optim_out.Output_cost = optim_cost;
optim_out.Result = result;

end




