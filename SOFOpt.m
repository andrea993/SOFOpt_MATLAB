function optim_out = SOFOpt(A, B, C, Q, R, X0, varargin)
%SOFOPT Static output feedback optimization for continuous-time systems.
%
%   optim_out = SOFOpt(A,B,C,Q,R,X0) solves a continuous-time static output
%   feedback LQR problem without fixed gain constraints.
%
%   The plant is
%
%       dx/dt = A*x + B*u
%       y    = C*x
%       u    = -Ky*y = -Kx*x
%
%   where Kx = Ky*C. The objective is to minimize
%
%       J(X0) = integral_0^inf (x(t)'*Q*x(t) + u(t)'*R*u(t)) dt
%
%   for the initial condition X0.
%
%   optim_out = SOFOpt(A,B,C,Q,R,X0,constraint_gain,constraint_values)
%   fixes selected entries of Ky. Both matrices must have size
%   size(B,2)-by-size(C,1). A true entry in constraint_gain fixes the
%   corresponding entry of Ky to the value in constraint_values. False
%   entries remain free.
%
%   optim_out = SOFOpt(...,constraint_gain,constraint_values,opt) also uses
%   the optimization options specified by opt. See help SOFOptimoptions.
%
%   optim_out = SOFOpt(A,B,C,Q,R,X0,opt) uses options without fixed gain
%   constraints. Set opt.Kx0 to a finite size(B,2)-by-size(A,1) matrix to
%   use an arbitrary full-state gain as the numerical starting point. An
%   empty opt.Kx0 preserves the historical LQR initialization.
%
%   Backward compatibility: the former calls SOFOpt(...,structure) and
%   SOFOpt(...,structure,opt) are accepted. They are converted to
%   constraint_gain = ~structure and constraint_values = 0, so false
%   structure entries are fixed to zero.
%
%   The returned structure optim_out contains:
%
%       Ky           Optimal static output feedback gain.
%       Kx           Equivalent state feedback gain, Kx = Ky*C.
%       LQR_cost     Physical cost J(X0) obtained with full-state LQR.
%       Output_cost  Physical, unregularized cost J(X0) obtained with
%                    static output feedback, recomputed via Lyapunov.
%       Result       Optimization result string returned by the optimizer.
%
%   See also SOFOptimoptions.

if nargin < 6
    error("SOFOpt:NotEnoughInputs", "SOFOpt requires at least six inputs.");
end

SOFOpt_require_control();

gain_size = [size(B, 2), size(C, 1)];
constraint_gain = false(gain_size);
constraint_values = zeros(gain_size);
opt = SOFOptimoptions;

switch numel(varargin)
    case 0
        % Use defaults.
    case 1
        if isstruct(varargin{1})
            opt = varargin{1};
        else
            [constraint_gain, constraint_values] = legacyStructure(varargin{1}, gain_size);
        end
    case 2
        if isstruct(varargin{2})
            [constraint_gain, constraint_values] = legacyStructure(varargin{1}, gain_size);
            opt = varargin{2};
        else
            constraint_gain = varargin{1};
            constraint_values = varargin{2};
        end
    case 3
        constraint_gain = varargin{1};
        constraint_values = varargin{2};
        opt = varargin{3};
    otherwise
        error("SOFOpt:TooManyInputs", "SOFOpt accepts at most nine inputs.");
end

% Options structures saved or assembled with older wrapper versions did not
% contain Kx0. Treat them exactly as before instead of rejecting them.
if isstruct(opt) && ~isfield(opt,'Kx0')
    opt.Kx0 = [];
end
% Likewise, options without spectral_measure have a beta meant for LogSumExp.
if isstruct(opt) && ~isfield(opt,'spectral_measure')
    opt.spectral_measure = 'logsumexp';
end

validateGainConstraints(constraint_gain, constraint_values, gain_size);
validateOptions(opt, [size(B,2),size(A,1)]);
is_energytrace = strcmp(opt.spectral_measure, 'energytrace');
if isempty(opt.beta)
    if is_energytrace
        opt.beta = 1e4;
    else
        opt.beta = 100;
    end
elseif is_energytrace && opt.beta < 1000
    warning("SOFOpt:SmallBeta", ...
        ['opt.beta = %g is small for the energytrace measure and can make the ', ...
         'stability constraint too strict. Leave it empty for the default, or ', ...
         'set opt.spectral_measure = ''logsumexp'' if it was tuned for LogSumExp.'], opt.beta);
end

this_dir = fileparts(mfilename('fullpath'));
exec_path = getenv('OUTPUTFEEDBACK_SOLVER_EXEC');
if isempty(exec_path)
    if ispc
        exec_path = fullfile(this_dir, "SOFOpt", "out", "build", "SOFOpt-MSVC", "bin", "solver_exec.exe");
    elseif isunix
        exec_path = fullfile(this_dir, "SOFOpt", "out", "build", "SOFOpt-Linux", "bin", "solver_exec");
    else
        error("SOFOpt:UnsupportedPlatform", "Unsupported platform.");
    end
end

setenv("OUTPUTFEEDBACK_SOLVER_EXEC", exec_path);

[Kx, Ky, backend_init_cost, backend_optim_cost, result] = SOFOpt_exec(A, B, C, Q, R, X0, ...
    constraint_gain, constraint_values, opt.use_P_precond, opt.rho_alpha, ...
    opt.beta, opt.r, opt.c, opt.Kx0, double(is_energytrace));

spectral_abs = max(real(eig(A - B*Ky*C)));

% Always expose the physical, unregularized infinite-horizon costs.  The
% backend objective uses a smooth stability regularization during the
% search, so its objective value must not be presented as the LQR cost.
[~, P_lqr] = lqr(A, B, Q, R);
init_cost = real(X0' * P_lqr * X0);
optim_cost = SOFOpt_true_cost(A, B, C, Q, R, X0, Ky);

cost_scale = max(1, abs(optim_cost));
if isfinite(optim_cost) && abs(backend_optim_cost - optim_cost) > 1e-7*cost_scale
    warning('SOFOpt:BackendCostMismatch', ...
        ['The backend-reported cost differs from the independently ', ...
         'recomputed physical cost; returning the recomputed value.']);
end
if abs(backend_init_cost - init_cost) > 1e-7*max(1, abs(init_cost))
    warning('SOFOpt:BackendLQRCostMismatch', ...
        ['The backend-reported LQR cost differs from the independently ', ...
         'recomputed physical cost; returning the recomputed value.']);
end

if ~strcmp(result, 'XTOL_REACHED') || spectral_abs >= 0
    warning("SOFOpt:Convergence", ...
        ['Failed to converge to a feasible solution. The returned controller ', ...
         'may be unstable or may violate the requested constraints or stability margins.']);
end

optim_out.Ky = Ky;
optim_out.Kx = Kx;
optim_out.LQR_cost = init_cost;
optim_out.Output_cost = optim_cost;
% Reproduce the internal smooth objective for diagnostics.  The executable
% protocol returns a physical cost, so it cannot be used as J_gamma here.
[optim_out.Regularized_cost,optim_out.Regularization_details] = ...
    SOFOpt_regularized_cost(A,B,C,Q,R,X0,Ky,opt);
optim_out.Relative_regularization_bias = ...
    (optim_out.Regularized_cost-optim_cost) / max(1,abs(optim_cost));
optim_out.Result = result;

end

function [constraint_gain, constraint_values] = legacyStructure(structure, gain_size)
if ~islogical(structure) || ~isequal(size(structure), gain_size)
    error("SOFOpt:InvalidStructure", ...
        "The legacy structure must be a logical matrix of size size(B,2)-by-size(C,1).");
end

warning("SOFOpt:LegacyStructure", ...
    "The structure-only syntax is deprecated. Use SOFOpt(...,~structure,zeros(size(structure))) instead.");
constraint_gain = ~structure;
constraint_values = zeros(gain_size);
end

function validateGainConstraints(constraint_gain, constraint_values, gain_size)
if ~islogical(constraint_gain) || ~isequal(size(constraint_gain), gain_size)
    error("SOFOpt:InvalidConstraintGain", ...
        "constraint_gain must be a logical matrix of size size(B,2)-by-size(C,1).");
end

if ~isa(constraint_values, 'double') || ~isreal(constraint_values) || ...
        ~isequal(size(constraint_values), gain_size) || any(~isfinite(constraint_values(:)))
    error("SOFOpt:InvalidConstraintValues", ...
        "constraint_values must be a finite real double matrix of size size(B,2)-by-size(C,1).");
end
end

function validateOptions(opt, kx0_size)
required_fields = {'use_P_precond', 'rho_alpha', 'spectral_measure', 'beta', 'r', 'c', 'Kx0'};
if ~isstruct(opt) || ~all(isfield(opt, required_fields))
    error("SOFOpt:InvalidOptions", ...
        "opt must be a structure returned by SOFOptimoptions.");
end

if ~islogical(opt.use_P_precond) || ~isscalar(opt.use_P_precond)
    error("SOFOpt:InvalidOptions", "opt.use_P_precond must be a logical scalar.");
end

validateScalarOption(opt.rho_alpha, 'rho_alpha', false);
if ~any(strcmp(opt.spectral_measure, {'energytrace', 'logsumexp'}))
    error("SOFOpt:InvalidOptions", ...
        "opt.spectral_measure must be 'energytrace' or 'logsumexp'.");
end
if ~isempty(opt.beta)
    validateScalarOption(opt.beta, 'beta', true);
end
validateScalarOption(opt.r, 'r', false);
validateScalarOption(opt.c, 'c', true);

if ~(isa(opt.Kx0,'double') && isreal(opt.Kx0) && ...
        (isempty(opt.Kx0) || isequal(size(opt.Kx0),kx0_size)) && ...
        all(isfinite(opt.Kx0(:))))
    error("SOFOpt:InvalidOptions", ...
        "opt.Kx0 must be empty or a finite real double matrix of size size(B,2)-by-size(A,1).");
end
end

function validateScalarOption(value, name, strictly_positive)
is_valid = isa(value, 'double') && isreal(value) && isscalar(value) && isfinite(value);
if strictly_positive
    is_valid = is_valid && value > 0;
else
    is_valid = is_valid && value >= 0;
end

if ~is_valid
    if strictly_positive
        qualifier = 'positive';
    else
        qualifier = 'non-negative';
    end
    error("SOFOpt:InvalidOptions", "opt.%s must be a %s finite real double scalar.", name, qualifier);
end
end
