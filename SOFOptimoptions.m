function opt = SOFOptimoptions()
%SOFOptimoptions Options for SOFOpt / SOFOptim.
%
%   opt = SOFOptOptions() returns the default optimization options:
%
%       opt.use_P_precond = true;
%       opt.rho_alpha    = 0.1;
%       opt.spectral_measure = 'energytrace';
%       opt.beta         = [];
%       opt.r            = 1e-5;
%       opt.c            = 500;
%       opt.Kx0          = [];
%
%   Fields:
%
%   use_P_precond
%       If true, the solution P of the full-state LQR algebraic Riccati
%       equation is used as an internal state-space preconditioner.
%       This usually improves numerical conditioning when the states have
%       different scales or units. The returned gains are expressed in the
%       original coordinates.
%
%   rho_alpha
%       Spectral-abscissa safety ratio.
%
%       Let alpha_LQR be the spectral abscissa of the full-state LQR
%       closed-loop matrix:
%
%           alpha_LQR = max(real(eig(A - B*K_lqr))).
%
%       SOFOpt requires the static output feedback closed loop to satisfy
%       approximately:
%
%           alpha_SOF <= rho_alpha * alpha_LQR.
%
%       Since stable continuous-time systems have alpha < 0, smaller values
%       of rho_alpha relax the required decay rate, while values closer to 1
%       require a stability margin closer to the full-state LQR one.
%
%   spectral_measure
%       Smooth upper bound of the spectral abscissa used by the solver.
%
%       'energytrace' (default) is the value sigma > alpha(Acl) for which the
%       integral of trace(expm((Acl-sigma*I)*t))^2 over t >= 0 equals beta. It
%       is differentiable for every matrix.
%       'logsumexp' is log(sum(exp(beta*real(eig(Acl)))))/beta. It is not
%       differentiable where eigenvalues coalesce, but its gradient is cheaper
%       for large systems.
%
%   beta
%       Smoothing parameter for the spectral abscissa. Leave empty for the
%       default of the measure: 1e4 for 'energytrace', 100 for 'logsumexp'.
%       The error is at most n^2/(2*beta) for 'energytrace' and log(n)/beta
%       for 'logsumexp', with n states: do not reuse a value tuned for the
%       other measure.
%
%       Larger beta gives a closer approximation to max(real(eig(Acl))),
%       but can make the optimization less smooth. Smaller beta gives a
%       smoother but less accurate approximation.
%
%   r
%       Relative safety shift used in the smoothed performance index.
%
%       It shifts the smoothing threshold with respect to the reference
%       performance level, typically the full-state LQR cost. Smaller values
%       make the smoothing more conservative near the reference cost.
%
%   c
%       Smoothing ratio for the performance index.
%
%       It controls the sharpness of the smooth cost extension near the
%       stability boundary or high-cost regions. Larger values give a sharper
%       transition; smaller values give a smoother transition.
%
%   Kx0
%       Optional initial full-state gain used to start the numerical search.
%       Leave empty to retain the historical LQR initialization. Otherwise,
%       supply a finite real matrix of size size(B,2)-by-size(A,1).
%       Kx0 need not stabilize the plant. It changes only the optimization
%       starting point; the LQR controller still defines the reference cost,
%       preconditioner, spectral-abscissa bound and smooth regularization.
%
%   Practical guideline:
%
%       The default values are intended to be a robust starting point.
%       Tuning rho_alpha changes the requested stability margin, while beta,
%       r and c mainly affect numerical smoothing and convergence.
%
%   See also SOFOpt.

opt.use_P_precond = true;
opt.rho_alpha = 0.1;
opt.spectral_measure = 'energytrace';
opt.beta = [];
opt.r = 1e-5;
opt.c = 500;
opt.Kx0 = [];
end

