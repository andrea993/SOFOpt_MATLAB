function opt = SOFOptimoptions()
%Options for SOFOptim():
%
%use_P_precond: use P ARE matrix as preconditioner
%rho_alpha: spectral abscissa safety ratio
%beta: spectral abscissa smoothing softmax parameter
%r: Performance index relative safety shift
%c: Performance index smoothing ratio

opt.use_P_precond = true;
opt.rho_alpha = 0.1;
opt.beta = 100;
opt.r = 1e-5;
opt.c = 500;
end

