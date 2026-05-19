%% COMPleib AC10 benchmark for static output feedback
% Source:
%   AC10 from COMPleib.
%
% AC10:
%   55-state aeroelastic Boeing 767 model at flutter condition.
%
% Convention in this script:
%   u = -Ky*y
%   Acl = A - B*Ky*C
%
% COMPleib / generalized plant convention:
%   The relevant plant matrices are usually:
%       A, B2, C2
%   where:
%       B2 = control input matrix
%       C2 = measured output matrix
%
% This script tries to load:
%       A, B, C
%   or, if unavailable:
%       A, B2, C2
%
% Dimensions expected:
%   n = 55 states
%   m = 2 inputs
%   p = 2 outputs

clear;
clc;
close all;

%% Load COMPleib AC10 data

mat_file = 'ac10.mat';

if ~isfile(mat_file)
    fprintf('ac10.mat not found locally.\n');
    fprintf('Trying to download it from the public COMPleib GitLab mirror...\n');

    url = 'https://gitlab.mpi-magdeburg.mpg.de/mitchell/compleib/-/raw/master/ac10.mat';

    try
        websave(mat_file, url);
        fprintf('Downloaded ac10.mat successfully.\n');
    catch ME
        error(['Could not download ac10.mat automatically.\n', ...
               'Download it manually from COMPleib and place it in the current folder.\n', ...
               'Original error: %s'], ME.message);
    end
end

S = load(mat_file);

% A matrix
if isfield(S, 'A')
    A = S.A;
else
    error('Matrix A not found in ac10.mat.');
end

% Control input matrix
if isfield(S, 'B')
    B = S.B;
elseif isfield(S, 'B2')
    B = S.B2;
else
    error('Neither B nor B2 found in ac10.mat.');
end

% Measurement output matrix
if isfield(S, 'C')
    C = S.C;
elseif isfield(S, 'C2')
    C = S.C2;
else
    error('Neither C nor C2 found in ac10.mat.');
end

D = zeros(size(C,1), size(B,2));

sys = ss(A, B, C, D);

n_states = size(A,1);
n_inputs = size(B,2);
n_outputs = size(C,1);

fprintf('\nCOMPleib AC10 SOF benchmark\n');
fprintf('States:  %d\n', n_states);
fprintf('Inputs:  %d\n', n_inputs);
fprintf('Outputs: %d\n', n_outputs);

%% Basic open-loop checks

alpha_open = max(real(eig(A)));

fprintf('\nOpen-loop alpha: %.10g\n', alpha_open);
fprintf('rank(ctrb):      %d / %d\n', rank(ctrb(A,B), 1e-9), n_states);
fprintf('rank(obsv):      %d / %d\n', rank(obsv(A,C), 1e-9), n_states);

%% Initial condition

% For a 55-state system, using all ones can produce very large costs.
% I keep it simple and deterministic, but normalized.
x0 = ones(n_states,1);
x0 = x0 / norm(x0);

%% Open-loop simulation
% AC10 may be open-loop unstable, so keep the time horizon short.

t = 0:0.01:5;
u = zeros(n_inputs, length(t));

if n_inputs >= 1
    u(1, 80:130) = 1.0;
end

if n_inputs >= 2
    u(2, 180:240) = -0.5;
end

try
    [y, t, x] = lsim(sys, u, t, x0);

    figure;
    subplot(2,1,1);
    plot(t, y);
    title('AC10 open-loop outputs');
    xlabel('Time (s)');
    ylabel('Output value');

    subplot(2,1,2);
    plot(t, x);
    title('AC10 open-loop states');
    xlabel('Time (s)');
    ylabel('State value');

catch ME
    warning('Open-loop simulation failed or became ill-conditioned: %s', ME.message);
end

%% LQR weights

Q = eye(n_states);
R = eye(n_inputs);

% Optional: reduce input aggressiveness if LQR is too aggressive.
% R = 10*eye(n_inputs);

Kx = lqr(A, B, Q, R);

alpha_lqr = max(real(eig(A - B*Kx)));

%% OutputFeedback / YLQR optimization

Structure = ones(n_inputs, n_outputs, 'logical');

% AC10 is known to be hard. Start permissive.
% Suggested sweep:
%   rho_alpha = 0.0, 0.01, 0.05, 0.1, 0.25, 0.5
%
% rho_alpha = 0.0 asks only alpha <= 0.
% rho_alpha = 0.5 asks for half the LQR spectral margin.

opt = SOFOptimoptions;
opt.rho_alpha = 0.2;
opt.beta = 50;
opt.r = 1e-4;
opt.c = 100;

SOF_res = SOFOpt(A, B, C, Q, R, x0, Structure, opt);
Ky = SOF_res.Ky;
init_cost = SOF_res.LQR_cost;
optim_cost = SOF_res.Output_cost;

alpha_ylqr = max(real(eig(A - B*Ky*C)));

%% Closed-loop systems

ss_lqr = ss(A - B*Kx, B, C, []);
ss_ylqr = ss(A - B*Ky*C, B, C, []);

%% Closed-loop zero-input comparison

tcl = 0:0.01:10;
ucl = zeros(n_inputs, length(tcl));

figure;
lsimplot(ss_lqr, ucl, tcl, x0);
hold on;
lsimplot(ss_ylqr, ucl, tcl, x0);
hold off;
title('AC10 closed-loop comparison');
legend('Full-state LQR', 'YLQR SOF');

%% Closed-loop states comparison

sys_lqr_x = ss(A - B*Kx, B, eye(n_states), zeros(n_states,n_inputs));
sys_ylqr_x = ss(A - B*Ky*C, B, eye(n_states), zeros(n_states,n_inputs));

[~, t_lqr, x_lqr] = lsim(sys_lqr_x, ucl, tcl, x0);
[~, t_ylqr, x_ylqr] = lsim(sys_ylqr_x, ucl, tcl, x0);

figure;
subplot(2,1,1);
plot(t_lqr, x_lqr);
title('Full-state LQR states');
xlabel('Time (s)');
ylabel('x');

subplot(2,1,2);
plot(t_ylqr, x_ylqr);
title('YLQR SOF states');
xlabel('Time (s)');
ylabel('x');

%% Display gains

disp('Kx full-state LQR:');
disp(Kx);

disp('Ky optimized by OutputFeedback / YLQR:');
disp(Ky);

%% Results

fprintf('\nResults:\n');

fprintf('\nFull-state LQR:\n');
fprintf('Initial cost:     %.10g\n', init_cost);
fprintf('Initial alpha:    %.10g\n', alpha_lqr);

fprintf('\nYLQR SOF:\n');
fprintf('Optimized cost:   %.10g\n', optim_cost);
fprintf('Optimized alpha:  %.10g\n', alpha_ylqr);
fprintf('J_sof / J_lqr:    %.10g\n', optim_cost/init_cost);
fprintf('Cost increase:    %.6f %%\n', 100*(optim_cost/init_cost - 1));

fprintf('\nAlpha constraint:\n');
fprintf('rho_alpha:        %.10g\n', opt.rho_alpha);
fprintf('alpha bound:      %.10g\n', opt.rho_alpha*alpha_lqr);
fprintf('alpha optimized:  %.10g\n', alpha_ylqr);

%% Comment on COMPleib AC10 result
%
% The AC10 benchmark is significantly more difficult than AC1 because the
% plant has 55 states but only 2 inputs and 2 measured outputs. Therefore,
% the static output-feedback gain Ky has only 4 free parameters, whereas the
% full-state LQR gain Kx has 110 free parameters. The comparison with the
% full-state LQR cost must therefore be interpreted as a comparison against
% a very strong lower-performance bound, not against another SOF controller.
%
% In this test, YLQR successfully finds a stabilizing static output-feedback
% controller:
%
%   alpha(A - B*Ky*C) = -0.02095659518 < 0.
%
% Moreover, the imposed spectral-abscissa constraint is largely satisfied:
%
%   rho_alpha * alpha_lqr = -8.67684691e-05,
%   alpha(A - B*Ky*C)    = -0.02095659518.
%
% Hence, the final controller is not merely marginally stable; it lies well
% inside the requested stability bound. This indicates that, for this run,
% the limiting issue is not feasibility of the alpha constraint.
%
% However, the quadratic performance degradation is very large:
%
%   J_sof / J_lqr = 216.8633571.
%
% This means that the obtained SOF controller should be regarded mainly as a
% stabilizing solution for a hard benchmark, rather than as a close
% approximation of the full-state LQR controller. The result is therefore
% positive from the standpoint of SOF stabilization, but not from the
% standpoint of LQR-performance recovery.
%
% Overall interpretation:
%
%   AC10 is passed as a difficult stabilization stress test. The method finds
%   a stable SOF controller satisfying the spectral-abscissa margin, but the
%   achievable LQR-like performance is poor, consistently with the severe
%   information bottleneck of a 2-by-2 static output-feedback structure on a
%   55-state plant.
