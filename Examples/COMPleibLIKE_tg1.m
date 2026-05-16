%% TG-like intermediate benchmark for static output feedback
% Self-contained benchmark inspired by turbine-generator / electromechanical
% models.
%
% This is NOT an official COMPleib model.
% It is a deterministic intermediate benchmark designed to test YLQR/SOF.
%
% Convention:
%   u = -Ky*y
%   Acl = A - B*Ky*C
%
% Dimensions:
%   n = 10 states
%   m = 2 inputs
%   p = 2 outputs
%
% Interpretation:
%   The system contains lightly damped electromechanical oscillatory modes,
%   slow actuator/process-like states, and weak cross-couplings.
%
% The benchmark is intentionally intermediate:
%   - harder than AC1 because Ky has only 4 parameters;
%   - easier than AC10 because the order is only 10;
%   - useful for testing whether the method can recover LQR-like behavior
%     from very limited output feedback.

clear;
clc;
close all;

%% Dimensions

n_states  = 10;
n_inputs  = 2;
n_outputs = 2;

%% Construct A matrix
% State grouping:
%
%   x1, x2   -> first electromechanical mode
%   x3, x4   -> second electromechanical mode
%   x5, x6   -> third electromechanical mode
%   x7, x8   -> slow process / actuator-like mode
%   x9, x10  -> weakly damped auxiliary mode

A = zeros(n_states);

% Mode 1: low-frequency, lightly damped
w1 = 0.75;
z1 = 0.035;
A(1:2,1:2) = [0 1; -w1^2 -2*z1*w1];

% Mode 2: medium-frequency, lightly damped
w2 = 1.45;
z2 = 0.045;
A(3:4,3:4) = [0 1; -w2^2 -2*z2*w2];

% Mode 3: higher-frequency, moderately damped
w3 = 2.40;
z3 = 0.070;
A(5:6,5:6) = [0 1; -w3^2 -2*z3*w3];

% Slow real dynamics / actuator-process states
A(7:8,7:8) = [-0.12  0.08;
              -0.04 -0.18];

% Auxiliary weakly damped mode
w4 = 0.32;
z4 = 0.020;
A(9:10,9:10) = [0 1; -w4^2 -2*z4*w4];

%% Cross-couplings
% These terms make the system non-block-diagonal and less artificial.

A(2,3)  =  0.18;
A(4,1)  = -0.12;
A(4,5)  =  0.16;
A(6,3)  = -0.10;

A(7,2)  =  0.08;
A(8,4)  = -0.06;
A(9,7)  =  0.10;
A(10,8) = -0.08;

A(2,9)  =  0.06;
A(4,9)  = -0.04;
A(10,1) =  0.05;

%% Add a mild unstable tendency
% This makes the problem more meaningful: open loop is close to instability.
% The full-state LQR should stabilize it easily, but SOF has only 4 degrees
% of freedom.

A(9,9) = A(9,9) + 0.035;

%% Input matrix B
% Two actuators affect several modes with different strengths.

B = zeros(n_states,n_inputs);

% Input 1 mainly acts on low-frequency and slow modes
B(:,1) = [ ...
    0.00;
    0.85;
    0.00;
    0.25;
    0.00;
    0.10;
    0.35;
    0.05;
    0.00;
    0.20];

% Input 2 mainly acts on medium/high-frequency and auxiliary modes
B(:,2) = [ ...
    0.00;
    0.15;
    0.00;
    0.75;
    0.00;
    0.45;
    0.05;
    0.30;
    0.00;
    0.65];

%% Output matrix C
% Only two measured outputs are available.
%
% y1: mostly low-frequency electromechanical response
% y2: mixed medium/high-frequency and auxiliary response

C = zeros(n_outputs,n_states);

C(1,:) = [ ...
    1.00  0.15  0.35  0.05  0.10  0.00  0.20  0.00  0.15  0.00];

C(2,:) = [ ...
    0.15  0.00  0.80  0.12  0.45  0.08  0.00  0.15  0.35  0.05];

D = zeros(n_outputs,n_inputs);

sys = ss(A,B,C,D);

fprintf('\nTG-like intermediate SOF benchmark\n');
fprintf('States:  %d\n', n_states);
fprintf('Inputs:  %d\n', n_inputs);
fprintf('Outputs: %d\n', n_outputs);

%% Basic open-loop checks

alpha_open = max(real(eig(A)));

fprintf('\nOpen-loop alpha: %.10g\n', alpha_open);
fprintf('rank(ctrb):      %d / %d\n', rank(ctrb(A,B), 1e-9), n_states);
fprintf('rank(obsv):      %d / %d\n', rank(obsv(A,C), 1e-9), n_states);

%% Initial condition

x0 = ones(n_states,1);
x0 = x0 / norm(x0);

%% Open-loop simulation

t = 0:0.01:25;
u = zeros(n_inputs, length(t));

u(1, 200:350) = 1.0;
u(2, 600:750) = -0.6;

try
    [y, t, x] = lsim(sys, u, t, x0);

    figure;
    subplot(2,1,1);
    plot(t, y);
    title('TG-like open-loop outputs');
    xlabel('Time (s)');
    ylabel('Output value');
    legend('y1','y2');

    subplot(2,1,2);
    plot(t, x);
    title('TG-like open-loop states');
    xlabel('Time (s)');
    ylabel('State value');
    legend('x1','x2','x3','x4','x5','x6','x7','x8','x9','x10');

catch ME
    warning('Open-loop simulation failed or became ill-conditioned: %s', ME.message);
end

%% LQR weights
% Weight position-like states more than velocity-like states.

Q = diag([ ...
    10, 1, ...
    10, 1, ...
    5,  0.5, ...
    2,  2, ...
    8,  1]);

R = 0.5*eye(n_inputs);

Kx = lqr(A,B,Q,R);

alpha_lqr = max(real(eig(A - B*Kx)));

%% OutputFeedback / YLQR optimization

Structure = ones(n_inputs, n_outputs, 'logical');

% Recommended default for intermediate benchmarks.
% This asks for at least half of the full-state LQR spectral margin.
rho_alpha = 0.2;

[Kx_opt, Ky, init_cost, optim_cost] = OutputFeedback_exec( ...
    A, B, C, Q, R, x0, Structure, true, rho_alpha);

alpha_ylqr = max(real(eig(A - B*Ky*C)));

%% Closed-loop systems

ss_lqr  = ss(A - B*Kx, B, C, []);
ss_ylqr = ss(A - B*Ky*C, B, C, []);

%% Closed-loop zero-input comparison

tcl = 0:0.01:20;
ucl = zeros(n_inputs, length(tcl));

figure;
lsimplot(ss_lqr, ucl, tcl, x0);
hold on;
lsimplot(ss_ylqr, ucl, tcl, x0);
hold off;
title('TG-like closed-loop comparison');
legend('Full-state LQR', 'YLQR SOF');

%% Closed-loop state comparison

sys_lqr_x  = ss(A - B*Kx, B, eye(n_states), zeros(n_states,n_inputs));
sys_ylqr_x = ss(A - B*Ky*C, B, eye(n_states), zeros(n_states,n_inputs));

[~, t_lqr,  x_lqr]  = lsim(sys_lqr_x,  ucl, tcl, x0);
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
fprintf('rho_alpha:        %.10g\n', rho_alpha);
fprintf('alpha bound:      %.10g\n', rho_alpha*alpha_lqr);
fprintf('alpha optimized:  %.10g\n', alpha_ylqr);

%% Comment on TG-like intermediate benchmark result
%
% The TG-like benchmark is a self-contained intermediate SOF test with
% 10 states, 2 inputs and 2 measured outputs. The static output-feedback
% controller Ky therefore has only 4 free parameters, whereas the
% full-state LQR gain Kx has 20 free parameters.
%
% With rho_alpha = 0.2, the imposed spectral-abscissa constraint is:
%
%   alpha(A - B*Ky*C) <= rho_alpha * alpha_lqr
%   alpha(A - B*Ky*C) <= -0.0312405988.
%
% The optimized controller satisfies this constraint:
%
%   alpha(A - B*Ky*C) = -0.05496214884.
%
% Hence, the closed-loop system is not only stable, but also satisfies the
% requested relative stability margin.
%
% The achieved quadratic cost is:
%
%   J_lqr = 6.766976572,
%   J_sof = 10.58293488,
%   J_sof / J_lqr = 1.563908899.
%
% This corresponds to a 56.39 percent cost increase with respect to the
% full-state LQR. The performance loss is significant but reasonable for a
% highly compressed SOF structure with only 4 optimization variables.
%
% Overall interpretation:
%
%   The benchmark is passed as an intermediate-difficulty SOF problem. YLQR
%   finds a stabilizing and alpha-feasible static output-feedback controller,
%   with moderate performance degradation relative to the full-state LQR
%   lower-performance reference.
