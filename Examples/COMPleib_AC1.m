%% COMPleib AC1 benchmark for static output feedback
% Source:
%   AC1 from COMPleib, used as SOF benchmark in HIFOO examples.
%
% Convention in this script:
%   u = -Ky*y
%   Acl = A - B*Ky*C
%
% In the HIFOO reference, the convention is:
%   Acl = A + B*K*C
%
% Therefore:
%   Ky = -K_hifoo
%
% Dimensions:
%   n = 5 states
%   m = 3 inputs
%   p = 3 outputs

clear;
clc;
close all;
addpath(fileparts(fileparts(mfilename('fullpath'))));
SOFOpt_require_control();

%% Plant matrices: COMPleib AC1

A = [ ...
     0        0        1.132     0       -1;
     0       -0.0538  -0.1712    0        0.0705;
     0        0        0         1        0;
     0        0.0485   0        -0.8556  -1.013;
     0       -0.2909   0         1.053   -0.6859];

B = [ ...
     0        0        0;
    -0.12     1        0;
     0        0        0;
     4.419    0       -1.665;
     1.575    0       -0.0732];

C = [ ...
     1        0        0        0        0;
     0        1        0        0        0;
     0        0        1        0        0];

D = zeros(size(C,1), size(B,2));

sys = ss(A, B, C, D);

n_states = size(A,1);
n_inputs = size(B,2);
n_outputs = size(C,1);

fprintf('\nCOMPleib AC1 SOF benchmark\n');
fprintf('States:  %d\n', n_states);
fprintf('Inputs:  %d\n', n_inputs);
fprintf('Outputs: %d\n', n_outputs);

%% Basic open-loop checks

alpha_open = max(real(eig(A)));

fprintf('\nOpen-loop alpha: %.10g\n', alpha_open);
fprintf('rank(ctrb):      %d / %d\n', rank(ctrb(A,B), 1e-9), n_states);
fprintf('rank(obsv):      %d / %d\n', rank(obsv(A,C), 1e-9), n_states);

%% Known stabilizing SOF from HIFOO reference
% HIFOO convention:
%   Acl = A + B*K_hifoo*C
%
% Our convention:
%   Acl = A - B*Ky*C
%
% Hence:
%   Ky_hifoo = -K_hifoo

K_hifoo = [ ...
     0.1778  -0.06802  -2.760;
     0.6741  -1.402     2.051;
     1.463    2.957    -1.568];

Ky_hifoo = -K_hifoo;

alpha_hifoo = max(real(eig(A - B*Ky_hifoo*C)));

fprintf('\nReference HIFOO static gain, converted to u = -Ky*y:\n');
fprintf('alpha_hifoo: %.10g\n', alpha_hifoo);

%% Initial condition

x0 = ones(n_states,1);

%% Open-loop simulation

t = 0:0.01:10;
u = zeros(length(t), n_inputs);

u(100:180, 1) = 1.0;
u(250:330, 2) = -0.5;
u(400:460, 3) = 0.8;

[y, t, x] = lsim(sys, u, t, x0);

figure;
subplot(2,1,1);
plot(t, y);
title('AC1 open-loop outputs');
xlabel('Time (s)');
ylabel('Output value');
legend('y1','y2','y3');

subplot(2,1,2);
plot(t, x);
title('AC1 open-loop states');
xlabel('Time (s)');
ylabel('State value');
legend('x1','x2','x3','x4','x5');

%% LQR weights

Q = eye(n_states);
R = eye(n_inputs);

Kx = lqr(A, B, Q, R);

alpha_lqr = max(real(eig(A - B*Kx)));

%% OutputFeedback / YLQR optimization

ConstraintGain = false(n_inputs, n_outputs);
ConstraintGainValues = zeros(n_inputs, n_outputs);

% For this benchmark start with a permissive margin.
% Then increase to 0.1, 0.5, 1.0 after verifying convergence.
opt = SOFOptimoptions;
opt.rho_alpha = 0.5;

SOF_res = SOFOpt(A, B, C, Q, R, x0, ConstraintGain, ConstraintGainValues, opt);
Ky = SOF_res.Ky;
init_cost = SOF_res.LQR_cost;
optim_cost = SOF_res.Output_cost;

alpha_ylqr = max(real(eig(A - B*Ky*C)));

%% Closed-loop systems

ss_lqr = ss(A - B*Kx, B, C, []);
ss_ylqr = ss(A - B*Ky*C, B, C, []);
ss_hifoo = ss(A - B*Ky_hifoo*C, B, C, []);

%% Closed-loop zero-input comparison

tcl = 0:0.01:10;
ucl = zeros(length(tcl), n_inputs);

figure;
SOFOpt_lsimplot(ss_lqr, ucl, tcl, x0);
hold on;
SOFOpt_lsimplot(ss_ylqr, ucl, tcl, x0);
SOFOpt_lsimplot(ss_hifoo, ucl, tcl, x0);
hold off;
title('AC1 closed-loop comparison');
legend('Full-state LQR', 'SOFOpt', 'HIFOO SOF reference');

%% Closed-loop states comparison

sys_lqr_x = ss(A - B*Kx, B, eye(n_states), zeros(n_states,n_inputs));
sys_ylqr_x = ss(A - B*Ky*C, B, eye(n_states), zeros(n_states,n_inputs));
sys_hifoo_x = ss(A - B*Ky_hifoo*C, B, eye(n_states), zeros(n_states,n_inputs));

[~, t_lqr, x_lqr] = lsim(sys_lqr_x, ucl, tcl, x0);
[~, t_ylqr, x_ylqr] = lsim(sys_ylqr_x, ucl, tcl, x0);
[~, t_hifoo, x_hifoo] = lsim(sys_hifoo_x, ucl, tcl, x0);

figure;
subplot(3,1,1);
plot(t_lqr, x_lqr);
title('Full-state LQR states');
xlabel('Time (s)');
ylabel('x');

subplot(3,1,2);
plot(t_ylqr, x_ylqr);
title('SOFOpt states');
xlabel('Time (s)');
ylabel('x');

subplot(3,1,3);
plot(t_hifoo, x_hifoo);
title('HIFOO reference SOF states');
xlabel('Time (s)');
ylabel('x');

%% Display gains

disp('Kx full-state LQR:');
disp(Kx);

disp('Ky optimized by OutputFeedback / SOFOpt:');
disp(Ky);

disp('Ky_hifoo reference converted to u = -Ky*y:');
disp(Ky_hifoo);

%% Results

fprintf('\nResults:\n');

fprintf('\nFull-state LQR:\n');
fprintf('Initial cost:     %.10g\n', init_cost);
fprintf('Initial alpha:    %.10g\n', alpha_lqr);

fprintf('\nSOFOpt:\n');
fprintf('Optimized cost:   %.10g\n', optim_cost);
fprintf('Optimized alpha:  %.10g\n', alpha_ylqr);
fprintf('J_sof / J_lqr:    %.10g\n', optim_cost/init_cost);
fprintf('Cost increase:    %.6f %%\n', 100*(optim_cost/init_cost - 1));

fprintf('\nHIFOO reference SOF:\n');
fprintf('Reference alpha:  %.10g\n', alpha_hifoo);

fprintf('\nAlpha constraint:\n');
fprintf('rho_alpha:        %.10g\n', opt.rho_alpha);
fprintf('alpha bound:      %.10g\n', opt.rho_alpha*alpha_lqr);
fprintf('alpha optimized:  %.10g\n', alpha_ylqr);

%% Comment on COMPleib AC1 result
%
% The AC1 benchmark is a small but standard COMPleib static output-feedback
% test case. The plant has 5 states, 3 inputs and 3 measured outputs. In this
% case, the SOF gain Ky has 9 free parameters, while the full-state LQR gain
% Kx has 15 free parameters. Therefore, although the controller is still
% output-feedback and structurally restricted, the loss of information with
% respect to full-state feedback is moderate.
%
% The YLQR solution obtained previously was:
%
%   Full-state LQR cost:     13.47347434
%   Full-state LQR alpha:    -0.562090247
%
%   YLQR SOF cost:           14.44873918
%   YLQR SOF alpha:          -0.370152032
%
%   J_sof / J_lqr:           1.072384065
%   Cost increase:           7.238406 %
%
% With rho_alpha = 0.5, the imposed stability bound was:
%
%   rho_alpha * alpha_lqr = -0.2810451235.
%
% The optimized controller satisfies this bound:
%
%   alpha(A - B*Ky*C) = -0.370152032 < -0.2810451235.
%
% Therefore, the final controller preserves a significant fraction of the
% full-state LQR stability margin while increasing the LQR cost by only about
% 7.24 percent. This is a strong result for a static output-feedback design.
%
% The comparison with the HIFOO reference is also favorable in terms of
% spectral abscissa:
%
%   alpha_hifoo = -0.07959051837,
%   alpha_ylqr  = -0.370152032.
%
% Thus, the YLQR solution is substantially more stable in spectral-abscissa
% sense than the reported HIFOO stabilizing gain, while remaining close to
% the full-state LQR cost.
%
% Overall interpretation:
%
%   AC1 is passed both as a stabilization benchmark and as an LQR-performance
%   recovery benchmark. The result shows that YLQR can produce a static
%   output-feedback controller with small performance loss and a strong
%   closed-loop stability margin.
