%% Large benchmark for OutputFeedback / YLQR
% 50-state mass-spring-damper chain
% 25 masses, position and velocity states
%
% State:
%   x = [q1 ... qN v1 ... vN]'
%
% Dynamics:
%   qdot = v
%   vdot = -M^{-1} K q - M^{-1} D v + M^{-1} Bu u
%
% The benchmark is intentionally difficult:
%   - 50 states
%   - few inputs
%   - few measured outputs
%   - lightly damped flexible modes
%   - structured static output feedback

clear;
clc;
close all;
addpath(fileparts(fileparts(mfilename('fullpath'))));
SOFOpt_require_control();

%% Problem size

N = 25;                 % number of masses
n_states = 2*N;         % positions + velocities
n_inputs = 5;           % distributed actuators
n_outputs = 10;         % reduced measurements

%% Mechanical parameters

m = ones(N,1);

% Slightly nonuniform masses
for i = 1:N
    m(i) = 1.0 + 0.15*sin(2*pi*i/N);
end

% Springs between masses and to ground
k_ground = 0.08;        % weak grounding
k_couple = 1.0;         % coupling stiffness

% Light damping
d_ground = 0.015;
d_couple = 0.035;

M = diag(m);
K = zeros(N);
Damp = zeros(N);

% Ground stiffness/damping
for i = 1:N
    K(i,i) = K(i,i) + k_ground;
    Damp(i,i) = Damp(i,i) + d_ground;
end

% Coupling between neighboring masses
for i = 1:N-1
    kij = k_couple*(1.0 + 0.20*sin(2*pi*i/(N-1)));
    dij = d_couple*(1.0 + 0.20*cos(2*pi*i/(N-1)));

    K(i,i) = K(i,i) + kij;
    K(i+1,i+1) = K(i+1,i+1) + kij;
    K(i,i+1) = K(i,i+1) - kij;
    K(i+1,i) = K(i+1,i) - kij;

    Damp(i,i) = Damp(i,i) + dij;
    Damp(i+1,i+1) = Damp(i+1,i+1) + dij;
    Damp(i,i+1) = Damp(i,i+1) - dij;
    Damp(i+1,i) = Damp(i+1,i) - dij;
end

%% State-space matrices

A = zeros(n_states);
B = zeros(n_states, n_inputs);
C = zeros(n_outputs, n_states);
Dmat = zeros(n_outputs, n_inputs);

% qdot = v
A(1:N, N+1:2*N) = eye(N);

% vdot = -M^{-1} K q - M^{-1} Damp v + M^{-1} Bu u
A(N+1:2*N, 1:N) = -M\K;
A(N+1:2*N, N+1:2*N) = -M\Damp;

%% Input matrix
% Actuators apply forces on selected masses, with small spillover
% to nearby masses. This makes the problem less artificial.

act_pos = [2 7 13 19 24];

Bu = zeros(N, n_inputs);

for j = 1:n_inputs
    idx = act_pos(j);

    Bu(idx,j) = 1.0;

    if idx > 1
        Bu(idx-1,j) = 0.25;
    end

    if idx < N
        Bu(idx+1,j) = 0.25;
    end
end

B(N+1:2*N, :) = M\Bu;

%% Output matrix
% Reduced measurements.
% Mix of local position measurements, local velocity measurements,
% and coarse spatial averages.

% Local position-like measurements
C(1, 1:4) = [1.0 0.6 0.3 0.1];
C(2, 5:9) = [0.2 0.5 1.0 0.5 0.2];
C(3, 10:14) = [0.2 0.5 1.0 0.5 0.2];
C(4, 15:19) = [0.2 0.5 1.0 0.5 0.2];
C(5, 22:25) = [0.1 0.3 0.6 1.0];

% Local velocity-like measurements
C(6, N+[3 4 5]) = [0.4 1.0 0.4];
C(7, N+[11 12 13]) = [0.4 1.0 0.4];
C(8, N+[20 21 22]) = [0.4 1.0 0.4];

% Coarse global position average
C(9, 1:N) = linspace(1.0, 0.3, N)/N;

% Coarse differential shape measurement
shape = sin(pi*(1:N)/N);
C(10, 1:N) = shape/norm(shape);

%% Create state-space model

sys = ss(A, B, C, Dmat);

%% Basic checks

fprintf('\nSystem size:\n');
fprintf('  states  = %d\n', n_states);
fprintf('  inputs  = %d\n', n_inputs);
fprintf('  outputs = %d\n', n_outputs);

alpha_open = max(real(eig(A)));
fprintf('\nOpen-loop spectral abscissa: %.6g\n', alpha_open);

% These ranks can be expensive for much larger systems, but fine for n = 50.
rank_ctrb = rank(ctrb(A,B), 1e-8);
rank_obsv = rank(obsv(A,C), 1e-8);

fprintf('Controllability matrix rank: %d / %d\n', rank_ctrb, n_states);
fprintf('Observability matrix rank:   %d / %d\n', rank_obsv, n_states);

%% Initial condition

q0 = 0.15*sin(pi*(1:N)'/N) + 0.05*sin(4*pi*(1:N)'/N);
v0 = zeros(N,1);

x0 = [q0; v0];

%% Open-loop simulation with pulse input

t = 0:0.05:30;
u = zeros(length(t), n_inputs);

% Pulse on first and last actuators
u(80:120, 1) = 1.0;
u(180:230, 5) = -0.8;

[y, t, x] = lsim(sys, u, t, x0);

figure;
subplot(2,1,1);
plot(t, y);
title('Open-loop outputs');
xlabel('Time (s)');
ylabel('Output value');
legend('y1','y2','y3','y4','y5','y6','y7','y8','y9','y10');

subplot(2,1,2);
plot(t, x(:,1:N));
title('Open-loop positions');
xlabel('Time (s)');
ylabel('Position');

%% LQR weights

Qq = 10.0*eye(N);
Qv = 1.0*eye(N);

% Penalize end masses and low-frequency shape slightly more
Qq(1,1) = 25.0;
Qq(N,N) = 25.0;

Q = blkdiag(Qq, Qv);

R = 0.25*eye(n_inputs);

%% Full-state LQR

Kx = lqr(A, B, Q, R);

alpha_lqr = max(real(eig(A - B*Kx)));

%% Static output feedback optimization

ConstraintGain = false(n_inputs, n_outputs);
ConstraintGainValues = zeros(n_inputs, n_outputs);

% Recommended robust setting.
% rho_alpha = 0.5 means:
%
%   alpha(A - B*Ky*C) <= 0.5*alpha_lqr
%
% Since alpha_lqr < 0, this imposes at least half of the LQR stability margin.
opt = SOFOptimoptions;
opt.rho_alpha = 0.5;

SOF_res = SOFOpt(A, B, C, Q, R, x0, ConstraintGain, ConstraintGainValues, opt);
Ky = SOF_res.Ky;
init_cost = SOF_res.LQR_cost;
optim_cost = SOF_res.Output_cost;
alpha_ylqr = max(real(eig(A - B*Ky*C)));

%% Closed-loop comparison

ss_lqr = ss(A - B*Kx, B, C, []);
ss_ylqr = ss(A - B*Ky*C, B, C, []);

tcl = 0:0.02:20;
ucl = zeros(length(tcl), n_inputs);

figure;
SOFOpt_lsimplot(ss_lqr, ucl, tcl, x0);
hold on;
SOFOpt_lsimplot(ss_ylqr, ucl, tcl, x0);
hold off;
title('Closed-loop comparison: full-state LQR vs static output feedback');
legend('LQR', 'SOF');

%% Extra state comparison: positions only

[~, t_lqr, x_lqr] = lsim(ss(A - B*Kx, B, eye(n_states), []), ucl, tcl, x0);
[~, t_sof, x_sof] = lsim(ss(A - B*Ky*C, B, eye(n_states), []), ucl, tcl, x0);

figure;
subplot(2,1,1);
plot(t_lqr, x_lqr(:,1:N));
title('Full-state LQR: positions');
xlabel('Time (s)');
ylabel('q');

subplot(2,1,2);
plot(t_sof, x_sof(:,1:N));
title('Static output feedback: positions');
xlabel('Time (s)');
ylabel('q');

%% Display results

disp('Kx:');
disp(Kx);

disp('Ky:');
disp(Ky);

fprintf('\nResults:\n');
fprintf('Initial cost:     %.10g\n', init_cost);
fprintf('Initial alpha:    %.10g\n', alpha_lqr);
fprintf('Optimized cost:   %.10g\n', optim_cost);
fprintf('Optimized alpha:  %.10g\n', alpha_ylqr);

fprintf('\nRelative cost:\n');
fprintf('J_sof / J_lqr:    %.10g\n', optim_cost/init_cost);
fprintf('Cost increase:    %.6f %%\n', 100*(optim_cost/init_cost - 1));

fprintf('\nAlpha constraint:\n');
fprintf('rho_alpha:        %.6g\n', opt.rho_alpha);
fprintf('alpha bound:      %.10g\n', opt.rho_alpha*alpha_lqr);
fprintf('alpha optimized:  %.10g\n', alpha_ylqr);
