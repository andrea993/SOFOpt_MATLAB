% Create a 10-state system with reduced outputs
% System represents coupled oscillators with position and velocity states
addpath(fileparts(fileparts(mfilename('fullpath'))));
SOFOpt_require_control();

n_states = 10;
n_inputs = 3;     % Three control inputs
n_outputs = 4;    % Four measured outputs

% Initialize state space matrices
A = zeros(n_states);
B = zeros(n_states, n_inputs);
C = zeros(n_outputs, n_states);
D = zeros(n_outputs, n_inputs);

% Create A matrix with coupled dynamics
% Each state is coupled with its neighbors
for i = 1:n_states
    % Self-dynamics
    A(i,i) = -0.2;  % Natural damping
    
    % Coupling with neighbor states
    if i < n_states
        A(i,i+1) = 0.15;
        A(i+1,i) = 0.15;
    end
    
    % Additional coupling for more complex dynamics
    if i <= n_states-2
        A(i,i+2) = 0.05;
        A(i+2,i) = 0.05;
    end
end

% Create B matrix - control inputs affect multiple states
B(1:4, 1) = [0.8; 0.6; 0.4; 0.2];      % First input affects states 1-4
B(4:7, 2) = [0.8; 0.6; 0.4; 0.2];      % Second input affects states 4-7
B(7:10, 3) = [0.8; 0.6; 0.4; 0.2];     % Third input affects states 7-10

% Create C matrix - strategic output selection for observability
% Measuring combinations of states to ensure observability
C(1, [1 2 3]) = [1 0.5 0.25];          % First output measures states 1-3
C(2, [4 5 6]) = [1 0.5 0.25];          % Second output measures states 4-6
C(3, [7 8 9]) = [1 0.5 0.25];          % Third output measures states 7-9
C(4, [3 6 9 10]) = [0.25 0.25 0.25 1]; % Fourth output measures states 3,6,9,10

% Create state space model
sys = ss(A, B, C, D);



% Initial conditions
x0 = ones(n_states, 1);

% Simulation parameters
t = 0:0.1:20;
u = zeros(length(t), n_inputs);

% Add a pulse input to first input channel
u(50:70, 1) = 1;

% Simulate system
[y, t, x] = lsim(sys, u, t, x0);

% Plot outputs
figure;
subplot(2,1,1);
plot(t, y);
title('System Outputs');
xlabel('Time (s)');
ylabel('Output Value');
legend('Output 1', 'Output 2', 'Output 3', 'Output 4');

% Plot states
subplot(2,1,2);
plot(t, x);
title('State Evolution');
xlabel('Time (s)');
ylabel('State Value');

Q =  eye(size(A,1));
R = eye(size(B,2));

Kx = lqr(A, B, Q, R);
ConstraintGain = false(n_inputs, n_outputs);
ConstraintGainValues = zeros(n_inputs, n_outputs);

opt = SOFOptimoptions;
opt.rho_alpha = 0.5;

SOF_res = SOFOpt(A, B, C, Q, R, x0, ConstraintGain, ConstraintGainValues, opt);
Ky = SOF_res.Ky;
init_cost = SOF_res.LQR_cost;
optim_cost = SOF_res.Output_cost;

ss_lqr = ss(A - B*Kx, B, C, []);
ss_ylqr = ss(A - B*Ky*C, B, C, []);

t = 0:0.05:1;
u = zeros(length(t), n_inputs);
SOFOpt_lsimplot(ss_lqr, u, t, x0)
hold on;
SOFOpt_lsimplot(ss_ylqr, u, t, x0); legend;
hold off;

% Display the results
disp('Kx:');
disp(Kx);

disp('Ky:');
disp(Ky);

disp(['Initial cost: ', num2str(init_cost)]);
disp(['Initial alpha: ', num2str(max(real(eig(A-B*Kx))))]);

disp(['Optimized cost: ', num2str(optim_cost)]);
disp(['Optimized alpha: ', num2str(max(real(eig(A-B*Ky*C))))]);
