clear;
addpath(fileparts(fileparts(mfilename('fullpath'))));
SOFOpt_require_control();

N_follwers = 7;

N_actors = N_follwers + 1;

A_0 = [
    0   1    0
    0  -0.2  0
    1   0    0
];

B_0 = [
    0
    1
    0
];

A = zeros(N_actors*3);
B = zeros(N_actors*3, N_actors);

C = zeros(size(A));
n_inputs = size(B, 2);
n_outputs = size(C, 1);
ConstraintGain = true(n_inputs, n_outputs);

H = zeros(N_actors, N_actors*3);

for i=1:N_actors
    k = (i-1)*3 + 1;
    A(k:k+2,k:k+2) = A_0;
    B(k:k+2, i) = B_0;
    C(k:k+2, k:k+2) = eye(3);
    ConstraintGain(i, k:k+2) = false;
    H(i, k) = 1;
    if k > 1
        A(k+2, k-3) = -1;
        C(k:k+1, k-3:k-2) = -eye(2);
    end
end

G0 = ss(A,B,C,[]);
G1 = SOFOpt_ss2ss(G0, C);

X0 = ones(3*N_actors, 1);
X0(1:3:end) = 100;
X0(1) = 200;
% The formation-error integrator needs a meaningful penalty.  With 1e-6
% the LQR closed loop has alpha about -1e-4, impractically slow for this
% example; 0.1 yields alpha about -3.16e-2 with the same R.
q = repmat([100; 1e-6; 0.1], N_actors, 1);
Q = diag(q);
R = eye(n_inputs)*0.1 ;

opt = SOFOptimoptions;
opt.rho_alpha = 0.1;

ConstraintGainValues = zeros(size(ConstraintGain));
SOF_res = SOFOpt(G1.A, G1.B, G1.C, Q, R, X0, ...
    ConstraintGain, ConstraintGainValues, opt);
Ky = SOF_res.Ky;
init_cost = SOF_res.LQR_cost;
optim_cost = SOF_res.Output_cost;

[Kx, S] = lqr(G1.A, G1.B, Q, R);

optim_cost_x = X0'*S*X0;

eig(G1.A - G1.B*Kx)
eig(G1.A - G1.B*Ky*G1.C)


ss_lqr = ss(G1.A - G1.B*Kx, G1.B, H, []);
ss_ylqr = ss(G1.A - G1.B*Ky*G1.C, G1.B, H, []);

t = 0:0.02:10;
u = zeros(length(t), n_inputs);
SOFOpt_lsimplot(ss_lqr, u, t, X0)
hold on;
SOFOpt_lsimplot(ss_ylqr, u, t, X0);
hold off;

disp(['Initial cost: ', num2str(init_cost)]);
% Kx and Ky are expressed in the coordinates of G1.
disp(['Initial alpha: ',num2str(max(real(eig(G1.A-G1.B*Kx))))]);

disp(['Optimized cost: ', num2str(optim_cost)]);
disp(['Optimized alpha: ', num2str(max(real(eig(G1.A-G1.B*Ky*G1.C))))]);
