clear;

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
Structure = zeros(n_inputs, n_outputs, 'logical');

H = zeros(N_actors, N_actors*3);

for i=1:N_actors
    k = (i-1)*3 + 1;
    A(k:k+2,k:k+2) = A_0;
    B(k:k+2, i) = B_0;
    C(k:k+2, k:k+2) = eye(3);
    Structure(i, k:k+2) = 1;
    H(i, k) = 1;
    if k > 1
        A(k+2, k-3) = -1;
        C(k:k+1, k-3:k-2) = -eye(2);
    end
end

G0 = ss(A,B,C,[]);
G1 = ss2ss(G0, C);

X0 = ones(3*N_actors, 1)*0;
X0(1) = 100;
q = repmat([100; 100; 100], N_actors, 1);
Q = diag(q);
R = eye(n_inputs)*0.1 ;
% 

%Structure = ones(size(Structure,1), size(Structure,2), 'logical');

%[Kx_opt0, Ky0, init_cost0, optim_cost0] = OutputFeedback(A, B, C ,C'*Q*C, R, C^-1*X0, Structure);
rho_alpha = 1e-6;
[Kx_opt, Ky, init_cost, optim_cost] = OutputFeedback_exec(G1.A, G1.B, G1.C, Q, R, X0, Structure, true, rho_alpha);

Kx0 = lqr(A, B, C'*Q*C, R)*C^-1;
[Kx, S] = lqr(G1.A, G1.B, Q, R);

optim_cost_x = X0'*S*X0;

eig(G1.A - G1.B*Kx)
%eig(A - B*Ky0*C)
eig(G1.A - G1.B*Ky*G1.C)


ss_lqr = ss(G1.A - G1.B*Kx, G1.B, H, []);
ss_ylqr = ss(G1.A - G1.B*Ky*G1.C, G1.B, H, []);

t = 0:0.02:10;
u = zeros(n_inputs, length(t));
lsimplot(ss_lqr, u, t, X0)
hold on;
lsimplot(ss_ylqr, u, t, X0);
hold off;

disp(['Initial cost: ', num2str(init_cost)]);
disp(['Initial alpha: ',num2str(max(real(eig(A-B*Kx))))]);

disp(['Optimized cost: ', num2str(optim_cost)]);
disp(['Optimized alpha: ', num2str(max(real(eig(A-B*Ky*C))))]);
