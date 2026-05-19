clear all;
close all;

A = [-1, 0, 1, 0;
     0, -1, 0, -1;
     -1, 0, -1, -1;
     0, 1, -1, -1];

B = [0.0, 0.0;
     0.0, 0.0;
     1.0, 0.0;
     0.0, 1.0];

C = [1.0, 0.0, 0.0, 0.0;
     0.0, 1.0, 0.0, 0.0 ];


%C = eye(4);
X0 = [1; 1; 1; 1];

Structure = logical([0, 1;
                     1, 0]);



R = eye(2)*0.05;
Qy = eye(size(C,1));

Qx = C'*Qy*C;

opt = SOFOptimoptions();
SOF_res = SOFOpt(A, B, C, Qx, R, X0, Structure);
Ky = SOF_res.Ky;

Kx = lqr(A,B,Qx,R);

ss_lqr = ss(A - B*Kx, B, C, []);
ss_ylqr = ss(A - B*Ky*C, B, C, []);

t = 0:0.05:1;
u = zeros(2, length(t));
lsimplot(ss_lqr, u, t, X0)
hold on;
lsimplot(ss_ylqr, u, t, X0);
hold off;


% Display the results
disp('Kx:');
disp(Kx);

disp('Ky:');
disp(Ky);

disp('Initial cost:');
disp(SOF_res.LQR_cost);

disp('Optimized cost:');
disp(SOF_res.Output_cost);
