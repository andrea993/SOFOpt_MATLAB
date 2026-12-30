clear all;
close all;
SOFOpt_require_control();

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

ConstraintGain = logical([1, 0;
                          0, 1]);
ConstraintGainValues = [0.2, 0;
                        0,   0];



R = eye(2)*0.05;
Qy = eye(size(C,1));

Qx = C'*Qy*C;

opt = SOFOptimoptions();
SOF_res = SOFOpt(A, B, C, Qx, R, X0, ConstraintGain, ConstraintGainValues, opt);
Ky = SOF_res.Ky;

assert(all(abs(Ky(ConstraintGain) - ConstraintGainValues(ConstraintGain)) < 1e-5), ...
    'The optimized gain does not satisfy the requested fixed-value constraints.');

true_output_cost = SOFOpt_true_cost(A, B, C, Qx, R, X0, Ky);
[~, P_lqr] = lqr(A, B, Qx, R);
true_lqr_cost = real(X0'*P_lqr*X0);
assert(isfinite(true_output_cost), 'The optimized closed loop must be stable.');
assert(abs(SOF_res.Output_cost - true_output_cost) <= 1e-9*max(1,abs(true_output_cost)), ...
    'SOFOpt.Output_cost is not the physical unregularized cost.');
assert(abs(SOF_res.LQR_cost - true_lqr_cost) <= 1e-9*max(1,abs(true_lqr_cost)), ...
    'SOFOpt.LQR_cost is not the physical full-state LQR cost.');

% Exercise the ArbitraryKx0 interface with a non-LQR starting point.  The
% initial gain is allowed to be non-stabilizing; SOFOpt remains responsible
% for finding and returning a feasible controller.
custom_opt = SOFOptimoptions();
custom_opt.Kx0 = zeros(size(B,2),size(A,1));
custom_res = SOFOpt(A, B, C, Qx, R, X0, ...
    ConstraintGain, ConstraintGainValues, custom_opt);
assert(isequal(size(custom_res.Kx),size(custom_opt.Kx0)), ...
    'The custom-Kx0 run returned a state gain with the wrong dimensions.');
assert(all(abs(custom_res.Ky(ConstraintGain) - ...
    ConstraintGainValues(ConstraintGain)) < 1e-5), ...
    'The custom-Kx0 run violated a fixed-value constraint.');
assert(isfinite(SOFOpt_true_cost(A,B,C,Qx,R,X0,custom_res.Ky)), ...
    'The custom-Kx0 run did not return a stable controller.');

invalid_opt = SOFOptimoptions();
invalid_opt.Kx0 = zeros(size(B,2),size(A,1) + 1);
invalid_kx0_rejected = false;
try
    SOFOpt(A,B,C,Qx,R,X0,invalid_opt);
catch err
    invalid_kx0_rejected = strcmp(err.identifier,'SOFOpt:InvalidOptions');
end
assert(invalid_kx0_rejected, ...
    'SOFOpt must reject a Kx0 whose dimensions do not match size(B,2)-by-size(A,1).');

Kx = lqr(A,B,Qx,R);

ss_lqr = ss(A - B*Kx, B, C, []);
ss_ylqr = ss(A - B*Ky*C, B, C, []);

t = 0:0.05:1;
u = zeros(length(t), 2);
can_plot = true;
if exist('OCTAVE_VERSION', 'builtin') ~= 0
    can_plot = ~isempty(available_graphics_toolkits());
end

if can_plot
    SOFOpt_lsimplot(ss_lqr, u, t, X0)
    hold on;
    SOFOpt_lsimplot(ss_ylqr, u, t, X0);
    hold off;
end


% Display the results
disp('Kx:');
disp(Kx);

disp('Ky:');
disp(Ky);

disp('Initial cost:');
disp(SOF_res.LQR_cost);

disp('Optimized cost:');
disp(SOF_res.Output_cost);

disp('Independently recomputed physical cost:');
disp(true_output_cost);

disp('Custom-Kx0 result:');
disp(custom_res.Result);
