function [cost, details] = SOFOpt_regularized_cost(A,B,C,Q,R,X0,Ky,opt)
%SOFOPT_REGULARIZED_COST Reproduce SOFOpt's smooth internal objective J_gamma.
% This is diagnostic only.  The benchmark always selects controllers by
% SOFOpt_true_cost, never by this regularized quantity.

SOFOpt_require_control();
[Kx,~,~]=lqr(A,B,Q,R);
alpha_lqr=max(real(eig(A-B*Kx)));
if alpha_lqr>=0, error('SOFOpt:InvalidLQR','LQR reference must be stable.'); end
values=real(eig(A-B*Ky*C)); maximum=max(values);
alpha_soft=maximum+log(sum(exp(opt.beta*(values-maximum))))/opt.beta;
eta=-opt.c/alpha_lqr; epsilon=-opt.r*alpha_lqr;
z=eta*(alpha_soft+epsilon);
if z>0
    gamma=(z+log1p(exp(-z)))/eta;
else
    gamma=log1p(exp(z))/eta;
end
Acl=A-B*Ky*C-gamma*eye(size(A));
Qclosed=Q+C'*Ky'*R*Ky*C;
P=lyap(Acl',Qclosed);
cost=real(X0'*P*X0);
details=struct('alpha_soft',alpha_soft,'gamma',gamma, ...
    'alpha_lqr',alpha_lqr,'eta',eta,'epsilon',epsilon);
end
