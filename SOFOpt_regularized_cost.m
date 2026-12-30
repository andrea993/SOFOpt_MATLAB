function [cost, details] = SOFOpt_regularized_cost(A,B,C,Q,R,X0,Ky,opt)
%SOFOPT_REGULARIZED_COST Reproduce SOFOpt's smooth internal objective J_gamma.
% This is diagnostic only.  The benchmark always selects controllers by
% SOFOpt_true_cost, never by this regularized quantity.

SOFOpt_require_control();
[Kx,~,~]=lqr(A,B,Q,R);
alpha_lqr=max(real(eig(A-B*Kx)));
if alpha_lqr>=0, error('SOFOpt:InvalidLQR','LQR reference must be stable.'); end
values=real(eig(A-B*Ky*C)); maximum=max(values);
if isfield(opt,'spectral_measure') && strcmp(opt.spectral_measure,'energytrace')
    alpha_soft=energy_trace(eig(A-B*Ky*C),opt.beta);
else
    alpha_soft=maximum+log(sum(exp(opt.beta*(values-maximum))))/opt.beta;
end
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

function sigma=energy_trace(lambda,beta)
% Root sigma > max(real(lambda)) of sum_ij 1/(2*sigma-lambda_i-lambda_j) = beta.
% The search is on the distance from the abscissa, bracketed by the known bounds.
n=numel(lambda); alpha=max(real(lambda)); lambda=lambda(:)-alpha;
pairs=repmat(lambda,1,n)+repmat(lambda.',n,1);
low=0.5/beta; high=0.5*n^2/beta;
while high-low>4*eps(high)
    middle=(low+high)/2;
    if real(sum(1./(2*middle-pairs(:))))>beta, low=middle; else, high=middle; end
    if middle==low && middle==high, break; end
end
sigma=alpha+(low+high)/2;
end
