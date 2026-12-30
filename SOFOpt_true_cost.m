function cost = SOFOpt_true_cost(A, B, C, Q, R, X0, Ky)
%SOFOPT_TRUE_COST Physical infinite-horizon cost of a static output gain.
%
%   cost = SOFOpt_true_cost(A,B,C,Q,R,X0,Ky) evaluates
%
%       integral_0^inf (x'*Q*x + u'*R*u) dt,
%       u = -Ky*C*x,  x(0) = X0,
%
%   independently of the smooth regularized objective used internally by
%   SOFOpt.  Inf is returned for an unstable closed loop.

SOFOpt_require_control();

Acl = A - B*Ky*C;
if max(real(eig(Acl))) >= 0
    cost = Inf;
    return;
end

Qclosed = Q + C'*Ky'*R*Ky*C;
P = lyap(Acl', Qclosed);
cost = real(X0'*P*X0);
end
