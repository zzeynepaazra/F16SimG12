function [z,cost,exitflag,output] = f16_solve(fun,z)
%F16_SOLVE Damped finite-difference least squares (base MATLAB only).
% Scaled bounded coordinates are supplied by f16_trim.
% fun(z) returns tolerance-normalized residuals. This is a local method:
% failure to converge does not prove that no feasible trim point exists.
% lambda regularizes the Gauss-Newton step; increasing it makes the step
% more conservative. exitflag=1 means the tighter solver target was met;
% exitflag=0 means the 250-iteration budget was exhausted.
lambda = 1e-3; evaluations = 0; exitflag = 0;
for iteration = 1:250
    r = fun(z); evaluations = evaluations+1; cost = r'*r;
    % Aim for each residual to be below 1% of its acceptance tolerance,
    % providing a margin relative to f16_trim's physical acceptance check.
    if max(abs(r)) < 0.01, exitflag = 1; break; end
    % Central differences estimate J(i,j)=d residual_i/d z_j. Perturb one
    % coordinate at a time; scale the perturbation with |z_j| to retain
    % a useful numerical difference when solver coordinates become larger.
    J = zeros(numel(r),numel(z));
    for j = 1:numel(z)
        h = 1e-5*(1+abs(z(j))); d = zeros(size(z)); d(j) = h;
        J(:,j) = (fun(z+d)-fun(z-d))/(2*h);
    end
    evaluations = evaluations+2*numel(z);
    % Linearize r(z+step) approximately as r+J*step and solve damped normal
    % equations. Column-norm scaling makes damping reflect local sensitivity.
    % The floor of 1 keeps regularization for nearly insensitive variables,
    % e.g. close to a tanh bound. Backslash avoids an explicit matrix inverse.
    scale = max(sum(J.^2,1)',1);
    step = -(J'*J+lambda*diag(scale))\(J'*r);
    trial = fun(z+step); evaluations = evaluations+1;
    % Accept only a strict decrease in squared residual norm. On success,
    % decrease damping toward a Gauss-Newton step. On failure, keep z and
    % increase damping for the next attempt. Bounds prevent lambda from
    % vanishing or growing without limit.
    if trial'*trial < cost
        z = z+step; lambda = max(lambda/3,1e-12);
    else
        lambda = min(lambda*10,1e12);
    end
end
% Refresh cost at the final accepted z, including a step accepted on the last
% iteration. Include this evaluation in the diagnostic function-call count.
r = fun(z); cost = r'*r;
output = struct('iterations',iteration,'funcCount',evaluations+1,...
    'algorithm','damped finite-difference least squares');
end

