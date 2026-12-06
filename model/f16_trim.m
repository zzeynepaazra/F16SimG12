function result = f16_trim(velocity, altitude, fidelity, mode, rate, guess)
%F16_TRIM Physical residual checked trim, without globals or prompts.
% Units: velocity ft/s, altitude ft, rate deg/s, fidelity 0/1.
% Modes: level, turn (heading rate), pullup (body q), roll (body p).
% Pullup and roll are INSTANTANEOUS operating points, not equilibria.
%
% rate is the PRESCRIBED maneuver rate in deg/s (default 0):
%   level:  must be zero; all body angular rates are zero.
%   turn:   heading rate psi_dot, not body yaw rate r.
%   pullup: instantaneous body pitch rate q.
%   roll:   instantaneous body roll rate p, NOT bank angle phi.
%
% guess is an optional five-element INITIAL GUESS for the optimizer:
%   [thrust_lbf elevator_deg alpha_deg aileron_deg rudder_deg].
% The solver adjusts these values; they are not prescribed trim inputs.
% Default: [5000 -0.09 8.49 0.01 -0.01]. This is not a plant state vector.
% A sixth optimization variable is initialized internally: bank angle for
% coordinated turns, or sideslip angle for level/pullup/roll trim.
%
% Examples:
%   r = f16_trim(500,10000,1);                 % wings-level trim
%   r = f16_trim(500,10000,1,'turn',3);        % psi_dot = +3 deg/s
%   r = f16_trim(500,10000,1,'roll',3);        % p = +3 deg/s
%   r = f16_trim(500,10000,1,'level',0,[5000 -1 3 0 0]);
% result.parameterNames describes the entries in result.parameters.
%
% Solve six balance equations: Vdot=alphadot=betadot=pdot=qdot=rdot=0.
% A trimmed aircraft still travels, so position derivatives need not vanish.
% Zero instantaneous climb and the prescribed attitude kinematics are imposed
% separately. result.accepted checks physical residuals, not just solver exit.
%
% Supply defaults and reject invalid inputs before evaluating the C plant.
if nargin < 4, mode = 'level'; end
if nargin < 5, rate = 0; end
if nargin < 6, guess = [5000 -0.09 8.49 0.01 -0.01]; end
validateattributes(velocity,{'double'},{'scalar','real','finite','positive'});
validateattributes(altitude,{'double'},{'scalar','real','finite','>=',0,'<=',60000});
validateattributes(fidelity,{'double'},{'scalar','integer','>=',0,'<=',1});
validateattributes(rate,{'double'},{'scalar','real','finite'});
validateattributes(guess,{'double'},{'vector','numel',5,'real','finite'});
mode = validatestring(mode,{'level','turn','pullup','roll'});
if strcmp(mode,'level') && rate ~= 0, error('F16:Rate','Level flight requires zero rate.'); end
% The historical C code reads coefficient files using relative paths.
% onCleanup restores the caller's folder, including if an error occurs.
root = fileparts(fileparts(mfilename('fullpath')));
previous = pwd; cleanup = onCleanup(@() cd(previous)); cd(root);
% Search variables: thrust, elevator, alpha, aileron, rudder, and either
% sideslip beta (level/pullup/roll) or bank phi (turn). Thrust is in lbf;
% the five angular search variables are in degrees. Allowing beta to vary
% avoids overconstraining wings-level trim with asymmetric coefficient data.
% Bounds restrict the search; they do not define a validated flight envelope.
% The alpha lower limit is -10 deg for low fidelity and -20 for high fidelity.
% ALPHA2 LEF tables end at 45 deg, even though ALPHA1 extends to 90.
lo = [1000 -25 -10-10*fidelity -21.5 -30 -20]';
hi = [19000 25 45 21.5 30 20]';
parameterNames = {'thrustLbf','elevatorDeg','alphaDeg','aileronDeg','rudderDeg'};
% Coordinated turns fix beta=0 and solve for bank. The initial bank estimate
% uses tan(phi) approximately equal to V*heading_rate/g; it is only a starting
% guess, not an imposed force balance. Other modes start with beta=0.
if strcmp(mode,'turn')
    lo(6) = -75; hi(6) = 75;
    initialBankDeg = atan(velocity*deg2rad(rate)/32.17)*180/pi;
    initialParameters = [guess(:);initialBankDeg];
    parameterNames{6} = 'bankDeg';
else
    initialSideslipDeg = 0;
    initialParameters = [guess(:);initialSideslipDeg];
    parameterNames{6} = 'sideslipDeg';
end
% Use solver coordinates z with parameters=mid+half*tanh(z). This maps
% finite z into the interior of the physical bounds, scales thrust and angles
% comparably, and avoids clipping controls during plant evaluation. The
% inverse map initializes z; limiting its argument to +/-0.98 avoids infinite
% atanh values for guesses on/outside a bound. Sensitivity falls near bounds.
mid = (lo+hi)/2; half = (hi-lo)/2;
z0 = atanh(max(-0.98,min(0.98,(initialParameters-mid)./half)));
% Tolerances are in ft/s^2, rad/s, rad/s, then three rad/s^2, respectively.
% Dividing residuals by these values gives a dimensionless objective with
% weights tied to required physical accuracy. Cost is the sum of squared
% tolerance ratios, not the historical mixed-unit weighted trim cost.
tolerance = [1e-3;1e-6;1e-6;1e-6;1e-6;1e-6];
[z,cost,exitflag,output] = f16_solve(@objective,z0);
% Re-evaluate the final point so states, controls and residuals refer to the
% same bounded inputs actually passed to the plant. Each residual must meet
% its own tolerance. Return diagnostics even on rejection so they can be
% inspected; solver convergence alone is not sufficient evidence of trim.
[residual,xu,xdot] = evaluate(z);
result = struct('state',xu(1:12),'thrust',xu(13),'control',xu(14:16),...
    'lef',xu(17),'xu',xu,'mode',mode,'rateDegPerSec',rate,...
    'cost',cost,'residual',residual,'tolerance',tolerance,...
    'accepted',all(abs(residual)<=tolerance),'exitflag',exitflag,...
    'solver',output,'derivative',xdot,'parameters',mid+half.*tanh(z));
result.parameterNames = parameterNames;
result.residualNames = {'Vdot_ft_s2','alphadot_rad_s','betadot_rad_s',...
    'pdot_rad_s2','qdot_rad_s2','rdot_rad_s2'};
if ~result.accepted
    warning('F16:TrimResidual','Trim rejected: largest tolerance ratio %.3g (solver exit %d).',...
        max(abs(residual)./tolerance),exitflag);
end
    function c = objective(z)
        % Return a residual VECTOR; f16_solve forms its squared norm and
        % estimates the Jacobian of the individual equations numerically.
        res = evaluate(z);
        c = res./tolerance;
    end
    function [res,xu,xd] = evaluate(z)
        % Recover physical search variables. State angles use radians,
        % whereas elevator/aileron/rudder plant inputs remain in degrees.
        % The sixth variable is beta except in a coordinated turn, where
        % it is bank and beta is fixed to zero.
        parameters = mid+half.*tanh(z);
        thrustLbf = parameters(1);
        elevatorDeg = parameters(2);
        alphaRad = deg2rad(parameters(3));
        aileronDeg = parameters(4);
        rudderDeg = parameters(5);
        if strcmp(mode,'turn')
            bankRad = deg2rad(parameters(6));
            sideslipRad = 0;
        else
            bankRad = 0;
            sideslipRad = deg2rad(parameters(6));
        end
        % Choose theta to enforce zero vertical velocity analytically.
        % Body velocities/V are [cos(alpha)*cos(beta), sin(beta),
        % sin(alpha)*cos(beta)], where alpha=alphaRad and beta=sideslipRad.
        % With phi=bankRad and theta=pitchRad, zero NED down velocity requires
        % tan(theta)=(v_body*sin(phi)+w_body*cos(phi))/u_body.
        % atan2 retains the numerator/denominator quadrant information.
        pitchRad = atan2(sin(sideslipRad)*sin(bankRad)+...
            sin(alphaRad)*cos(sideslipRad)*cos(bankRad),...
            cos(alphaRad)*cos(sideslipRad));
        maneuverRateRadPerSec = deg2rad(rate); bodyRatesRadPerSec = zeros(3,1);
        % A turn has constant bank/pitch and psi_dot=maneuverRateRadPerSec.
        % Converting these
        % Euler rates to body rates gives the expression below; body yaw
        % rate r is generally not equal to heading rate in a banked turn.
        % Pullup/roll instead prescribe instantaneous q/p at zero bank.
        % Attitude and flight path then evolve: these are not sustained
        % constant-state maneuvers. Level mode leaves all body rates zero.
        switch mode
            case 'turn'
                bodyRatesRadPerSec = maneuverRateRadPerSec*...
                    [-sin(pitchRad);sin(bankRad)*cos(pitchRad);cos(bankRad)*cos(pitchRad)];
            case 'pullup', bodyRatesRadPerSec(2) = maneuverRateRadPerSec;
            case 'roll', bodyRatesRadPerSec(1) = maneuverRateRadPerSec;
        end
        % Plant vector: [north east altitude phi theta psi V alpha beta p q r
        % thrust elevator aileron rudder LEF fidelity]. Positions are ft,
        % speed ft/s, state angles/rates rad and rad/s, thrust lbf, and
        % surface angles deg. North/east and heading are arbitrary reference
        % choices here because they do not affect plant force/moment balance.
        % LEF follows its steady schedule rather than being a free control.
        xu = [0;0;altitude;bankRad;pitchRad;0;velocity;alphaRad;sideslipRad;...
            bodyRatesRadPerSec;thrustLbf;elevatorDeg;aileronDeg;rudderDeg;...
            f16_lef(alphaRad,velocity,altitude,fidelity);fidelity];
        % Only outputs 1:12 are state derivatives; later outputs are auxiliary
        % measurements, not additional trim equations. Derivatives 7:12
        % represent translational and rotational balance.
        out = nlplant(xu); xd = out(1:12); res = xd(7:12);
    end
end





