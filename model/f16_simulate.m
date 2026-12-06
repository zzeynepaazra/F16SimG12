function [t,x] = f16_simulate(trim,tspan)
%F16_SIMULATE Open-loop rigid-body demonstration with constant trim controls.
% LEF is held at its trim value. Use Simulink for actuator/LEF dynamics.
assert(trim.accepted,'F16:TrimRejected','Simulation requires an accepted trim.');
root = fileparts(fileparts(mfilename('fullpath')));
previous = pwd; cleanup = onCleanup(@() cd(previous)); cd(root);
[t,x] = ode45(@rhs,tspan,trim.state,odeset('RelTol',1e-8,'AbsTol',1e-10));
    function dx = rhs(~,state)
        out = nlplant([state;trim.xu(13:18)]); dx = out(1:12);
    end
end
