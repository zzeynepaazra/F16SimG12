function lef = f16_lef(alpha, velocity, altitude, fidelity)
%F16_LEF Steady LEF schedule: alpha rad, velocity ft/s, altitude ft, LEF deg.
% This is an equilibrium schedule, not the transient LEF actuator/filter
% model used in Simulink. Low fidelity has no scheduled LEF contribution.
lef = 0;
if fidelity == 0, return; end
% Piecewise atmospheric temperature in degrees Rankine: decreasing below
% 35,000 ft, then constant, following the atmosphere used by this model.
tfac = 1-0.703e-5*altitude; temp = 519*tfac;
if altitude >= 35000, temp = 390; end
% The empirical schedule depends on alpha in degrees and qbar/p, the ratio
% of dynamic to static pressure. Since qbar=rho*V^2/2 and p=rho*R*T, density
% cancels: qbar/p=V^2/(2*R*T), with R=1715 ft^2/(s^2*Rankine).
% Limit the scheduled flap deflection to the range 0 to 25 degrees.
lef = min(25,max(0,1.38*rad2deg(alpha)-9.05*velocity^2/(2*1715*temp)+1.45));
end

