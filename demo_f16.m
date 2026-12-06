%DEMO_F16 Run the nonlinear plant in MATLAB, without Simulink.
setup_f16;

% Edit these settings. Fidelity: 0 = low, 1 = high.
velocity = 700;          % ft/s
altitude = 10000;        % ft
fidelity = 0;
stopTime = 5;            % s
showPlots = true;
showReplay = false;     % Optional MATLAB graphics; no 3D toolbox required.

trim = f16_trim(velocity,altitude,fidelity,'level');
disp(table(trim.residualNames',trim.residual,trim.tolerance,...
    'VariableNames',{'Residual','Value','Tolerance'}));
[t,x] = f16_simulate(trim,linspace(0,stopTime,151));
% t is in seconds; x contains the 12 absolute plant states (ft and rad).
% This example holds the controls and LEF at their trim values.
if showPlots
    figure('Name','F-16 MATLAB simulation');
    tiledlayout(2,1);
    nexttile; plot(t,x(:,3)); grid on;
    ylabel('Altitude (ft)');
    nexttile; plot(t,x(:,7)); grid on;
    ylabel('Airspeed (ft/s)'); xlabel('Time (s)');
end
if showReplay, f16_replay(t,x); end
