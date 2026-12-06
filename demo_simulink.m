%DEMO_SIMULINK Run the nonlinear model with actuator and LEF dynamics.
setup_f16;

% Edit these settings. Fidelity: 0 = low, 1 = high.
velocity = 500;          % ft/s
altitude = 10000;        % ft
fidelity = 0;
stopTime = 5;            % s
elevatorDoublet = 0;     % deg; try 0.5 for a small elevator disturbance.
aileronDoublet = 0;      % deg
rudderDoublet = 0;       % deg
showPlots = true;
showReplay = false;     % Optional replay after numerical simulation.

trim = f16_trim(velocity,altitude,fidelity,'level');
assert(trim.accepted,'F16:TrimRejected','Simulation requires an accepted trim.');

% Workspace variables used by the editable F16Block model.
trim_state = trim.state;
trim_thrust = trim.thrust;
trim_control = trim.control;
dLEF = trim.lef;
global fi_flag_Simulink
fi_flag_Simulink = fidelity;
delta_T = 0.001;         % Fixed solver step, s.
% Each doublet changes command at 1, 3 and 5 s, then returns to trim.
DisEle_1 = elevatorDoublet; DisEle_2 = -2*elevatorDoublet; DisEle_3 = elevatorDoublet;
DisAil_1 = aileronDoublet;  DisAil_2 = -2*aileronDoublet;  DisAil_3 = aileronDoublet;
DisRud_1 = rudderDoublet;  DisRud_2 = -2*rudderDoublet;  DisRud_3 = rudderDoublet;

load_system('F16Block');
out = sim('F16Block','StopTime',num2str(stopTime),'ReturnWorkspaceOutputs','on');
% T and y_sim share the model's logging interval (0.1 s by default).
% y_sim uses degrees for angles/rates; convert to the plant's radians.
t = out.T;
x = out.y_sim(:,1:12);
x(:,[4:6 8:12]) = deg2rad(x(:,[4:6 8:12]));

if showPlots
    figure('Name','F-16 Simulink simulation');
    tiledlayout(2,1);
    nexttile; plot(t,x(:,3)); grid on;
    ylabel('Altitude (ft)');
    nexttile; plot(t,x(:,7)); grid on;
    ylabel('Airspeed (ft/s)'); xlabel('Time (s)');
end
if showReplay, f16_replay(t,x); end
% To inspect or edit the model, run: open_system('F16Block')
