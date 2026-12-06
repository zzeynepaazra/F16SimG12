%================================================
%     MATLAB script to trim and linearize the nonlinear F-16 model,
%     extract longitudinal/lateral models and plot their pole-zero maps.
%     Numeric A, B, C and D matrices are left in the workspace for
%     the full, longitudinal and lateral models at the selected fidelity:
%       A, B, C, D                         (full coupled model)
%       A_long, B_long, C_long, D_long      (longitudinal model)
%       A_lat, B_lat, C_lat, D_lat          (lateral model)
%     SS, SS_long and SS_lat retain the corresponding StateName, InputName
%     and OutputName lists. trim contains the selected operating condition.
% Author: Richard S. Russell
% 
% Edit: Ewoud Smeur (2021)
%================================================
clear; setup_f16;

%% Trim aircraft to desired altitude and velocity

% Edit these settings. Fidelity: 0 = low, 1 = high.
velocity = 500;          % ft/s
altitude = 10000;        % ft
fidelity = 0;

% Modal decomposition here uses level flight. Other operating points can be
% calculated separately with f16_trim, but require their own analysis.

%% Trim the selected model
trim = f16_trim(velocity,altitude,fidelity,'level');
assert(trim.accepted,'F16:TrimRejected',...
    'Trim rejected; inspect trim before linearizing.');

%% Initialize and linearize the same model
% LIN_F16Block reads these ordinary workspace variables.
fi_flag_Simulink = fidelity;
trim_state = trim.state;
trim_thrust = trim.thrust;
trim_control = trim.control;
dLEF = trim.lef;
operating_point = operpoint('LIN_F16Block');
operating_point.Inputs(1).u = trim_thrust;
operating_point.Inputs(2).u = trim_control(1);
operating_point.Inputs(3).u = trim_control(2);
operating_point.Inputs(4).u = trim_control(3);

% Get output names in the state space system
opts = linearizeOptions('UseBusSignalLabels','on');

% Do the linearization
SS = f16_order_states(linearize('LIN_F16Block',operating_point,opts));

% remove leading y/ from the output names of SS:
SS.OutputName = strrep(SS.OutputName,'y/','');

%%%%%%%%%%%%%%%%%%%%%%%
%% Longitudinal Direction
%%%%%%%%%%%%%%%%%%%%%%%

long_states = [3 5 7 8 11 13 14];
if fidelity == 1
    long_states = [long_states 17:size(SS.A,1)]; % include high-fidelity LEF dynamics
end
long_inputs = [1 2];
long_outputs = [3 5 7 8 11 15];

SS_long = ss(SS.A(long_states,long_states), SS.B(long_states,long_inputs),...
    SS.C(long_outputs,long_states), SS.D(long_outputs,long_inputs));
SS_long.StateName = SS.StateName(long_states);
SS_long.InputName = SS.InputName(long_inputs);
SS_long.OutputName = SS.OutputName(long_outputs);

%%%%%%%%%%%%%%%%%%%%
%% Lateral Direction
%%%%%%%%%%%%%%%%%%%%

lat_states = [4 6 7 9 10 12 13 15 16];
lat_inputs = [1 3 4];
lat_outputs = [4 6 7 9 10 12];

SS_lat = ss(SS.A(lat_states,lat_states), SS.B(lat_states,lat_inputs),...
    SS.C(lat_outputs,lat_states), SS.D(lat_outputs,lat_inputs));
SS_lat.StateName = SS.StateName(lat_states);
SS_lat.InputName = SS.InputName(lat_inputs);
SS_lat.OutputName = SS.OutputName(lat_outputs);

%% Numeric state-space matrices for controller design
% Perturbations about trim: dx = A*x + B*u, y = C*x + D*u.
[A,B,C,D] = ssdata(SS);
[A_long,B_long,C_long,D_long] = ssdata(SS_long);
[A_lat,B_lat,C_lat,D_lat] = ssdata(SS_lat);

fidelity_names = {'Low fidelity','High fidelity'};
fidelity_name = fidelity_names{fidelity+1};

%% All Poles
figure(1); 
pzmap(SS);
title_string = sprintf('%s: Altitude = %.2f ft Velocity = %.2f ft/s\nAll Poles', fidelity_name, altitude, velocity);
title(title_string);
sgrid;

%% Longitudinal Poles
%%
figure(2); 
pzmap(SS_long);
title_string = sprintf('%s: Altitude = %.2f ft Velocity = %.2f ft/s\nLongitudinal Poles', fidelity_name, altitude, velocity);
title(title_string);
sgrid;

%% Lateral Poles
%%
figure(3); 
pzmap(SS_lat);
title_string = sprintf('%s: Altitude = %.2f ft Velocity = %.2f ft/s\nLateral Directional Poles', fidelity_name, altitude, velocity);
title(title_string);
sgrid;
