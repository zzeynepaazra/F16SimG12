%% Example code to plot simulation results

% Plot control inputs
figure
plot(sim_inputs.Time, sim_inputs.Data, 'LineWidth', 1.5);
grid on
xlabel('Time (s)')
ylabel('Control input')
legend('thurst', 'aileron', 'elevator', 'rudder', 'Location', 'best')


%% Plot Euler angles states without noise
figure
plot(sim_outputs.Time, sim_outputs.Data(:,4:6), 'LineWidth', 1.5);
grid on
xlabel('Time (s)')
ylabel('Euler angle (rad)')
legend('Roll', 'Pitch', 'Yaw', 'Location', 'best')


%% Plot normal load with noise
figure
plot(sim_noisy_outputs.Time, sim_noisy_outputs.Data(:,12), 'LineWidth', 1.5);
grid on
xlabel('Time (s)')
ylabel('normal load (g)')
legend('normal load', 'Location', 'best')