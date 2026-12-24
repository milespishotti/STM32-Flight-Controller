clc, clear, close all;


time_step = 0.01;
time = 0:time_step:2;
I = 0.004; % kg * m^2

angle = zeros(1, length(time));
rate = zeros(1, length(time));
torque = zeros(1, length(time));

alpha = 0;
current_torque = 0;
current_time = 0;
current_rate = 0;
current_angle = 0;

for i = 1:length(time)
    if time(i) < 0.5
        current_torque = 0.01;
    else
        current_torque = 0;
    end

    torque(i) = current_torque;

    alpha = current_torque / I;
    current_rate = current_rate + alpha * time_step;
    rate(i) = current_rate;
    current_angle = current_angle + current_rate * time_step;
    angle(i) = current_angle;

    
end


figure;
subplot(3,1,1);
plot(time, torque);
grid on;
xlabel('Time [sec]');
ylabel('Torque');

subplot(3,1,2);
plot(time, rate);
grid on;
xlabel('Time [sec]');
ylabel('Angular rate [rad/s]');

subplot(3,1,3);
plot(time, angle);
grid on;
xlabel('Time [sec]');
ylabel('Angle [rad]');



