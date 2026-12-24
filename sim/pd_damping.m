clc, clear, close all;


time_step = 0.01;
time = 0:time_step:5;
I = 0.004; % kg * m^2

angle = zeros(1, length(time));
rate = zeros(1, length(time));
torque = zeros(1, length(time));

alpha = 0;
commanded_torque = 0;
delivered_torque = 0;
current_time = 0;
current_rate = 0;
current_angle = deg2rad(10);

setpoint = 0;

Kp = 0.5; % N*m per radian
Kd = 2 * sqrt(I * Kp);

tau = [0, 0.05, 0.1, 0.15, 0.2];

figure;
hold on;

for k = 1:length(tau)

    current_tau = tau(k);
    current_rate = 0;
    current_angle = deg2rad(10);
    delivered_torque = 0;

    for i = 1:length(time)
    
        angle_error = setpoint - current_angle;
        commanded_torque = Kp * angle_error - Kd * current_rate;

        if current_tau == 0
            delivered_torque = commanded_torque;

        else
            delivered_torque = delivered_torque + ((commanded_torque - delivered_torque) / current_tau) * time_step;

        end
    
        torque(i) = delivered_torque;
    
        alpha = delivered_torque / I;
        current_rate = current_rate + alpha * time_step;
        rate(i) = current_rate;
        current_angle = current_angle + current_rate * time_step;
        angle(i) = current_angle;
    
    
    end

    plot(time, rad2deg(angle), 'DisplayName', sprintf('Tau = %.4f', current_tau))

end


legend show;
grid on;
xlabel('time');
ylabel('angle');


