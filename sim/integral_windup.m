clc, clear, close all;


%{

This added the I term, which is Ki * the total error. The total error is a
running total of the angle error * the time step of the controller (since
it only computed when the controller runs). The I term should only be used
to balance out small physical differences and pushes torque even when the
drone is level. If not capped, the integral windup can grow even when the
motors are saturated and cause an overshoot, as simulated below.


%}


time_step = 0.001;
controller_time_step = 10 * time_step;
time = 0:time_step:8;
I = 0.004; % kg * m^2

angle = zeros(1, length(time));
rate = zeros(1, length(time));
torque = zeros(1, length(time));
commanded_torque = zeros(1, length(time));
error_total = zeros(1, length(time));


alpha = 0;
current_commanded_torque = 0;
delivered_torque = 0;
current_time = 0;
filtered_rate = 0;
raw_rate = 0;
current_angle = deg2rad(30);
current_rate = 0;

setpoint = 0;
angle_error = 0;
previous_error = 0;

Kp = 0.5; % N*m per radian
Kd = 2 * sqrt(I * Kp);
Ki = 0.5;

tau_torque = 0.05;
tau_filter = 0.02;

disturbance_torque = 0.02;

I_limit = [inf, 0.05];
motor_limit = 0.03;

figure;
subplot(2,1,1);
hold on;
subplot(2,1,2);
hold on;



rng(1);
noise = 0.05*randn(1, length(time));

counter = 0;



for k = 1:length(I_limit)

    angle = zeros(1, length(time));
    rate = zeros(1, length(time));
    torque = zeros(1, length(time));
    commanded_torque = zeros(1, length(time));
    error_total = zeros(1, length(time));

    alpha = 0;
    current_commanded_torque = 0;
    delivered_torque = 0;
    current_time = 0;
    filtered_rate = 0;
    raw_rate = 0;
    current_rate = 0;
    current_angle = deg2rad(30);

    setpoint = 0;
    angle_error = 0;
    previous_error = 0;

    rng(1);
    noise = 0.05*randn(1, length(time));

    current_error_total = 0;


    for i = 1:length(time)



        if counter == 9
            angle_error = setpoint - current_angle;

            current_error_total = current_error_total + angle_error * controller_time_step;
            
            current_error_total = max(-I_limit(k), min(I_limit(k), current_error_total));

            raw_rate = current_rate + noise(i);


            filtered_rate = filtered_rate + ((raw_rate - filtered_rate) / tau_filter) * controller_time_step;

            current_commanded_torque = Kp * angle_error - Kd * filtered_rate + Ki * current_error_total;

            current_commanded_torque = max(-motor_limit, min(motor_limit, current_commanded_torque));

            previous_error = angle_error;

            counter = 0;
        else
            counter = counter + 1;
        end

        delivered_torque = delivered_torque + ((current_commanded_torque - delivered_torque) / tau_torque) * time_step;



        torque(i) = delivered_torque;
        commanded_torque(i) = current_commanded_torque;


        alpha = (delivered_torque + disturbance_torque) / I;
        current_rate = current_rate + alpha * time_step;
        rate(i) = current_rate;
        current_angle = current_angle + current_rate * time_step;
        angle(i) = current_angle;

        error_total(i) = current_error_total;


    end


    subplot(2,1,1);
    plot(time, rad2deg(angle), 'DisplayName', sprintf('I term limit = %.4f', I_limit(k)));
    ylim([-40,40]);


    legend show;
    grid on;
    xlabel('time');
    ylabel('angle');

    subplot(2,1,2);
    plot(time, Ki*error_total, 'DisplayName', sprintf('I term limit = %.4f', I_limit(k)));
    legend show;
    grid on;
    xlabel('time');
    ylabel('I term');
    ylim([-0.2, 0.2]);

end





