clc, clear, close all;


time_step = 0.001;
controller_time_step = 10 * time_step;
time = 0:time_step:3;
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
angle_error = 0;
previous_error = 0;

Kp = 0.5; % N*m per radian
Kd = 2 * sqrt(I * Kp);

tau = 0.05;

figure;
subplot(2,1,1)
hold on;

counter1 = 0;

for i = 1:length(time)

    angle_error = setpoint - current_angle;

    if counter1 == 9

        commanded_torque = Kp * angle_error + Kd * ((angle_error - previous_error) / controller_time_step);
        previous_error = angle_error;

        counter1 = 0;
    else
        counter1 = counter1 + 1;
    end

    delivered_torque = delivered_torque + ((commanded_torque - delivered_torque) / tau) * time_step;


    torque(i) = delivered_torque;

    alpha = delivered_torque / I;
    current_rate = current_rate + alpha * time_step;
    rate(i) = current_rate;
    current_angle = current_angle + current_rate * time_step;
    angle(i) = current_angle;


end

plot(time, rad2deg(angle), 'DisplayName', 'Two Clocks Finite Difference Derivatives')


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
angle_error = 0;
previous_error = 0;


counter2 = 0;


for i = 1:length(time)

    angle_error = setpoint - current_angle;

    if counter2 == 9

        commanded_torque = Kp * angle_error - Kd * current_rate;
        previous_error = angle_error;

        counter2 = 0;
    else
        counter2 = counter2 + 1;
    end

    delivered_torque = delivered_torque + ((commanded_torque - delivered_torque) / tau) * time_step;



    torque(i) = delivered_torque;


    alpha = delivered_torque / I;
    current_rate = current_rate + alpha * time_step;
    rate(i) = current_rate;
    current_angle = current_angle + current_rate * time_step;
    angle(i) = current_angle;


end

plot(time, rad2deg(angle), 'DisplayName', 'Baseline')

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
angle_error = 0;
previous_error = setpoint - current_angle;

counter3 = 0;

for i = 1:length(time)

    angle_error = setpoint - current_angle;

    if counter3 == 9

        commanded_torque = Kp * angle_error + Kd * ((angle_error - previous_error) / controller_time_step);
        previous_error = angle_error;

        counter3 = 0;
    else
        counter3 = counter3 + 1;
    end

    delivered_torque = delivered_torque + ((commanded_torque - delivered_torque) / tau) * time_step;


    torque(i) = delivered_torque;

    alpha = delivered_torque / I;
    current_rate = current_rate + alpha * time_step;
    rate(i) = current_rate;
    current_angle = current_angle + current_rate * time_step;
    angle(i) = current_angle;


end

plot(time, rad2deg(angle), 'DisplayName', 'Two Clocks Real Inital Previous Error')

legend show;
grid on;
xlabel('time');
ylabel('angle');


