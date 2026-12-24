clc, clear, close all;


%{ 

The lower the motor limit, the more time it takes to settle near the
setpoint. However the lower the motor limit, the weaker the possible torque
it can output which means it is still moving when it hits the setpoint,
causing an undershoot.

%}

time_step = 0.001;
controller_time_step = 10 * time_step;
time = 0:time_step:3;
I = 0.004; % kg * m^2

angle = zeros(1, length(time));
rate = zeros(1, length(time));
torque = zeros(1, length(time));
commanded_torque = zeros(1, length(time));


alpha = 0;
current_commanded_torque = 0;
delivered_torque = 0;
current_time = 0;
filtered_rate = 0;
raw_rate = 0;
current_angle = deg2rad(10);

setpoint = 0;
angle_error = 0;
previous_error = 0;

Kp = 0.5; % N*m per radian
Kd = 2 * sqrt(I * Kp);

tau_torque = 0.05;
tau_filter = 0.02;

motor_limit = [inf, 0.05, 0.02];

figure;
subplot(2,1,1);
hold on;
subplot(2,1,2);
hold on;



for k = 1:length(motor_limit)

    angle = zeros(1, length(time));
    rate = zeros(1, length(time));
    torque = zeros(1, length(time));
    commanded_torque = zeros(1, length(time));

    alpha = 0;
    current_commanded_torque = 0;
    delivered_torque = 0;
    current_time = 0;
    filtered_rate = 0;
    raw_rate = 0;
    current_rate = 0;
    current_angle = deg2rad(10);

    setpoint = 0;
    angle_error = 0;
    previous_error = 0;

    rng(1);
    noise = 0.05*randn(1, length(time));

    counter = 0;


    for i = 1:length(time)



        if counter == 9
            angle_error = setpoint - current_angle;

            raw_rate = current_rate + noise(i);


            filtered_rate = filtered_rate + ((raw_rate - filtered_rate) / tau_filter) * controller_time_step;

            current_commanded_torque = Kp * angle_error - Kd * filtered_rate;

            current_commanded_torque = max(-motor_limit(k), min(motor_limit(k), current_commanded_torque));

            previous_error = angle_error;

            counter = 0;
        else
            counter = counter + 1;
        end

        delivered_torque = delivered_torque + ((current_commanded_torque - delivered_torque) / tau_torque) * time_step;



        torque(i) = delivered_torque;
        commanded_torque(i) = current_commanded_torque;


        alpha = delivered_torque / I;
        current_rate = current_rate + alpha * time_step;
        rate(i) = current_rate;
        current_angle = current_angle + current_rate * time_step;
        angle(i) = current_angle;


    end
    subplot(2,1,1);
    plot(time, rad2deg(angle), 'DisplayName', sprintf('Motor Limit = %.4f', motor_limit(k)))
    ylim([-15,15]);




    subplot(2,1,2);
    plot(time, commanded_torque, 'DisplayName', sprintf('Motor Limit = %.4f', motor_limit(k)))
    ylim([-0.02, 0.02]);



end

subplot(2,1,1);
legend show;
grid on;
xlabel('time');
ylabel('angle');


subplot(2,1,2);
legend show;
grid on;
xlabel('time');
ylabel('commanded torque');

