clc, clear, close all;

%{

This sim shows the difference between the D term being calculated on the
measured rate of the gyroscope versus it being calculated on the rate of
change of the angle error. These are mostly the same except for when the
setpoint abruptly changes, causing the D term to actually push towards the
setpoint (not as intended) when using D-on-error. This can cause overshoots
with no damping benefits, so using D on measurement is the better way to go
about it.


%}


time_step = 0.001;
controller_time_step = 10 * time_step;
time = 0:time_step:3;
I = 0.004; % kg * m^2

angle = zeros(1, length(time));
rate = zeros(1, length(time));
torque = zeros(1, length(time));
D_term = zeros(1, length(time));
setpoint = zeros(1, length(time));
commanded_torque = zeros(1, length(time));

alpha = 0;
current_commanded_torque = 0;
delivered_torque = 0;
current_time = 0;
current_angle = 0;
current_rate = 0;

current_setpoint = 0;
angle_error = 0;
previous_error = 0;
current_D_term = 0;

Kp = 0.5; % N*m per radian
Kd = 2 * sqrt(I * Kp);

tau = 0.05;

figure;
subplot(3,1,1);
hold on;

subplot(3,1,2);
hold on;

subplot(3,1,3);
hold on;

counter1 = 0;

for i = 1:length(time)

    if i > 1000
        current_setpoint = deg2rad(10);

    end

    angle_error = current_setpoint - current_angle;

    if counter1 == 9

        current_D_term = Kd * ((angle_error - previous_error) / controller_time_step);

        current_commanded_torque = Kp * angle_error + current_D_term;
        previous_error = angle_error;

        counter1 = 0;
    else
        counter1 = counter1 + 1;
    end

    delivered_torque = delivered_torque + ((current_commanded_torque - delivered_torque) / tau) * time_step;

    setpoint(i) = current_setpoint;
    commanded_torque(i) = current_commanded_torque;

    torque(i) = delivered_torque;

    alpha = delivered_torque / I;
    current_rate = current_rate + alpha * time_step;
    rate(i) = current_rate;
    current_angle = current_angle + current_rate * time_step;
    angle(i) = current_angle;
    D_term(i) = current_D_term;


end

subplot(3,1,1);
plot(time, rad2deg(angle), 'DisplayName', 'D on error')
plot(time, rad2deg(setpoint), '--', 'DisplayName', 'setpoint');

subplot(3,1,2);
plot(time, D_term, 'DisplayName', "D on error");

subplot(3,1,3);
plot(time, commanded_torque, 'DisplayName', 'D on error');


angle = zeros(1, length(time));
rate = zeros(1, length(time));
torque = zeros(1, length(time));
D_term = zeros(1, length(time));
setpoint = zeros(1, length(time));
commanded_torque = zeros(1, length(time));

alpha = 0;
current_commanded_torque = 0;
delivered_torque = 0;
current_rate = 0;
current_angle = 0;
current_D_term = 0;

current_setpoint = 0;
angle_error = 0;
previous_error = 0;


counter2 = 0;


for i = 1:length(time)

    if i > 1000
        current_setpoint = deg2rad(10);
    end

    angle_error = current_setpoint - current_angle;

    if counter2 == 9
        current_D_term = Kd * current_rate;
        current_commanded_torque = Kp * angle_error - current_D_term;
        previous_error = angle_error;

        counter2 = 0;
    else
        counter2 = counter2 + 1;
    end

    delivered_torque = delivered_torque + ((current_commanded_torque - delivered_torque) / tau) * time_step;

    setpoint(i) = current_setpoint;
    commanded_torque(i) = current_commanded_torque;

    torque(i) = delivered_torque;


    alpha = delivered_torque / I;
    current_rate = current_rate + alpha * time_step;
    rate(i) = current_rate;
    current_angle = current_angle + current_rate * time_step;
    angle(i) = current_angle;
    D_term(i) = -current_D_term;


end

subplot(3,1,1);
plot(time, rad2deg(angle), 'DisplayName', 'D on measurement')
legend show;
grid on;
xlabel('time');
ylabel('angle');

subplot(3,1,2);
plot(time, D_term, 'DisplayName', 'D on measurement');
legend show;
grid on;
xlabel('time');
ylabel('D term');

subplot(3,1,3);
plot(time, commanded_torque, 'DisplayName', 'D on measurement')
legend show;
grid on;
xlabel('time');
ylabel('Commanded Torque');


